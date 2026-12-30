"""Metric candidates in native Gemini coordinates. Labels never choose a grasp."""
import base64
import cv2
import numpy as np

from .measure import decode_mask, depth_points, footprint, rays


def foreground(depth, intr, transform, profile, objects):
    """Find additional tabletop components without inventing a category or a depth."""
    mask = np.isfinite(depth) & (depth >= .04) & (depth <= 1.)
    for obj in objects:
        mask &= ~decode_mask(obj, depth.shape)
    # Use a subsampled grid for the otherwise unbounded background.
    v, u = np.nonzero(mask[::2, ::2])
    if len(u) < 12:
        return
    z = depth[2*v, 2*u] - profile["depth_bias_m"]
    points = rays(np.column_stack((2*u, 2*v)), intr) * z[:, None]
    world = points @ transform[:3, :3].T + transform[:3, 3]
    plane, bounds = np.array(profile["table_plane"]), np.array(profile["tcp_box_m"])
    height = world @ plane[:3] + plane[3]
    keep = ((height > 2 * profile["surface_error_m"]) & (height < bounds[2, 1])
            & (world[:, :2] >= bounds[:2, 0]).all(axis=1)
            & (world[:, :2] <= bounds[:2, 1]).all(axis=1))
    grid = np.zeros(mask[::2, ::2].shape, np.uint8)
    grid[v[keep], u[keep]] = 1
    grid = cv2.morphologyEx(grid, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    count, labels, stats, _ = cv2.connectedComponentsWithStats(grid)
    for i in range(1, count):
        x, y, w, h, area = map(int, stats[i])
        if area < 50 or area > .45 * grid.size:
            continue
        pixels = cv2.resize((labels == i).astype(np.uint8), depth.shape[::-1],
                            interpolation=cv2.INTER_NEAREST)
        pixels[~mask] = 0
        encoded = base64.b64encode(cv2.imencode(".png", pixels)[1]).decode()
        yield dict(class_name="unknown", role="target", model="depth", mask_png=encoded,
                   bbox_xyxy=[2*x, 2*y, 2*(x+w), 2*(y+h)])


def geometry(obj, depth, intr, transform, profile):
    xyz, _ = depth_points(obj, depth, intr, transform, profile)
    plane = np.asarray(profile["table_plane"], float)
    normal = plane[:3]
    heights = xyz @ normal + plane[3]
    points = xyz[heights > profile["surface_error_m"]]
    if len(points) < 12:
        raise ValueError("foreground_insufficient")
    base, top = map(float, np.quantile(points @ normal + plane[3], [.05, .95]))
    x = np.cross([0, 1, 0], normal)
    x /= np.linalg.norm(x)
    basis = np.column_stack((x, np.cross(normal, x)))
    # A bounding rectangle is a support envelope, not a semantic shape assumption.
    xy, spans, yaw = footprint(points @ basis, "envelope")
    center = basis @ xy + normal * (top / 2 - plane[3])
    heading = np.arctan2(center[1], center[0])
    pad = profile["pad_axis_tcp"]
    angle = heading + np.arctan2(pad[1], pad[0])
    axis = np.array([np.cos(angle), np.sin(angle), 0.])
    low, high = np.quantile(points @ axis, [.01, .99])
    width = float(high - low)
    if width < .003 or not np.isfinite(width):
        raise ValueError("insufficient_width")
    cam = transform[:3, :3].T @ (center - transform[:3, 3])
    # Horizontal cross-sections along the object's own footprint axes: the
    # graspable part can sit off the whole-object centre (a guitar-shaped
    # clock's neck is not above its body centre), so each height band reports
    # where the local material actually is.
    slices = []
    pts_h = points @ normal + plane[3]
    long_axis = np.array([np.cos(yaw), np.sin(yaw)])
    short_axis = np.array([-np.sin(yaw), np.cos(yaw)])
    step = 0.012
    z0 = max(base, float(profile["surface_error_m"]))
    while z0 < top:
        sel = (pts_h > z0) & (pts_h <= z0 + step)
        band = points[sel]
        if len(band) >= 12:
            bxy = band @ basis
            lo_l, hi_l = np.quantile(bxy @ long_axis, [.01, .99])
            lo_s, hi_s = np.quantile(bxy @ short_axis, [.01, .99])
            cxy = long_axis * (lo_l + hi_l) / 2 + short_axis * (lo_s + hi_s) / 2
            c3 = basis @ cxy + normal * (float(np.mean(pts_h[sel])) - plane[3])
            slices.append(dict(z_m=round(float(c3[2]), 4),
                               center_m=[round(float(v), 4) for v in c3],
                               spans_m=[round(float(hi_l - lo_l), 4), round(float(hi_s - lo_s), 4)],
                               support=int(len(band))))
        z0 += step
    return dict(center_m=center.tolist(), surface_m=np.median(points, axis=0).tolist(),
                height_m=top, visible_bottom_m=base,
                sides_m=spans.tolist(), yaw_rad=yaw, support=len(points),
                slices=slices,
                projected_width_m=width, center_camera_m=cam.tolist(),
                camera_position_m=dict(zip(("x_m", "y_m", "z_m"), cam.tolist()), valid=True))


def attach_foreground(targets, extras, depth, intr, transform, profile):
    """Give leftover depth pixels back to the labelled object they belong to.

    The foreground scan masks out every detection, so a segmentation that
    stops at part of an item (a clock body without its neck) leaves the rest
    as a free depth blob: a second numbered target of the same item whose box
    then flips between frames and breaks re-identification. A blob that
    touches a labelled mask in the image, sits at the same depth, and lies
    inside the object's own column is that object's remainder: merge the masks
    so the union is measured once. Anything else stays a separate target.
    """
    if not extras:
        return []
    valid = np.isfinite(depth) & (depth >= .04) & (depth <= 1.)

    def region(obj):
        pixels = decode_mask(obj, depth.shape)
        row = geometry(obj, depth, intr, transform, profile)
        return pixels, row, float(np.median(depth[pixels & valid]))

    # Match against the original detections. A fragment must not bridge two
    # objects or make a second, previously detached fragment appear adjacent.
    hosts = []
    for obj in targets:
        if "mask_png" not in obj:
            continue
        try:
            pixels, row, distance = region(obj)
        except ValueError:
            continue
        touch = cv2.dilate(pixels.astype(np.uint8), np.ones((5, 5), np.uint8)).astype(bool)
        hosts.append((obj, pixels, row, distance, touch, obj["bbox_xyxy"]))

    remainders = []
    for extra in extras:
        try:
            em, eg, ez = region(extra)
        except ValueError:
            remainders.append(extra)
            continue
        x1, _, x2, _ = extra["bbox_xyxy"]
        matches = []
        for obj, pixels, row, distance, touch, bbox in hosts:
            if abs(ez - distance) > .02 or np.count_nonzero(touch & em) < 8:
                continue
            hx1, _, hx2, _ = bbox
            shared = min(x2, hx2) - max(x1, hx1)
            if shared < .6 * max(1, x2 - x1):
                continue
            oc, ec = np.asarray(row["center_m"]), np.asarray(eg["center_m"])
            if np.linalg.norm(oc[:2] - ec[:2]) > max(.5 * max(row["sides_m"]), .03) + .02:
                continue
            # The envelope centre is at half the apparent height, even for a
            # floating patch. Compare measured surfaces along the table normal.
            if (eg["visible_bottom_m"] > row["height_m"] + .015
                    or row["visible_bottom_m"] > eg["height_m"] + .015):
                continue
            matches.append((obj, pixels))
        if len(matches) != 1:
            remainders.append(extra)
            continue
        host, pixels = matches[0]
        merged = pixels | em
        ok, png = cv2.imencode(".png", merged.astype(np.uint8))
        if not ok:
            remainders.append(extra)
            continue
        pixels[:] = merged
        host["mask_png"] = base64.b64encode(png).decode("ascii")
        x, y, w, h = cv2.boundingRect(merged.view(np.uint8))
        host["bbox_xyxy"] = [x, y, x + w, y + h]
        if "target_x" in host:
            host["target_x"] = (2*x + w) / depth.shape[1] - 1
    return remainders


def measure_scene(frame, detection, depth, transform, profile, *, rgb=None):
    intr = frame["intrinsics"]
    objects = list(detection["objects"])
    # Mask people out of the foreground scan as well as excluding them from picks.
    # The detector caches the original result by frame. Depth refinements
    # belong exclusively to this observation and must not edit that cache.
    targets = [dict(o) for o in objects
               if o.get("role", "target") == "target" and o.get("target_valid") is not False
               and o.get("class_name") != "person"
               and not any(a.get("class_name") == "person" for a in o.get("alternatives", ()))]
    extras = []
    for i, extra in enumerate(foreground(depth, intr, transform, profile, objects)):
        # A depth foreground blob has no identity across frames: key it to
        # the frame so a later frame cannot recycle an earlier blob id.
        identity = dict(frame["identity"], object_id=f"depth-{frame['identity']['frame_id']}-{i}")
        if rgb is not None:
            from .color_features import dominant_color
            x1, y1, x2, y2 = extra["bbox_xyxy"]
            mask = decode_mask(extra, depth.shape)[y1:y2, x1:x2]
            extra["color"] = dominant_color(rgb[y1:y2, x1:x2], mask)
        extras.append(dict(extra, target_ref=identity))
    targets.extend(attach_foreground(targets, extras, depth, intr, transform, profile))
    rows = []
    pads = {}
    for obj in objects:
        if obj.get("role") == "pad":
            pads.setdefault(obj["class_name"], []).append(decode_mask(obj, depth.shape))
    for index, obj in enumerate(targets, 1):
        row = {k: v for k, v in obj.items() if k != "mask_png"}
        row.update(number=index, role="target")
        try:
            row.update(geometry(obj, depth, intr, transform, profile))
            # A high, floating patch often belongs to the robot itself.
            # Keep the measurement for diagnostics, outside the numbered pick list.
            if row["visible_bottom_m"] > max(4 * profile["surface_error_m"], .5 * row["height_m"]):
                row.update(role="unconfirmed_support", target_valid=False)
                row.pop("number", None)
            # Both visible inner edges must touch the mask. Missing evidence stays unknown.
            if all(len(pads.get(k, [])) == 1 for k in ("gripper_left", "gripper_right")):
                edge = cv2.dilate(decode_mask(obj, depth.shape).astype(np.uint8),
                                  np.ones((5, 5), np.uint8))
                row["pad_contact"] = all(np.count_nonzero(edge & pads[k][0]) >= 3
                                         for k in ("gripper_left", "gripper_right"))
        except ValueError as exc:
            row["geometry_error"] = str(exc)
            row.update(role="unmeasured", target_valid=False)
            row.pop("number", None)
        rows.append(row)
    return rows
