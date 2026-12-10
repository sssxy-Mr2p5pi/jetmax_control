"""ROS products in the depth optical frame. All products share the acquisition stamp."""

from array import array

from builtin_interfaces.msg import Time
from geometry import FRAME
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField
from std_msgs.msg import Header, String

PREFIX = "/jetmax_real/gemini305/depth/"
TYPES = {"image_m": Image, "camera_info": CameraInfo, "points": PointCloud2}


def byte_array(data):
    a = array("B")
    a.frombytes(data)
    return a


def products(stamp_ns, z, cal, xyz):
    h, w = z.shape
    sec, ns = divmod(int(stamp_ns), 10**9)
    header = Header(stamp=Time(sec=sec, nanosec=ns), frame_id=FRAME)
    image = Image(header=header, width=w, height=h, step=w * 4, encoding="32FC1")
    image.data = byte_array(z.astype("<f4", copy=False).tobytes())
    out = {"image_m": image}
    if cal is None or xyz is None:
        return out
    fx, fy, cx, cy = (cal[key] for key in ("fx", "fy", "cx", "cy"))
    model = "rational_polynomial" if cal["model"] == "BROWN_CONRADY_K6" else "plumb_bob"
    info = CameraInfo(header=header, width=w, height=h, distortion_model=model)
    info.d = cal["coeff"][: 8 if model == "rational_polynomial" else 5]
    info.k = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
    info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
    info.p = [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
    out["camera_info"] = info
    fields = [
        PointField(name=name, offset=i * 4, datatype=PointField.FLOAT32, count=1)
        for i, name in enumerate(("x", "y", "z"))
    ]
    cloud = PointCloud2(
        header=header,
        width=w,
        height=h,
        point_step=12,
        row_step=w * 12,
        fields=fields,
        is_dense=False,
    )
    cloud.data = byte_array(xyz.astype("<f4", copy=False).tobytes())
    out["points"] = cloud
    return out


class Publishers:
    def __init__(self, node):

        self.streams = {
            k: node.create_publisher(t, PREFIX + k, 2) for k, t in TYPES.items()
        }
        self.status = node.create_publisher(String, PREFIX + "status", 1)

    def send(self, msgs):
        for key, msg in msgs.items():
            self.streams[key].publish(msg)
