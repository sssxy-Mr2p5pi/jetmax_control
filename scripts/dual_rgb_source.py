"""Nano-side capture and latest-JPEG relay for the JetMax two-camera monitor."""
import contextlib
import fcntl
import json
import os
from pathlib import Path
import shutil
import signal
import struct
import sys
import tempfile
import threading
import time

WIDE_ONLY = os.environ.get('JETMAX_WIDE_ONLY') == '1'
CAMERAS = ('wide',) if WIDE_ONLY else ('wide', 'gemini')
FPS = 2 if WIDE_ONLY else 8
OFFLINE_GRACE = 600
MIN_FREE = 512 * 1024 * 1024


def packet(meta, jpeg=b''):
    meta = json.dumps(meta, ensure_ascii=False).encode()
    return struct.pack('!II', len(meta), len(jpeg)) + meta + jpeg


def cache_dir(run):
    root = Path(tempfile.gettempdir()) / ('jetmax-preview-' + str(os.getuid()))
    root.mkdir(mode=0o700, exist_ok=True)
    if root.is_symlink() or root.stat().st_uid != os.getuid():
        raise RuntimeError('preview directory has unexpected owner')
    path = root / run.name
    path.mkdir(mode=0o700, exist_ok=True)
    return path


def replace(path, data):
    tmp = path.with_suffix('.tmp')
    tmp.write_bytes(data)
    tmp.replace(path)


def device_for(camera):
    """Match physical USB identity and enumerate native colour formats on each node."""
    import cv2

    choices = []
    for node in sorted(Path('/sys/class/video4linux').glob('video*')):
        device = (node / 'device').resolve()
        usb = next((p for p in (device, *device.parents) if (p / 'idVendor').exists()), None)
        if usb is None:
            continue

        def field(name):
            p = usb / name
            return p.read_text().strip() if p.is_file() else ''

        model, vendor, serial = field('product'), field('idVendor'), field('serial')
        if camera == 'gemini':
            if (device / 'bInterfaceNumber').is_file() and (device / 'bInterfaceNumber').read_text().strip() != '04':
                continue
            if vendor.lower() != '2bc5' or not ('gemini 305' in model.lower() or serial == 'CV2TC510009H'):
                continue
        elif os.environ.get('JETMAX_WIDE_MODEL', 'usb 2.0 camera') not in model.lower():
            continue
        path = '/dev/' + node.name
        # VIDIOC_ENUM_FMT with V4L2_BUF_TYPE_VIDEO_CAPTURE. Depth and metadata
        # interfaces on the same Orbbec expose neither MJPG nor packed colour.
        formats = []
        try:
            with open(path, 'rb', buffering=0) as dev:
                for index in range(64):
                    desc = bytearray(64)
                    struct.pack_into('II', desc, 0, index, 1)
                    try:
                        fcntl.ioctl(dev, 0xc0405602, desc)
                    except OSError:
                        break
                    formats.append(bytes(desc[44:48]).decode('ascii', errors='replace'))
        except OSError:
            continue
        prefer_raw = camera == 'wide' and model.lower() == 'usb 2.0 camera'
        order = ('YUYV', 'MJPG', 'UYVY') if prefer_raw else ('MJPG', 'YUYV', 'UYVY')
        fmt = next((f for f in order if f in formats), None)
        if fmt:
            choices.append((usb, path, fmt, model, serial))
    if len({str(c[0]) for c in choices}) > 1:
        raise RuntimeError(camera + ': multiple matching physical cameras')
    if not choices:
        raise RuntimeError(camera + ': no matching RGB capture node')
    _, path, fmt, model, serial = choices[0]
    cap = cv2.VideoCapture(path, cv2.CAP_V4L2)
    if not cap.isOpened():
        cap.release()
        raise RuntimeError(path + ': capture unavailable or busy')
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*fmt))
    use_qvga = camera == 'wide' and model.lower() == 'usb 2.0 camera' and fmt == 'YUYV'
    width, height = (320, 240) if use_qvga else (640, 480)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    if camera == 'gemini':
        cap.set(cv2.CAP_PROP_FPS, 10)
    elif 'icspring' in model.lower():
        cap.set(cv2.CAP_PROP_FPS, 5)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    return cap, dict(device=path, model=model, serial=serial, format=fmt)


def usb_frames(camera, stop):
    cap, identity = device_for(camera)
    try:
        while not stop.is_set():
            ok, image = cap.read()
            if (not ok and camera == 'wide' and 'MJPG' == identity['format']
                    and int(cap.get(3)) != 160):
                cap.set(3, 160)
                cap.set(4, 120)
                cap.set(5, 30)
                ok, image = cap.read()
            if not ok or image is None or image.ndim != 3 or image.shape[2] != 3:
                raise RuntimeError(camera + ': RGB read failed')
            yield image, time.time_ns(), dict(identity, time_basis='Nano V4L2 read completion')
    finally:
        cap.release()


def gemini_mailbox(stop):
    """Read the running RGB producer's atomic mailbox after matching its USB device."""
    import cv2
    import numpy as np

    matches = []
    for proc in Path('/proc').glob('[0-9]*'):
        try:
            args = (proc / 'cmdline').read_bytes().decode().strip(chr(0)).split(chr(0))
            if not any(arg.endswith('/direct_camera.py') for arg in args):
                continue
            dev = Path(args[args.index('--device') + 1]).resolve(strict=True)
            mailbox = Path(args[args.index('--mailbox') + 1]) / 'camera.npz'
            sysdev = Path('/sys/class/video4linux', dev.name, 'device').resolve()
            if any((parent / 'serial').is_file() and
                   (parent / 'serial').read_text().strip() == 'CV2TC510009H'
                   for parent in sysdev.parents):
                matches.append((dev, mailbox))
        except (OSError, ValueError, IndexError, UnicodeError):
            continue
    if len(matches) != 1:
        raise RuntimeError('Gemini RGB mailbox unavailable')
    dev, mailbox = matches[0]
    previous = 0
    last = time.monotonic()
    while not stop.is_set():
        if mailbox.exists() and mailbox.stat().st_mtime_ns != previous:
            previous = mailbox.stat().st_mtime_ns
            with np.load(mailbox, allow_pickle=False) as data:
                meta = json.loads(data['metadata'].item())
                stamp = round(meta['timestamp'] * 1e9)
                if abs(time.time_ns() - stamp) < 2e9:
                    img = cv2.imdecode(data['jpeg'], cv2.IMREAD_COLOR)
                    if img is not None:
                        last = time.monotonic()
                        yield img, stamp, dict(device=str(dev), serial='CV2TC510009H',
                                               time_basis='Nano RGB capture', camera_sequence=meta['seq'])
        if time.monotonic() - last > 4:
            raise RuntimeError('Gemini RGB mailbox stale')
        stop.wait(.08)


def record_camera(run, cache, camera, stop):
    import cv2
    next_sample = last_preview = 0
    seq = 0
    active = None
    status = cache / (camera + '.status')
    with (run / (camera + '.jsonl')).open('a', buffering=1) as events:
        while not stop.is_set():
            sources = [lambda: usb_frames(camera, stop)]
            if camera == 'gemini':
                sources.insert(0, lambda: gemini_mailbox(stop))
            for source in sources:
                if stop.is_set():
                    break
                try:
                    with contextlib.closing(source()) as frames:
                        for image, stamp, identity in frames:
                            now = time.monotonic()
                            if now < next_sample:
                                continue
                            h, w = image.shape[:2]
                            if active is None or now - opened >= 60 or size != (w, h):
                                if active is not None:
                                    active.release()
                                opened, size = now, (w, h)
                                segment = '%s-%d.avi' % (camera, time.time_ns())
                                active = cv2.VideoWriter(str(run / segment), cv2.VideoWriter_fourcc(*'MJPG'), FPS, size)
                                if not active.isOpened():
                                    raise RuntimeError('could not create ' + segment)
                                index = 0
                                previous_image = image
                            # AVI uses a fixed clock. Repeat the previous image across short source gaps.
                            target_index = round((now - opened) * FPS)
                            while index < target_index:
                                active.write(previous_image)
                                index += 1
                            active.write(image)
                            previous_image = image
                            next_sample = (next_sample + 1/FPS if now - next_sample < 1/FPS else now + 1/FPS)
                            seq += 1
                            meta = dict(camera=camera, sequence=seq, stamp_ns=stamp,
                                        nano_monotonic_ns=time.monotonic_ns(), source=identity,
                                        segment=segment, index=index, width=w, height=h)
                            index += 1
                            events.write(json.dumps(meta, ensure_ascii=False) + '\n')
                            if now - last_preview >= .32:
                                preview = cv2.resize(image, (min(320,w), max(1, round(h*min(320,w)/w))))
                                ok, data = cv2.imencode('.jpg', preview, [cv2.IMWRITE_JPEG_QUALITY, 86 if WIDE_ONLY else 45])
                                if ok:
                                    replace(cache / (camera + '.frame'), packet(meta, data.tobytes()))
                                    last_preview = now
                                    if status.exists():
                                        status.unlink()
                except Exception as exc:
                    replace(status, str(exc).encode(errors='replace'))
                    events.write(json.dumps(dict(error=str(exc), nano_wall_ns=time.time_ns())) + '\n')
                finally:
                    if active is not None:
                        active.release()
                        active = None
            stop.wait(2)


def capture(run):
    import cv2
    cv2.setNumThreads(1)
    cache = cache_dir(run)
    with (run / 'capture.lock').open('w') as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            return
        stop = threading.Event()
        signal.signal(signal.SIGTERM, lambda *_: stop.set())
        workers = [threading.Thread(target=record_camera, args=(run, cache, cam, stop), daemon=True)
                   for cam in CAMERAS]
        for worker in workers:
            worker.start()
        while not stop.wait(.5):
            if (run / 'STOP').exists() or time.time() - (cache / 'lease').stat().st_mtime > OFFLINE_GRACE:
                break
            if shutil.disk_usage(run).free < MIN_FREE:
                (run / 'STOP').write_text('Nano disk space below 512 MiB\n')
                break
            if not all(worker.is_alive() for worker in workers):
                break
        stop.set()
        for worker in workers:
            worker.join(5)


def relay(run):
    import subprocess
    cache = cache_dir(run)
    lease = cache / 'lease'
    lease.touch()
    with (run / 'capture.log').open('ab') as log:
        subprocess.Popen([sys.executable, __file__, 'capture', str(run)], stdin=subprocess.DEVNULL,
                         stdout=log, stderr=log, start_new_session=True)
    last = {}
    while not (run / 'STOP').exists():
        lease.touch()
        status = {}
        for camera in CAMERAS:
            f = cache / (camera + '.frame')
            try:
                stat = f.stat()
                if stat.st_mtime_ns != last.get(camera) and time.time() - stat.st_mtime < 3:
                    sys.stdout.buffer.write(f.read_bytes())
                    last[camera] = stat.st_mtime_ns
            except FileNotFoundError:
                pass
            try:
                status[camera] = (cache / (camera + '.status')).read_text()[:200]
            except FileNotFoundError:
                pass
        sys.stdout.buffer.write(packet(dict(status=status, nano_wall_ns=time.time_ns())))
        sys.stdout.buffer.flush()
        # One request in flight keeps old images out of the SSH send queue.
        if not sys.stdin.buffer.readline():
            return
        time.sleep(.12)
    sys.stdout.buffer.write(packet(dict(stopped=(run / 'STOP').read_text())))
    sys.stdout.buffer.flush()


def gemini_still(run):
    import cv2
    stop = threading.Event()
    try:
        with contextlib.closing(gemini_mailbox(stop)) as frames:
            image, stamp, identity = next(frames)
    except (OSError, RuntimeError, StopIteration):
        with contextlib.closing(usb_frames('gemini', stop)) as frames:
            start = time.monotonic()
            for image, stamp, identity in frames:
                if time.monotonic() - start >= .6:
                    break
    ok, jpg = cv2.imencode('.jpg', image, [cv2.IMWRITE_JPEG_QUALITY, 94])
    if not ok:
        raise RuntimeError('Gemini still encode failed')
    sys.stdout.buffer.write(packet(dict(camera='gemini', stamp_ns=stamp, source=identity), jpg.tobytes()))


if __name__ == '__main__':
    mode, folder = sys.argv[1:]
    try:
        {'capture': capture, 'relay': relay, 'gemini-still': gemini_still}[mode](Path(folder).resolve())
    except BrokenPipeError:
        pass
