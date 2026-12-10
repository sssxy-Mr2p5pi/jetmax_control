"""Preview an existing JetMax compressed camera stream and save selected original frames."""
import argparse
import hashlib
import io
import json
from pathlib import Path
import shlex
import struct
import subprocess
import tempfile
import threading
import time

TOPICS = ('/camera/color/image_raw/compressed', '/camera2/image_raw/compressed')


def connect(args):
    command = ['ssh', '-T', '-a', '-x', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=8',
               '-o', 'StrictHostKeyChecking=yes', '-o', 'UpdateHostKeys=no']
    if args.hostname:
        command += ['-o', 'HostName=' + args.hostname]
    if args.host_key_alias:
        command += ['-o', 'HostKeyAlias=' + args.host_key_alias]
    remote = ('source /opt/ros/humble/setup.bash && '
              'export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_LOCALHOST_ONLY=1 '
              f'ROS_DOMAIN_ID={args.domain} && exec /usr/bin/python3 -B - {shlex.quote(args.topic)}')
    source = Path(__file__).with_name('camera_preview_source.py').read_bytes()
    errors = tempfile.TemporaryFile()
    try:
        proc = subprocess.Popen(command + ['--', args.host, 'bash -c ' + shlex.quote(remote)],
                                stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=errors)
        proc.stdin.write(source)
        proc.stdin.close()
    except BaseException:
        errors.close()
        raise
    return proc, errors


def packet(stream):
    header = stream.read(8)
    if not header:
        return None
    if len(header) != 8:
        raise ValueError('图像流中断')
    n, size = struct.unpack('!II', header)
    if not 0 < n <= 4096 or not 0 < size <= 4 * 1024 * 1024:
        raise ValueError('图像长度异常')
    meta, jpeg = stream.read(n), stream.read(size)
    if len(meta) != n or len(jpeg) != size:
        raise ValueError('图像未收全')
    return time.monotonic(), jpeg, json.loads(meta)


def run(args):
    import tkinter as tk
    from tkinter import ttk
    from PIL import Image, ImageTk

    window = tk.Tk()
    window.title('JetMax · 实时相机预览')
    status = tk.StringVar(value='正在连接 ' + args.host)
    ttk.Label(window, textvariable=status, wraplength=720).pack(padx=10, pady=6)
    image_label = ttk.Label(window)
    image_label.pack()
    ttk.Label(window, text='机位备注（可选）').pack()
    note = ttk.Entry(window, width=55)
    note.pack(padx=10)
    button = ttk.Button(window, text='保存当前画面')
    button.pack(pady=8)
    button.state(['disabled'])
    args.output.mkdir(parents=True, exist_ok=True)
    folder = Path(tempfile.mkdtemp(prefix=time.strftime('jetmax-%Y%m%d-%H%M%S-'), dir=args.output))
    print(folder, flush=True)
    proc, errors = connect(args)
    latest = displayed = None
    error = ''
    counter = 0

    def reader():
        nonlocal latest, error
        try:
            while True:
                frame = packet(proc.stdout)
                if frame is None:
                    break
                latest = frame
        except (OSError, ValueError, struct.error) as exc:
            error = str(exc)

    threading.Thread(target=reader, daemon=True).start()

    def tick():
        nonlocal displayed, error
        frame = latest
        if frame and frame is not displayed:
            try:
                with Image.open(io.BytesIO(frame[1])) as decoded:
                    dimensions = decoded.size
                    decoded.thumbnail((960, 640))
                    photo = ImageTk.PhotoImage(decoded)
                image_label.configure(image=photo)
                image_label.image = photo
                displayed = frame
                info['dimensions'] = dimensions
            except (OSError, ValueError) as exc:
                error = str(exc)
        if proc.poll() is not None:
            errors.seek(0)
            lines = errors.read().decode(errors='replace').splitlines()
            status.set('连接已结束。' + (lines[-1][:160] if lines else error))
            button.state(['disabled'])
            return
        fresh = displayed is not None and time.monotonic() - displayed[0] <= 1.8
        button.state(['!disabled'] if fresh else ['disabled'])
        status.set(f'{args.topic}　已保存 {counter} 张　' + ('实时' if fresh else '等待新帧') + (('　' + error) if error else ''))
        window.after(100, tick)

    def save():
        nonlocal counter
        if displayed is None or time.monotonic() - displayed[0] > 1.8:
            return
        received, data, meta = displayed
        sequence = counter + 1
        name = 'pose' + str(sequence)
        record = {**meta, 'sha256': hashlib.sha256(data).hexdigest(),
                  'width': info['dimensions'][0], 'height': info['dimensions'][1],
                  'position_note': note.get().strip(), 'workstation_saved_ns': time.time_ns(),
                  'preview_age_ms': round((time.monotonic()-received)*1000, 1)}
        # JSON is published last so a reader sees a complete JPEG/metadata pair.
        pending = folder / (name + '.tmp')
        pending.write_bytes(data)
        pending.replace(folder / (name + '.jpg'))
        pending.write_text(json.dumps(record, ensure_ascii=False, indent=2))
        pending.replace(folder / (name + '.json'))
        counter = sequence
        note.delete(0, 'end')
        print(folder / (name + '.jpg'), flush=True)
        if counter == args.count:
            window.destroy()

    info = {}
    button.configure(command=save)
    window.after(50, tick)
    try:
        window.mainloop()
    finally:
        if proc.poll() is None:
            proc.terminate()
            try:
                proc.wait(4)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()
        proc.stdout.close()
        errors.close()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host', default='jetmax', help='已配置且能以密钥登录的 SSH 主机或别名')
    parser.add_argument('--hostname', help='覆盖 SSH 别名的连接地址')
    parser.add_argument('--host-key-alias', help='已核验的 known_hosts 主机名')
    parser.add_argument('--domain', type=int, choices=range(233), metavar='0..232', default=0)
    parser.add_argument('--topic', choices=TOPICS, default=TOPICS[1])
    parser.add_argument('--count', type=int, help='保存指定张数后退出；默认可持续预览')
    parser.add_argument('--output', type=Path, default=Path(__file__).resolve().parents[1] / 'experiments' / 'runs' / 'camera-preview')
    args = parser.parse_args()
    if args.count is not None and args.count < 1:
        parser.error('--count 至少为 1')
    run(args)
