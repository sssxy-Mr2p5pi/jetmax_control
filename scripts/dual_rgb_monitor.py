"""Monitor and record JetMax wide-angle and Gemini RGB over a direct SSH connection."""
import argparse
import datetime as dt
import json
import hashlib
import io
import queue
import os
from pathlib import Path
import shlex
import signal
import struct
import subprocess
import tempfile
import threading
import time
import tkinter as tk

import cv2
import numpy as np
from PIL import Image
from camera_zoom import CameraZoom, controls

CAMERAS = ('wide', 'gemini')
NAMES = ('Wide RGB', 'Gemini 305 RGB')
SOURCE = Path(__file__).with_name('dual_rgb_source.py')
OUT = SOURCE.resolve().parents[1] / 'experiments/runs/dual-rgb'
REC_FPS = 5


def receive(stream):
    header = stream.read(8)
    if not header:
        return None
    if len(header) != 8:
        raise EOFError('partial frame header')
    meta_size, size = struct.unpack('!II', header)
    if not (0 < meta_size <= 8192 and size <= 4 * 1024 * 1024):
        raise ValueError('invalid RGB packet length')
    meta, jpeg = stream.read(meta_size), stream.read(size)
    if len(meta) != meta_size or len(jpeg) != size:
        raise EOFError('partial frame')
    return json.loads(meta), jpeg


def ssh(args):
    cmd = ['ssh', '-a', '-x', '-T', '-o', 'ProxyCommand=none', '-o', 'ProxyJump=none',
           '-o', 'BatchMode=yes', '-o', 'StrictHostKeyChecking=yes', '-o', 'UpdateHostKeys=no',
           '-o', 'ConnectTimeout=24', '-o', 'ServerAliveInterval=8', '-o', 'ServerAliveCountMax=3']
    if args.address:
        cmd += ['-o', 'HostName=' + args.address, '-o', 'HostKeyAlias=' + args.host]
    if args.socket:
        cmd += ['-S', args.socket, '-o', 'ControlMaster=auto', '-o', 'ControlPersist=90']
    return cmd + ['--', args.host]


class Connection:
    def __init__(self, args, path):
        self.cmd = ssh(args)
        self.wide_only = args.wide_review
        self.wide_packet = None
        self.wide_model = args.wide_model
        self.env = {k:v for k,v in os.environ.items() if k.lower() not in
                    ('http_proxy','https_proxy','all_proxy')}
        self.remote = 'jetmax-rgb-recordings/' + path.name
        self.path = path
        self.frames = {}
        self.detail = {}
        self.status = '正在直连 JetMax'
        self.done = threading.Event()
        self.proc = None
        self.started_remote = False
        self.last_rx = 0
        self.log = path / 'connection.log'

    def start(self):
        threading.Thread(target=self.run, daemon=True).start()

    def run(self):
        # The board records independently after SSH drops. Reconnect to the same session.
        payload = SOURCE.read_bytes()
        command = ('set -e; umask 077; d=' + shlex.quote(self.remote) +
                   '; mkdir -p "$d"; t="$d/source.tmp.$$"; head -c ' + str(len(payload)) + ' > "$t"; mv "$t" "$d/source.py"; '
                   'source /opt/ros/humble/setup.bash; export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=1 '
                   'RMW_IMPLEMENTATION=rmw_cyclonedds_cpp OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1; '
                   'export JETMAX_WIDE_MODEL=' + shlex.quote(self.wide_model) + '; '
                   'export JETMAX_WIDE_ONLY=' + ('1' if self.wide_only else '0') + '; '
                   'exec "$HOME/astrex/vision/yolo11n/.venv/bin/python" -B "$d/source.py" relay "$d"')
        while not self.done.is_set():
            try:
                with tempfile.TemporaryFile() as errors:
                    self.proc = subprocess.Popen(self.cmd + ['bash -c ' + shlex.quote(command)],
                                                 stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=errors, env=self.env)
                    self.proc.stdin.write(payload)
                    self.proc.stdin.flush()
                    self.last_rx = time.monotonic()
                    for item in iter(lambda: receive(self.proc.stdout), None):
                        if self.done.is_set():
                            break
                        self.last_rx = now = time.monotonic()
                        self.started_remote = True
                        meta, jpeg = item
                        if 'stopped' in meta:
                            self.status = '板端录像已停止 ' + meta['stopped']
                            self.done.set()
                            break
                        if not jpeg:
                            self.proc.stdin.write(b'next\n')
                            self.proc.stdin.flush()
                            self.detail = meta.get('status', {})
                            self.status = '已连接 JetMax'
                            continue
                        camera = meta['camera']
                        if camera not in CAMERAS:
                            raise ValueError('unknown camera')
                        img = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
                        if img is None:
                            raise ValueError('JPEG decode failed')
                        self.frames[camera] = (now, img, meta)
                        if camera == 'wide':
                            self.wide_packet = (meta, jpeg)
                    if self.proc.poll() is None:
                        self.proc.terminate()
                    self.proc.wait(timeout=5)
                    self.proc.stdout.close()
                    self.proc.stdin.close()
                    errors.seek(0)
                    msg = errors.read().decode(errors='replace').strip().splitlines()
                    if not self.done.is_set():
                        raise ConnectionError(msg[-1] if msg else 'SSH stream ended')
            except (OSError, ValueError, KeyError, EOFError, subprocess.SubprocessError) as exc:
                if not self.done.is_set():
                    self.status = '等待重连 · ' + str(exc)[:165]
                    with self.log.open('a') as f:
                        print(dt.datetime.now().isoformat(), self.status, file=f)
            finally:
                if self.proc is not None and self.proc.poll() is None:
                    self.proc.kill()
                    self.proc.wait()
                self.proc = None
            self.done.wait(3)

    def stop(self):
        self.done.set()
        proc = self.proc
        if proc is not None and proc.poll() is None:
            proc.terminate()
        if self.started_remote:
            with self.log.open('a') as errors:
                subprocess.Popen(self.cmd + ['touch ' + shlex.quote(self.remote + '/STOP')],
                                 stdin=subprocess.DEVNULL, stdout=errors, stderr=errors, env=self.env,
                                 start_new_session=True)


def compose(frames, wide_only=False):
    cameras = CAMERAS[:1] if wide_only else CAMERAS
    canvas = np.zeros((332, 480 * len(cameras), 3), np.uint8)
    states = {}
    for n, (cam, label) in enumerate(zip(cameras, NAMES)):
        x = n * 480
        state, color = 'WAITING', (115, 180, 235)
        frame = frames.get(cam)
        if frame is not None:
            rx, img, meta = frame
            lag = time.time() - meta['stamp_ns'] / 1e9
            age = time.monotonic() - rx
            h,w = img.shape[:2]
            scale = min(480 / w, 270 / h)
            iw,ih = max(1,round(w*scale)),max(1,round(h*scale))
            left,top = x + (480-iw)//2, 33 + (270-ih)//2
            canvas[top:top+ih,left:left+iw] = cv2.resize(img,(iw,ih))
            state = 'STALE' if age > 2 else 'DELAY' if abs(lag) > 2 else 'LIVE'
            color = (100,220,100) if state == 'LIVE' else (65,165,250)
            stamp = dt.datetime.fromtimestamp(meta['stamp_ns']/1e9).strftime('%H:%M:%S.%f')[:-3]
            line = f"source {stamp}   rx age {age:.1f}s   #{meta['sequence']}"
            cv2.putText(canvas, line, (x+9,324), cv2.FONT_HERSHEY_SIMPLEX,.49,(210,210,210),1,cv2.LINE_AA)
        cv2.putText(canvas, label + '    ' + state, (x+9,23), cv2.FONT_HERSHEY_SIMPLEX,.62,color,1,cv2.LINE_AA)
        states[cam] = state
    return canvas, states


def run(args):
    args.output.mkdir(parents=True, exist_ok=True)
    run = Path(tempfile.mkdtemp(prefix=dt.datetime.now().strftime('%Y%m%d-%H%M%S-'),dir=args.output))
    conn = Connection(args, run)
    print(run, flush=True)
    win = tk.Tk()
    win.title('JetMax · 广角 2 Hz · Gemini 单帧复核' if args.wide_review else 'JetMax · 双 RGB 监看与录像')
    win.geometry('1120x800')
    screen = CameraZoom(win)
    screen.pack(fill='both',expand=True)
    bar = controls(win,screen)
    bar.pack(fill='x')
    feedback = tk.StringVar()
    jobs = queue.Queue()
    def save_jpeg(meta, jpeg):
        path = run / (meta['camera'] + '-' + str(meta['stamp_ns']) + '.jpg')
        path.write_bytes(jpeg)
        path.with_suffix('.json').write_text(json.dumps(dict(meta,sha256=hashlib.sha256(jpeg).hexdigest()),ensure_ascii=False,indent=2))
        return path
    def freeze():
        frame = conn.wide_packet
        if frame:
            path = save_jpeg(*frame)
            feedback.set('已保存所示广角帧　' + path.name)
        else:
            feedback.set('正在等待第一张广角图')
    def request_gemini():
        button.configure(state='disabled')
        feedback.set('正在读取 Gemini 单帧')
        def worker():
            command = ('timeout 15 "$HOME/astrex/vision/yolo11n/.venv/bin/python" -B '
                       + shlex.quote(conn.remote+'/source.py') + ' gemini-still ' + shlex.quote(conn.remote))
            try:
                out = subprocess.run(conn.cmd+[command],capture_output=True,env=conn.env,timeout=40,check=False)
                if out.returncode:
                    raise RuntimeError(out.stderr.decode(errors='replace')[-240:])
                result = receive(io.BytesIO(out.stdout))
                if result is None or not result[1] or result[0].get('camera') != 'gemini':
                    raise ValueError('未收到 Gemini 图像')
                path = save_jpeg(*result)
                jobs.put((path,None))
            except (OSError, ValueError, EOFError, RuntimeError, subprocess.SubprocessError) as exc:
                jobs.put((None,str(exc)))
        threading.Thread(target=worker,daemon=True).start()
    if args.wide_review:
        tk.Button(bar,text='保存广角当前帧',command=freeze).pack(side='left')
        button=tk.Button(bar,text='Gemini 拍一张复核',command=request_gemini)
        button.pack(side='left')
    tk.Label(win,textvariable=feedback).pack()
    text = tk.StringVar()
    tk.Label(win, textvariable=text, wraplength=950, justify='left').pack(fill='x', padx=10)
    tk.Button(win, text='停止录像并关闭', command=win.destroy).pack(pady=4)
    signal.signal(signal.SIGTERM, lambda *_: win.after_idle(win.destroy))
    conn.start()
    writer = None
    timeline = (run / 'timeline.jsonl').open('a', buffering=1)
    segment_started = 0
    start = time.monotonic()
    prev_summary = None
    tick_index = 0
    def tick():
        nonlocal writer, segment_started, prev_summary, tick_index
        now = time.monotonic()
        frames = conn.frames.copy()
        canvas, states = compose(frames, args.wide_review)
        if conn.proc and not conn.done.is_set() and now - conn.last_rx > 70:
            proc = conn.proc
            if proc is not None:
                proc.terminate()
        if writer is not None and now - segment_started >= 60:
            writer.release()
            writer = None
        if writer is None and frames and any(now - frame[0] < 2 for frame in frames.values()):
            segment_started = now
            filename = 'monitor-' + dt.datetime.now().strftime('%H%M%S') + '.avi'
            writer = cv2.VideoWriter(str(run / filename), cv2.VideoWriter_fourcc(*'MJPG'), REC_FPS, (canvas.shape[1],canvas.shape[0]))
            if not writer.isOpened():
                raise OSError('cannot open ' + filename)
            tick.filename, tick.index = filename, 0
        if writer is not None:
            writer.write(canvas)
            timeline.write(json.dumps(dict(wall_ns=time.time_ns(), segment=tick.filename, index=tick.index,
                                            cameras={cam:dict(state=states[cam],stamp_ns=f[2]['stamp_ns'],
                                                              board_segment=f[2]['segment'],board_index=f[2]['index'])
                                                     for cam,f in frames.items()}))+'\n')
            tick.index += 1
        wide = frames.get('wide')
        if args.wide_review:
            if wide is not None and wide[2]['stamp_ns'] != getattr(tick,'display_stamp',None):
                tick.display_stamp = wide[2]['stamp_ns']
                screen.set_image(Image.fromarray(cv2.cvtColor(wide[1],cv2.COLOR_BGR2RGB)))
        else:
            screen.set_image(Image.fromarray(cv2.cvtColor(canvas,cv2.COLOR_BGR2RGB)))
        if not jobs.empty():
            path,error = jobs.get_nowait()
            button.configure(state='normal')
            if error:
                feedback.set('Gemini 复核失败　'+error)
            else:
                feedback.set('已保存 Gemini 单帧　'+path.name)
                popup = tk.Toplevel(win)
                popup.title('Gemini 单帧复核 · '+path.name)
                popup.geometry('900x680')
                view = CameraZoom(popup)
                view.pack(fill='both',expand=True)
                controls(popup,view).pack()
                with Image.open(path) as img:
                    view.set_image(img.copy())
        status = conn.status + '　' + ('工作站正在录像' if writer else '等待新画面开始录像')
        if args.wide_review:
            status += '　广角 '+states['wide']
            if wide:
                status += '　板端 '+dt.datetime.fromtimestamp(wide[2]['stamp_ns']/1e9).strftime('%H:%M:%S.%f')[:-3]
        detail = '　'.join(f'{cam}: {err}' for cam,err in conn.detail.items())
        text.set(status + ('\n'+detail if detail else '') + '\n' + str(run))
        summary = (status, states, detail)
        if summary != prev_summary:
            temp = run / 'status.tmp'
            temp.write_text(json.dumps(dict(status=status, cameras=states, detail=conn.detail,
                                            remote_directory=conn.remote),ensure_ascii=False,indent=2))
            temp.replace(run/'status.json')
            prev_summary = summary
        tick_index = max(tick_index + 1, int((time.monotonic()-start)*REC_FPS)+1)
        next_tick = start + tick_index / REC_FPS
        win.after(max(5,round(1000*(next_tick-time.monotonic()))), tick)
    try:
        tick()
        win.mainloop()
    finally:
        conn.stop()
        if writer is not None:
            writer.release()
        timeline.close()


if __name__ == '__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host',default='astrex')
    parser.add_argument('--address')
    parser.add_argument('--socket')
    parser.add_argument('--wide-review',action='store_true',help='广角 2 Hz 实时，Gemini 点按复核')
    parser.add_argument('--wide-model', choices=['usb 2.0 camera','icspring'],default='usb 2.0 camera')
    parser.add_argument('--output',type=Path,default=OUT)
    run(parser.parse_args())
