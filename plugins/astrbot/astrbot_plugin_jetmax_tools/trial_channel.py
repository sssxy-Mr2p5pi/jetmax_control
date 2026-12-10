"""Local inference-only adapter for trials run from the same account as AstrBot."""
import asyncio
import base64
import hashlib
import json
import os
from dataclasses import dataclass
from pathlib import Path
import stat
import struct
import time

_LIMIT = 8 * 1024 * 1024


def socket_path():
    return Path(os.environ.get('JETMAX_TRIAL_SOCKET', '~/.cache/jetmax-control/astrbot-trial/model.sock')).expanduser()


async def receive(reader):
    size, = struct.unpack('!I', await reader.readexactly(4))
    if not 0 < size <= _LIMIT:
        raise ValueError('invalid trial message size')
    return json.loads(await reader.readexactly(size))


async def send(writer, value):
    raw = json.dumps(value, ensure_ascii=False, allow_nan=False).encode('utf-8')
    if len(raw) > _LIMIT:
        raise ValueError('trial message too large')
    writer.write(struct.pack('!I', len(raw)) + raw)
    await writer.drain()


def check_request(data, names):
    text, tools, image = data['text'], data['tools'], data['image']
    if not isinstance(text, str) or not 0 < len(text) <= 4096:
        raise ValueError('expected a single instruction')
    if not isinstance(tools, list) or len(tools) != len(names) or {item['name'] for item in tools} != names:
        raise ValueError('expected the four JetMax tools')
    image_sha256 = None
    if image is not None:
        prefix = 'data:image/jpeg;base64,'
        if not isinstance(image, str) or not image.startswith(prefix):
            raise ValueError('expected inline JPEG')
        raw = base64.b64decode(image[len(prefix):], validate=True)
        if not raw.startswith(b'\xff\xd8') or not raw.endswith(b'\xff\xd9'):
            raise ValueError('invalid JPEG')
        image_sha256 = hashlib.sha256(raw).hexdigest()
    return (text, tools, image), image_sha256


@dataclass
class Reply:
    names: list
    arguments: list
    model: str
    model_elapsed_ms: float
    request_image_sha256: str | None = None

    def __iter__(self):
        return iter((self.names, self.arguments, self.model))


class InferenceSession:
    """A manually enabled, same-user Unix socket. It only returns model output."""

    @classmethod
    async def start(cls, path, names, generate):
        path.parent.mkdir(parents=True, exist_ok=True, mode=0o700)
        parent = path.parent.lstat()
        if not stat.S_ISDIR(parent.st_mode) or parent.st_uid != os.getuid() or parent.st_mode & 0o077:
            raise ValueError('trial socket needs a private, owned parent directory')
        if path.exists() or path.is_symlink():
            raise FileExistsError('trial socket already exists')
        self = cls()
        self.lock = asyncio.Lock()
        async def handle(reader, writer):
            try:
                request = await asyncio.wait_for(receive(reader), 8)
                args, image_sha256 = check_request(request, names)
                if self.lock.locked():
                    raise RuntimeError('model busy')
                async with self.lock:
                    started = time.monotonic_ns()
                    names_out, arguments, model = await asyncio.wait_for(generate(*args), 120)
                    elapsed = (time.monotonic_ns() - started) / 1e6
                await send(writer, dict(names=names_out, arguments=arguments, model=model, model_elapsed_ms=elapsed,
                                        request_image_sha256=image_sha256))
            except Exception as exc:
                try:
                    await send(writer, {'error': type(exc).__name__})
                except (ConnectionError, BrokenPipeError):
                    pass
            finally:
                writer.close()
                await writer.wait_closed()
        self.path = path
        self.server = await asyncio.start_unix_server(handle, path=str(path))
        path.chmod(0o600)
        self.key = path.stat().st_ino
        return self

    async def close(self):
        self.server.close()
        await self.server.wait_closed()
        try:
            if self.path.lstat().st_ino == self.key:
                self.path.unlink()
        except FileNotFoundError:
            pass


async def generate(text, tools, image):
    reader, writer = await asyncio.wait_for(asyncio.open_unix_connection(str(socket_path())), 3)
    try:
        await send(writer, {'text': text, 'tools': tools, 'image': image})
        result = await asyncio.wait_for(receive(reader), 130)
        if 'error' in result:
            raise RuntimeError('AstrBot trial generation failed: ' + result['error'])
        return Reply(**result)
    finally:
        writer.close()
        await writer.wait_closed()
