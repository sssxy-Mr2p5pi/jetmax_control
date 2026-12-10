"""Shared live provider settings for JetMax's fake and real experiment runs."""
import hashlib
import json
import os
from pathlib import Path
import stat

ROOT = Path(__file__).resolve().parents[1]
SILICONFLOW_URL = 'https://api.siliconflow.cn/v1'


def siliconflow_secret(base_url):
    override = os.environ.get('B1_API_KEY')
    if override:
        return override
    if base_url.rstrip('/') != SILICONFLOW_URL:
        return None
    shared = os.environ.get('SILICONFLOW_API_KEY')
    if shared:
        return shared
    source = ROOT / 'experiments' / 'private' / 'siliconflow.key'
    try:
        fd = os.open(source, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
    except FileNotFoundError:
        return None
    with os.fdopen(fd, 'rb') as f:
        metadata = os.fstat(f.fileno())
        if (not stat.S_ISREG(metadata.st_mode) or stat.S_IMODE(metadata.st_mode) != 0o600
                or metadata.st_uid != os.geteuid() or metadata.st_size > 4096):
            raise ValueError('invalid_siliconflow_credential_file')
        raw = f.read(4097)
    if len(raw) > 4096:
        raise ValueError('invalid_siliconflow_credential_file')
    try:
        key = raw.decode('ascii').strip()
    except UnicodeError:
        raise ValueError('invalid_siliconflow_credential_file') from None
    if any(ord(char) <= 32 or ord(char) >= 127 for char in key):
        raise ValueError('invalid_siliconflow_credential_file')
    return key or None


def model_backend_from_environment(group, *, require_image=False):
    """Build the same configured live model for the fake and hardware experiments."""
    from astrbot_ex.core.decision.backends.openai_json import OpenAIJsonBackend, OpenAIJsonConfig
    if group not in ('B1', 'B2'):
        raise ValueError('a B1 or B2 provider is required')
    pool = None
    if group == 'B1':
        from experiments.direct_route import PhysicalRoutePool
        pool = PhysicalRoutePool()
        url = SILICONFLOW_URL
        model = 'Qwen/Qwen3-VL-8B-Instruct'
        fmt = 'json_schema'
        def secret():
            return siliconflow_secret(url)
    else:
        url, model = os.environ['B2_BASE_URL'], os.environ['B2_MODEL']
        fmt = os.environ.get('B2_RESPONSE_FORMAT', 'json_schema')
        def secret():
            return os.environ.get('B2_API_KEY')
    cfg = OpenAIJsonConfig(base_url=url, model=model, response_format=fmt, require_image=require_image,
                           auth_mode='bearer' if group == 'B1' else os.environ.get('B2_AUTH_MODE', 'bearer'),
                           mode='execute', allow_live_http=True,
                           deadline_ms=int(os.environ.get('B1_DEADLINE_MS', '90000')) if group == 'B1' else 20000)
    return OpenAIJsonBackend(cfg, secret_provider=secret, pool=pool)


def provider_fingerprint(group, *, base_url='', model='', response_format='', require_image=False,
                         upper_generator='', upper_model='', auth_mode=''):
    fields = {'group': group, 'base_url': base_url.rstrip('/'), 'model': model,
              'response_format': response_format, 'require_image': require_image,
              'upper_generator': upper_generator, 'upper_model': upper_model,
              'auth_mode': auth_mode or ('bearer' if group in ('B1', 'B2') else '')}
    raw = json.dumps(fields, sort_keys=True, separators=(',', ':'), allow_nan=False)
    return hashlib.sha256(raw.encode()).hexdigest()
