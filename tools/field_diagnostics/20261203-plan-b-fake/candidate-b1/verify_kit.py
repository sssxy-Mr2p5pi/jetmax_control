"""Verify the extracted JetMax plugin against EX's normal backend and its management probe."""
import argparse
from contextlib import ExitStack
import http.client
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Thread
from unittest.mock import patch

from astrbot_ex.core.api_server import build_server
from astrbot_ex.core.decision.backends import connection
from astrbot_ex.core.decision.backends.openai_json import BindingError

class Observer(BaseHTTPRequestHandler):
    posts = 0
    def do_POST(self):
        type(self).posts += 1
        self.send_error(400)
    def log_message(self, *args):
        pass

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('kit', type=Path)
    parser.add_argument('--public-tls', action='store_true')
    args = parser.parse_args()
    kit = args.kit.resolve()
    assert Path(connection.__file__).resolve().is_relative_to(kit/'ex')
    output = {"test_credential":"synthetic", "motion_requests":0}
    with TemporaryDirectory() as root, patch.dict(os.environ, {'ASTRBOTEX_DATA_DIR':root}), ExitStack() as cleanup:
        server = build_server('127.0.0.1', 0, 20)
        cleanup.callback(server.server_close)
        server.local_plugins.install_zip(kit/'dist/jetmax_joint.zip')
        server.local_plugins.set_enabled('jetmax_joint', True)
        provider = server.decision_service.primitives.provider
        assert provider.requires_physical_model_route
        manager = server.decision_management
        cfg = manager.store.get()['saved']
        cfg['backend'] = 'openai_json'
        cfg['openai_json'].update(mode='execute', allow_live_http=True)
        manager.store.save(cfg, 0, manager.store.ex_session)
        runtime = manager._make_backend(cfg, secret='local-test-fixture')
        probe = manager._make_backend(cfg, probe=True, secret='local-test-fixture')
        cleanup.callback(runtime.close)
        cleanup.callback(probe.close)
        receiver = cleanup.enter_context(ThreadingHTTPServer(('127.0.0.1', 0), Observer))
        thread = Thread(target=receiver.serve_forever, kwargs={'poll_interval':.01}, daemon=True)
        thread.start()
        cleanup.callback(thread.join, 3)
        cleanup.callback(receiver.shutdown)
        # Redirect the TCP endpoint only; run the real kernel route lookup on its connected socket.
        with patch.object(connection, 'open_connection', side_effect=lambda *a, **kw:
                          http.client.HTTPConnection('127.0.0.1', receiver.server_port, timeout=3)):
            t0 = probe.probe()
            assert t0['error_code'] == 'nonphysical_model_route' and not t0['inference_called'], t0
            try:
                runtime.bind_primitive('将夹爪移动到45度。', [], {}, provider=provider)
            except BindingError as exc:
                assert exc.code == 'nonphysical_model_route', exc
                output['binding_error_on_loopback'] = exc.code
            else:
                raise AssertionError('loopback model route was accepted')
        output.update(probe_error_on_loopback=t0['error_code'], receiver_posts=Observer.posts,
                      binding_request_attempts=runtime.transport_statistics()['request_attempts'],
                      probe_request_attempts=probe.transport_statistics()['request_attempts'])
        assert output['binding_request_attempts'] == output['probe_request_attempts'] == Observer.posts == 0
        if args.public_tls:
            timings = {}
            # Only establish verified TLS. No headers, bearer token, image or instruction is sent.
            with probe._pool.connection(probe.config.base_url, 8, timings=timings):
                pass
            assert timings['device'] and timings['tls']
            output.update(public_tls=timings, public_http_posts=probe.transport_statistics()['request_attempts'])
            assert output['public_http_posts'] == 0
    print(json.dumps(output, indent=2))

if __name__ == '__main__':
    main()
