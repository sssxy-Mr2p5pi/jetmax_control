import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import provider_options


class ProviderOptionsTests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.root = Path(self.directory.name)
        self.enterContext(patch.object(provider_options, 'ROOT', self.root))
        self.enterContext(patch.dict(os.environ, {}, clear=True))
        self.path = self.root / 'experiments' / 'private' / 'siliconflow.key'
        self.path.parent.mkdir(parents=True)
        self.path.write_text('file-fixture\n')
        self.path.chmod(0o600)

    def test_secret_precedence_and_endpoint_scope(self):
        secret = provider_options.siliconflow_secret
        url = provider_options.SILICONFLOW_URL
        self.assertEqual(secret(url), 'file-fixture')
        os.environ['SILICONFLOW_API_KEY'] = 'environment-fixture'
        self.assertEqual(secret(url + '/'), 'environment-fixture')
        for target in ('https://unrelated.example/v1', url + '/different', 'http://api.siliconflow.cn/v1'):
            self.assertIsNone(secret(target))
        os.environ['B1_API_KEY'] = 'explicit-group-fixture'
        self.assertEqual(secret(url), 'explicit-group-fixture')
        self.assertEqual(secret('https://custom.example/v1'), 'explicit-group-fixture')

    def test_reject_exposed_or_linked_file(self):
        self.path.chmod(0o644)
        with self.assertRaises(ValueError):
            provider_options.siliconflow_secret(provider_options.SILICONFLOW_URL)
        target = self.path.with_suffix('.copy')
        self.path.rename(target)
        self.path.symlink_to(target)
        with self.assertRaises(OSError):
            provider_options.siliconflow_secret(provider_options.SILICONFLOW_URL)

    def test_b1_default_and_b2_separation(self):
        b1 = provider_options.model_backend_from_environment('B1')
        self.addCleanup(b1.close)
        self.assertEqual(b1.config.response_format, 'json_schema')
        self.assertEqual(b1.config.model, 'Qwen/Qwen3-VL-8B-Instruct')
        self.assertEqual(b1._secret_provider(), 'file-fixture')
        os.environ.update(B2_BASE_URL='http://127.0.0.1:9000/v1', B2_MODEL='local')
        b2 = provider_options.model_backend_from_environment('B2')
        self.addCleanup(b2.close)
        self.assertIsNone(b2._secret_provider())


if __name__ == '__main__':
    unittest.main()
