import asyncio
import base64
import hashlib
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from plugins.astrbot.astrbot_plugin_jetmax_tools import trial_channel
from plugins.astrbot.astrbot_plugin_jetmax_tools.upper_tools import NAMES


class UpperTrialSessionTests(unittest.IsolatedAsyncioTestCase):
    async def test_model_identity_arguments_and_single_generation_on_local_socket(self):
        tools = [{'name': key} for key in sorted(NAMES)]
        calls = []
        async def model(text, declarations, image):
            calls.append((text, declarations, image))
            return ['jetmax_gripper'], [{'joint':'gripper'}], 'upper-model-fixture'
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)/'session.sock'
            server = await trial_channel.InferenceSession.start(path, NAMES, model)
            try:
                self.assertEqual(path.stat().st_mode & 0o777, 0o600)
                with patch.dict(os.environ, {'JETMAX_TRIAL_SOCKET':str(path)}):
                    result = await trial_channel.generate('夹爪闭合到75度', tools, None)
                    self.assertEqual(tuple(result), (['jetmax_gripper'], [{'joint':'gripper'}], 'upper-model-fixture'))
                    self.assertGreaterEqual(result.model_elapsed_ms, 0)
                    self.assertIsNone(result.request_image_sha256)
                    raw = b'\xff\xd8sample\xff\xd9'
                    uri = 'data:image/jpeg;base64,' + base64.b64encode(raw).decode()
                    pictured = await trial_channel.generate('看图', tools, uri)
                    self.assertEqual(pictured.request_image_sha256, hashlib.sha256(raw).hexdigest())
                    with self.assertRaises(RuntimeError):
                        await trial_channel.generate('test', tools, 'file:///elsewhere')
                    with self.assertRaises(RuntimeError):
                        await trial_channel.generate('test', [], None)
                self.assertEqual(calls, [('夹爪闭合到75度', tools, None), ('看图', tools, uri)])
            finally:
                await server.close()
            self.assertFalse(path.exists())
