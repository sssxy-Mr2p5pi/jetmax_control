import asyncio
from pathlib import Path
import sys
import time
from types import SimpleNamespace
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'plugins'/'astrbot'/'astrbot_plugin_jetmax_tools'))
from upper_tools import advertised_tools, run_tool_call, digest, NAMES, explicit_parameters, submit_instruction

def tools():
    items=[]
    for name in sorted(NAMES):
        joint=name.removeprefix('jetmax_')
        spec={'type':'object','additionalProperties':False,'required':['joint','params','action_id'],
              'properties':{'joint':{'enum':[joint]},'action_id':{'enum':[joint+'.move']},
                            'params':{'type':'object','required':['mode','target_deg'],'additionalProperties':False,
                                      'properties':{'mode':{'enum':['absolute']},'target_deg':{'type':'integer'}}}}}
        items.append({'type':'function','function':{'name':name,'description':joint,'parameters':spec}})
    return items

class Channel:
    robot_id='jetmax'
    peer=b'EX'
    def __init__(self):self.payloads=[]
    async def capabilities(self,peer,*,refresh):
        return {'input_ready':True,'ex_session':'current','primitive_tools':tools(),'catalog_version':'catalog'}
    async def inject(self,peer,batch):
        self.payloads.append(batch.to_dict())
        return SimpleNamespace(to_dict=lambda:{'status':'injected','sent':True})

class UpperToolTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        self.ch=Channel()
        self.action={'joint':'gripper','action_id':'gripper.move','params':{'mode':'absolute','target_deg':75}}
    async def test_plan_b_forwards_raw_text_with_a_stable_event_identity(self):
        for text in ('将夹爪闭合到75度', '看图 将夹爪闭合到75度'):
            event = ['session', text]
            for _ in range(2):
                await submit_instruction(self.ch, 'route', event, text)
            batch, retry = self.ch.payloads[-2:]
            self.assertEqual(batch, retry)
            self.assertEqual(batch['segments'], [{'segment_id':'s0', 'ordinal':0, 'text':text}])
            self.assertEqual(batch['ex_session'], 'current')
        self.assertNotEqual(self.ch.payloads[0]['batch_id'], self.ch.payloads[-1]['batch_id'])

    async def test_model_receives_all_tools_and_returned_arguments_reach_aeb(self):
        async def generate(text,options,image):
            self.assertEqual(text,'闭合到75度')
            self.assertEqual({t['name'] for t in options},NAMES)
            self.assertIsNone(image)
            return ['jetmax_gripper'],[self.action],'host-fixture'
        args=self.ch,'route','event123','闭合到75度',generate
        out=await run_tool_call(*args)
        self.assertTrue(out['sent'])
        self.assertEqual(out['upper_model'],'host-fixture')
        self.assertEqual(self.ch.payloads[0]['segments'][0]['structured_action'],self.action)
        await run_tool_call(*args)
        self.assertEqual(self.ch.payloads[0],self.ch.payloads[1])
    async def test_need_input_and_malformed_replies_send_nothing(self):
        for names,args in [([],[]),(['jetmax_arm_base'],[self.action]),
                           (['jetmax_gripper']*2,[self.action]*2),
                           (['jetmax_gripper'],[{**self.action,'params':{'mode':'absolute','target_deg':75.0}}])]:
            async def generate(*unused):return names,args,'fixture'
            if not names:
                result=await run_tool_call(self.ch,'r','id','稍微打开一点',generate)
                self.assertEqual(result['status'],'needs_input')
            else:
                with self.assertRaises(ValueError):await run_tool_call(self.ch,'r','id','test',generate)
        self.assertFalse(self.ch.payloads)
    async def test_invented_angle_for_ambiguous_text_does_not_reach_ex(self):
        async def guess(*args):return ['jetmax_gripper'],[self.action],'fixture'
        result=await run_tool_call(self.ch,'r','id','稍微打开一点',guess)
        self.assertEqual(result['status'],'needs_input')
        self.assertFalse(self.ch.payloads)
    async def test_stale_image_rejected_before_model(self):
        import hashlib
        raw=b'\xff\xd8\xff\xd9'
        async def capture():return raw,{'sha256':hashlib.sha256(raw).hexdigest(),'stamp_ns':time.time_ns()-10**9}
        async def generate(*args):self.fail('stale frame sent upstream')
        with self.assertRaisesRegex(ValueError,'stale'):
            await run_tool_call(self.ch,'r','id','图',generate,acquire_image=capture)
        self.assertFalse(self.ch.payloads)

    async def test_text_omits_visual_field_and_refuses_a_visual_claim(self):
        visual = {'jaw_posture': 'unknown'}
        source = await self.ch.capabilities(self.ch.peer, refresh=True)
        for tool in source['primitive_tools']:
            tool['function']['parameters']['properties']['vision_check'] = {'type': 'object'}
        async def capabilities(*args, **kwargs):
            return source
        self.ch.capabilities = capabilities
        async def generate(text, options, image):
            self.assertIsNone(image)
            for tool in options:
                self.assertNotIn('vision_check', tool['parameters']['properties'])
            return ['jetmax_gripper'], [{**self.action, 'vision_check': visual}], 'fixture'
        with self.assertRaises(ValueError):
            await run_tool_call(self.ch, 'route', 'id', '夹爪闭合到75度', generate)
        self.assertFalse(self.ch.payloads)
        image_tools = advertised_tools(source, with_image=True)
        for tool in image_tools.values():
            self.assertIn('vision_check', tool['parameters']['properties'])

    def test_numbers_duration_and_units_cannot_be_swapped_or_reused(self):
        arm = {'params': {'mode':'absolute', 'target_raw':650, 'duration_ms':120}}
        self.assertTrue(explicit_parameters('目标六百五十刻度，运动一百二十毫秒', arm))
        self.assertFalse(explicit_parameters('运动120毫秒', arm))
        self.assertFalse(explicit_parameters('目标120刻度，运动650毫秒', arm))
        self.assertFalse(explicit_parameters('目标650.5刻度，运动120毫秒', arm))
        same = {'params': {'mode':'absolute', 'target_raw':120, 'duration_ms':120}}
        self.assertFalse(explicit_parameters('运动120毫秒', same))
        self.assertFalse(explicit_parameters('移动负12刻度', {'params': {'mode':'delta', 'delta_raw':12}}))

    def test_a_and_b_use_the_same_evidence_for_the_trial_instructions(self):
        from astrbot_ex.core.decision.backends.openai_json import _grounded
        arm = {'params': {'mode':'absolute','target_raw':650,'duration_ms':120}}
        for text, expected in [
                ('目标650 raw，120 ms', True), ('目标650，编号120', False),
                ('目标650 raw，编号120', False), ('目标650 raw或655 raw，120 ms', False),
                ('目标650.5 raw，120 ms', False), ('目标6.50e2 raw，120 ms', False),
                ('目标六百五十刻度，一百二十毫秒', True)]:
            with self.subTest(text=text):
                self.assertEqual(explicit_parameters(text, arm), expected)
                self.assertEqual(_grounded(text, arm), expected)
