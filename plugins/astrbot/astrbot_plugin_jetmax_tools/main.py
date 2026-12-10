"""Send JetMax chat instructions to EX through the installed A.E.B bridge."""
import json
from astrbot.api import FunctionTool, ToolSet, star
from astrbot.api.event import AstrMessageEvent, filter
from .upper_tools import NAMES, PROMPT, submit_instruction
from .trial_channel import InferenceSession, socket_path


@star.register('astrbot_plugin_jetmax_tools','JetMax-Control','JetMax 关节工具调用','1.0.0')
class JetMaxTools(star.Star):
    trial_session = None

    async def terminate(self):
        if self.trial_session:
            await self.trial_session.close()
            self.trial_session = None

    async def generator(self, origin):
        provider = await self.context.get_current_chat_provider_id(origin)
        if not provider:
            raise ValueError('no active AstrBot chat provider')

        async def generate(prompt, functions, image_url):
            tools = ToolSet([FunctionTool(**tool) for tool in functions])
            response = await self.context.llm_generate(
                chat_provider_id=provider, prompt=prompt, tools=tools, system_prompt=PROMPT,
                image_urls=[image_url] if image_url else [],
            )
            raw = getattr(response, 'raw_completion', None)
            model = getattr(raw, 'model', None) or getattr(raw, 'model_version', None)
            if not model:
                configured = self.context.get_provider_by_id(provider)
                model = getattr(configured, 'get_model', lambda: None)()
            return response.tools_call_name, response.tools_call_args, model or ('provider:' + provider)
        return generate

    @filter.permission_type(filter.PermissionType.ADMIN)
    @filter.command('jetmax_model_session')
    async def model_session(self, event: AstrMessageEvent):
        """开启或关闭同一主机上用于对照实验的上层模型接口。"""
        operation = event.message_str.partition(' ')[2].strip()
        if operation == '关闭':
            await self.terminate()
            yield event.plain_result('上层模型实验入口已关闭。')
        elif operation == '开启' and not self.trial_session:
            try:
                generate = await self.generator(event.unified_msg_origin)
                self.trial_session = await InferenceSession.start(socket_path(), NAMES, generate)
                yield event.plain_result('已接入当前会话的模型。同机实验结束后请发送 /jetmax_model_session 关闭。')
            except Exception as exc:
                yield event.plain_result('实验入口未能开启（' + type(exc).__name__ + '）。')
        else:
            yield event.plain_result('当前实验入口已开启。' if self.trial_session else '用法：/jetmax_model_session 开启 或 关闭。')

    @filter.permission_type(filter.PermissionType.ADMIN)
    @filter.command('jetmax')
    async def jetmax(self, event: AstrMessageEvent):
        """一个关节动作，例如 /jetmax 将夹爪打开到45度，或 /jetmax 看图 将夹爪闭合到75度。"""
        text = event.message_str.partition(' ')[2].strip()
        if not text or text == '看图':
            yield event.plain_result('请给出关节、目标或增量；臂体动作还需时长。')
            return
        meta = self.context.get_registered_star('astrbot_plugin_astrbotex_interaction')
        bridge = getattr(meta, 'star_cls', None)
        if not bridge or not bridge.upper_ready or bridge.upper_control_occupied():
            yield event.plain_result('A.E.B 控制通道尚未就绪，或机器人仍在执行任务。')
            return
        message_id = getattr(event.message_obj,'message_id',None)
        if not message_id:
            yield event.plain_result('当前消息缺少可去重的 ID。')
            return
        try:
            receipt = await submit_instruction(bridge._upper.control, bridge.upper_settings.control_route_ref,
                                               [event.unified_msg_origin, str(message_id)], text)
            yield event.plain_result(json.dumps(receipt, ensure_ascii=False))
        except Exception as exc:
            # Provider error text may contain request bodies or sensitive connection data.
            yield event.plain_result('工具调用未取得可确认的回执（'+type(exc).__name__+'）。')
