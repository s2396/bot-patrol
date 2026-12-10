#!/usr/bin/env python3
# 7.5.3 语音播放服务节点
#
# 对外提供 Service：/speech_text (patrol_missions/srv/SpeechText)
# 收到文本后调用系统语音合成程序朗读。
# 后端优先级：espeak-ng > espeak > spd-say（自动探测，可用 engine 参数指定）
# 语言：auto 时按文本内容自动选（中文 -> cmn，其他 -> en）
import shutil
import subprocess

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from patrol_interfaces.srv import SpeechText

# 后端 -> 命令构造函数（text, language, rate）
ENGINE_BUILDERS = {
    'espeak-ng': lambda text, language, rate: [
        'espeak-ng', '-v', language, '-s', str(rate), text],
    'espeak': lambda text, language, rate: [
        'espeak', '-v', language, '-s', str(rate), text],
    'spd-say': lambda text, language, rate: [
        'spd-say', '-w', '-l', language, '-r', '0', text],
}

CHINESE_CODES = ('zh', 'zh-cn', 'zh_cn', 'chinese', 'cmn', 'mandarin')
ENGLISH_CODES = ('en', 'en-us', 'en_us', 'english')


def has_chinese(text):
    """文本里是否包含汉字。"""
    return any('\u4e00' <= char <= '\u9fff' for char in text)


class SpeechTextServer(Node):
    def __init__(self):
        super().__init__('speech_text_server')

        self.declare_parameter('service_name', '/speech_text')
        self.declare_parameter('engine', 'auto')
        self.declare_parameter('language', 'auto')
        self.declare_parameter('rate', 160)
        self.declare_parameter('wait', True)
        self.declare_parameter('timeout', 30.0)

        self.service_name = self.get_parameter(
            'service_name').get_parameter_value().string_value
        self.language = self.get_parameter(
            'language').get_parameter_value().string_value
        self.rate = self.get_parameter('rate').get_parameter_value().integer_value
        self.wait = self.get_parameter('wait').get_parameter_value().bool_value
        self.timeout = self.get_parameter('timeout').get_parameter_value().double_value
        self.engine = self._select_engine(
            self.get_parameter('engine').get_parameter_value().string_value)

        self.srv = self.create_service(
            SpeechText, self.service_name, self.handle_speech_text,
            callback_group=ReentrantCallbackGroup())

        if self.engine is None:
            self.get_logger().warn(
                '未找到语音合成程序（espeak-ng / espeak / spd-say），服务只会打印文本')
        else:
            self.get_logger().info(
                f'语音播放服务已就绪：{self.service_name}，后端 {self.engine}，'
                f'语言 {self.language}，语速 {self.rate}')

    @staticmethod
    def _select_engine(engine):
        engine = (engine or 'auto').strip().lower()
        if engine == 'auto':
            for name in ENGINE_BUILDERS:
                if shutil.which(name):
                    return name
            return None
        if shutil.which(engine):
            return engine
        return None

    def _resolve_language(self, text):
        """把 zh / en 之类的写法映射成 espeak-ng 认识的语言代码。"""
        language = (self.language or 'auto').strip().lower()
        if language in ('auto', ''):
            return 'cmn' if has_chinese(text) else 'en'
        if language in CHINESE_CODES:
            return 'cmn'
        if language in ENGLISH_CODES:
            return 'en'
        return language

    def _build_command(self, text, language):
        command = ENGINE_BUILDERS[self.engine](text, language, self.rate)
        if self.engine == 'spd-say' and not self.wait:
            command.remove('-w')
        return command

    def handle_speech_text(self, request, response):
        text = (request.text or '').strip()
        if not text:
            response.success = False
            response.message = '播报文本为空'
            return response

        language = self._resolve_language(text)
        self.get_logger().info(
            f'收到播报请求（{self.engine}，语言 {language}）：{text}')

        if self.engine is None:
            response.success = False
            response.message = '未找到可用的语音合成程序'
            return response

        command = self._build_command(text, language)
        try:
            result = subprocess.run(
                command, timeout=self.timeout, capture_output=True, text=True)
        except subprocess.TimeoutExpired:
            response.success = False
            response.message = '播报超时'
            self.get_logger().error(f'播报超时：{text}')
            return response
        except Exception as exc:  # noqa: BLE001
            response.success = False
            response.message = f'播报失败：{exc}'
            self.get_logger().error(f'播报失败：{exc}')
            return response

        if result.returncode != 0:
            detail = (result.stderr or '').strip().splitlines()
            response.success = False
            response.message = detail[-1] if detail else '语音合成程序返回非零值'
            self.get_logger().error(
                f'播报命令执行失败（{result.returncode}）：{response.message}')
            return response

        response.success = True
        response.message = '播报完成'
        return response


def main(args=None):
    rclpy.init(args=args)
    node = SpeechTextServer()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
