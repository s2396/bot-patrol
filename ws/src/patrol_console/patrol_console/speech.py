"""语音播报客户端：把 /speech_text 调用收敛成不抛异常的 speak()。"""
import threading

try:
    from patrol_interfaces.srv import SpeechText
except Exception:  # noqa: BLE001
    SpeechText = None


class SpeechClient:
    def __init__(self, node, service_name, enabled=True):
        self.service_name = service_name
        self.enabled = bool(enabled)
        self._node = node
        self._error = ''
        self._client = None

        if SpeechText is None:
            self._error = '无法导入 patrol_interfaces/srv/SpeechText'
            node.get_logger().warn(self._error)
        elif self.enabled:
            self._client = node.create_client(SpeechText, service_name)

    def ready(self):
        return bool(self._client is not None
                    and self._client.service_is_ready())

    def snapshot(self):
        return {
            'enabled': self.enabled,
            'service': self.service_name,
            'ready': self.ready(),
            'error': self._error,
        }

    def speak(self, text, timeout=20.0):
        """调用 /speech_text 播报，返回 (成功, 说明)。任何情况都不抛异常。"""
        text = str(text or '').strip()
        if not text:
            return False, '播报文本为空'
        if not self.enabled:
            return False, '语音播报已关闭（enable_speech=false）'
        if self._client is None:
            return False, self._error or '未找到语音服务接口'
        if not self._client.wait_for_service(timeout_sec=0.5):
            self._error = (
                f'语音服务不可用：{self.service_name}'
                '（请确认 speech_text_server 已启动）')
            return False, self._error

        request = SpeechText.Request()
        request.text = text
        event = threading.Event()
        state = {'ok': False, 'message': ''}

        def _done(future):
            try:
                response = future.result()
                state['ok'] = bool(response.success)
                state['message'] = str(getattr(response, 'message', '') or '')
            except Exception as exc:  # noqa: BLE001
                state['ok'] = False
                state['message'] = f'播报调用失败：{exc}'
            finally:
                event.set()

        try:
            self._client.call_async(request).add_done_callback(_done)
        except Exception as exc:  # noqa: BLE001
            self._error = f'播报请求发送失败：{exc}'
            return False, self._error

        if not event.wait(timeout):
            self._error = f'播报超时（{timeout:.0f}s）'
            self._node.get_logger().warn(self._error)
            return False, self._error

        if state['ok']:
            self._error = ''
            return True, state['message'] or '播报完成'
        self._error = state['message'] or '语音合成失败'
        self._node.get_logger().warn(f'播报失败：{self._error}')
        return False, self._error
