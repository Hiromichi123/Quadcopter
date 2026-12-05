import rclpy
from rclpy.node import Node
from messages.action import DetectRegion
from rclpy.action import ActionClient
import threading
import sys
import select
import tty
import termios


class KeyboardDetectionClient(Node):
    def __init__(self):
        super().__init__('keyboard_detection_client')
        self.client = ActionClient(self, DetectRegion, 'detect_region')
        self.get_logger().info('Press SPACE to detect region 20, ESC or Ctrl+C to quit.')

        # 启动键盘监听线程
        self.keyboard_thread = threading.Thread(target=self.keyboard_listener, daemon=True)
        self.keyboard_thread.start()

    def detect_region(self):
        if not self.client.server_is_ready():
            self.get_logger().warning("The detect_region Action server is unavailable.")
            return
        future = self.client.send_goal_async(DetectRegion.Goal(region_id=20))
        future.add_done_callback(self._receive_goal_response)

    def _receive_goal_response(self, future):
        goal = future.result()
        if not goal.accepted:
            self.get_logger().warning("Detection goal rejected.")
            return
        goal.get_result_async().add_done_callback(self._receive_result)

    def _receive_result(self, future):
        result = future.result().result
        self.get_logger().info(
            f"Region {result.region_id}: {result.message}, {len(result.detections)} detections"
        )

    def keyboard_listener(self):
        """键盘监听线程"""
        # 保存原始终端设置
        old_settings = termios.tcgetattr(sys.stdin)
        try:
            # 设置终端为原始模式
            tty.setraw(sys.stdin.fileno())

            while rclpy.ok():
                # 检查是否有键盘输入
                if select.select([sys.stdin], [], [], 0.1) == ([sys.stdin], [], []):
                    char = sys.stdin.read(1)

                    if char == ' ':  # 空格键
                        self.detect_region()
                    elif char == '\x1b':  # ESC键
                        self.get_logger().info('ESC pressed, shutting down...')
                        rclpy.try_shutdown()
                        break
                    elif char == '\x03':  # Ctrl+C
                        self.get_logger().info('Ctrl+C pressed, shutting down...')
                        rclpy.try_shutdown()
                        break

        except Exception as e:
            self.get_logger().error(f'Keyboard listener error: {e}')
        finally:
            # 恢复终端设置
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_settings)


def main(args=None):
    rclpy.init(args=args)
    node = KeyboardDetectionClient()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
