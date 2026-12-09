
import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class AlertStub(Node):

    def __init__(self):
        super().__init__('alert_stub')

        self.last_status = None

        # Automatic breathing alerts
        self.sub = self.create_subscription(
            String,
            '/breathing/status',
            self.status_callback,
            10
        )

        # Manual alert from David's button
        self.manual_sub = self.create_subscription(
            String,
            '/bassinet/manual_alert',
            self.manual_alert_callback,
            10
        )

        self.get_logger().info(
            'Alert stub listening on /breathing/status '
            'and /bassinet/manual_alert'
        )

    def status_callback(self, msg):
        if msg.data == self.last_status:
            return

        self.last_status = msg.data

        if msg.data == 'apnea':
            self.get_logger().error(
                'ALERT: no breathing detected! '
                '(parent notification + speaker would fire here)'
            )

        elif msg.data == 'possible apnea':
            self.get_logger().warning(
                'Warning: breathing uncertain'
            )

        else:
            self.get_logger().info('Breathing normal')

    def manual_alert_callback(self, msg):
        self.get_logger().warning(
            f'MANUAL ALERT: {msg.data}'
        )


def main(args=None):
    rclpy.init(args=args)
    node = AlertStub()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

