from time import monotonic

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Bool, String


class BassinetDecision(Node):

    def __init__(self):
        super().__init__('bassinet_decision')
        self.face = ('unknown', float('-inf'))
        self.breathing = ('unknown', float('-inf'))
        self.covered_episode = False
        self.apnea_episode = False
        self.pickup_allowed = False

        self.alert_pub = self.create_publisher(String, '/bassinet/alert', 10)
        self.pickup_pub = self.create_publisher(Bool, '/bassinet/pickup_allowed', 1)
        self.create_subscription(String, '/bassinet/face_covered', self.on_face, 10)
        self.create_subscription(String, '/breathing/status', self.on_breathing, 10)
        self.create_timer(0.2, self.pickup_heartbeat)

    def on_face(self, msg):
        self.face = (msg.data, monotonic())
        self.publish_pickup()
        if msg.data == 'visible':
            self.covered_episode = False
        elif msg.data == 'covered' and not self.covered_episode:
            self.covered_episode = True
            self.alert_pub.publish(String(data='covered face'))

    def on_breathing(self, msg):
        previous, _ = self.breathing
        self.breathing = (msg.data, monotonic())
        self.publish_pickup()
        if msg.data == 'breathing':
            self.apnea_episode = False
        elif msg.data == 'apnea' and not self.apnea_episode:
            self.apnea_episode = True
            self.alert_pub.publish(String(data='apnea'))
        elif msg.data == 'possible apnea' and previous != 'possible apnea':
            self.get_logger().warning('possible apnea')

    def pickup_heartbeat(self):
        self.publish_pickup(heartbeat=True)

    def publish_pickup(self, *, heartbeat=False):
        now = monotonic()
        face_status, face_time = self.face
        breathing_status, breathing_time = self.breathing
        allowed = (
            face_status == 'visible' and now - face_time < 2.0
            and breathing_status == 'breathing' and now - breathing_time < 2.5
        )
        if heartbeat or allowed != self.pickup_allowed:
            self.pickup_allowed = allowed
            self.pickup_pub.publish(Bool(data=allowed))


def main(args=None):
    rclpy.init(args=args)
    node = BassinetDecision()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
