import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String


class FaceDetection(Node):

    def __init__(self):
        super().__init__('face_detection')

        self.declare_parameter('image_topic', '/crib_camera/image_raw')
        self.declare_parameter('box', [296, 190, 344, 244])
        self.declare_parameter('visible_threshold', 0.5)
        self.declare_parameter('covered_threshold', 0.15)
        self.declare_parameter('frames_to_switch', 3)
        self.declare_parameter('stale_seconds', 2.0)
        self.declare_parameter('save_path', '')

        self.box = list(self.get_parameter('box').value)
        self.visible_threshold = self.get_parameter('visible_threshold').value
        self.covered_threshold = self.get_parameter('covered_threshold').value
        self.frames_to_switch = self.get_parameter('frames_to_switch').value
        self.stale_seconds = self.get_parameter('stale_seconds').value
        self.save_path = self.get_parameter('save_path').value

        self.state = 'unknown'
        self.candidate = 'unknown'
        self.count = 0
        self.last_frame_time = None

        topic = self.get_parameter('image_topic').value
        self.sub = self.create_subscription(Image, topic, self.image_callback, 10)
        self.pub = self.create_publisher(String, '/bassinet/face_covered', 10)
        self.timer = self.create_timer(0.5, self.stale_check)

        self.get_logger().info(f'Face detection listening on {topic}')

    def to_rgb(self, msg):
        if msg.encoding not in ('rgb8', 'bgr8'):
            return None
        if msg.width == 0 or msg.height == 0 or msg.step < msg.width * 3:
            return None
        if len(msg.data) < msg.step * msg.height:
            return None
        rows = np.frombuffer(bytes(msg.data), dtype=np.uint8)[:msg.step * msg.height]
        rgb = rows.reshape(msg.height, msg.step)[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
        if msg.encoding == 'bgr8':
            rgb = rgb[:, :, ::-1]
        return rgb

    def skin_fraction(self, rgb):
        x1, y1, x2, y2 = self.box
        height, width, _ = rgb.shape
        if not (0 <= x1 < x2 <= width and 0 <= y1 < y2 <= height):
            return None
        patch = rgb[y1:y2, x1:x2].astype(int)
        r = patch[:, :, 0]
        g = patch[:, :, 1]
        b = patch[:, :, 2]
        skin = (r > 80) & (r > g + 10) & (r > b + 25)
        return float(skin.mean())

    def classify(self, rgb):
        if rgb is None:
            return 'unknown', None
        gray = rgb.mean(axis=2)
        if gray.mean() < 15 or gray.std() < 5:
            return 'unknown', None
        fraction = self.skin_fraction(rgb)
        if fraction is None:
            return 'unknown', None
        if fraction >= self.visible_threshold:
            return 'visible', fraction
        if fraction <= self.covered_threshold:
            return 'covered', fraction
        return 'unknown', fraction

    def image_callback(self, msg):
        self.last_frame_time = self.get_clock().now()
        rgb = self.to_rgb(msg)

        if self.save_path and rgb is not None:
            np.save(self.save_path, rgb)
            self.get_logger().info(f'Saved one frame to {self.save_path}')
            self.save_path = ''

        result, fraction = self.classify(rgb)
        self.update(result, fraction)

    def update(self, result, fraction):
        if result == self.candidate:
            self.count += 1
        else:
            self.candidate = result
            self.count = 1

        if self.candidate != self.state and self.count >= self.frames_to_switch:
            self.state = self.candidate
            shown = 'n/a' if fraction is None else f'{fraction:.2f}'
            self.get_logger().info(f'Face {self.state} (skin fraction {shown})')

        msg = String()
        msg.data = self.state
        self.pub.publish(msg)

    def stale_check(self):
        if self.last_frame_time is None:
            age = None
        else:
            age = (self.get_clock().now() - self.last_frame_time).nanoseconds / 1e9

        if age is None or age > self.stale_seconds:
            if self.state != 'unknown':
                self.get_logger().warning('No recent camera frames, face state unknown')
            self.state = 'unknown'
            self.candidate = 'unknown'
            self.count = 0
            msg = String()
            msg.data = 'unknown'
            self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = FaceDetection()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
