import math
import random

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32, String


class RadarSim(Node):

    def __init__(self):
        super().__init__('radar_sim')

        self.rate_hz = 10.0
        self.breaths_per_min = 40.0
        self.amplitude_mm = 1.0
        self.noise_std_mm = 0.2

        self.mode = 'normal'
        self.t = 0.0
        self.dt = 1.0 / self.rate_hz

        self.publisher_ = self.create_publisher(Float32, '/radar/chest_displacement', 10)
        self.mode_sub = self.create_subscription(String, '/radar_sim/mode', self.mode_callback, 10)
        self.timer = self.create_timer(self.dt, self.timer_callback)

        self.get_logger().info('Radar sim started in "normal" mode')

    def mode_callback(self, msg):
        if msg.data in ('normal', 'apnea'):
            self.mode = msg.data
            self.get_logger().info(f'Mode switched to "{self.mode}"')
        else:
            self.get_logger().warning(f'Unknown mode "{msg.data}" (use "normal" or "apnea")')

    def timer_callback(self):
        noise = random.gauss(0.0, self.noise_std_mm)

        if self.mode == 'normal':
            freq_hz = self.breaths_per_min / 60.0
            chest = self.amplitude_mm * math.sin(2.0 * math.pi * freq_hz * self.t)
        else:
            chest = 0.0

        msg = Float32()
        msg.data = chest + noise
        self.publisher_.publish(msg)

        self.t += self.dt


def main(args=None):
    rclpy.init(args=args)
    node = RadarSim()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
