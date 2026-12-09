from time import monotonic

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32, String


class BreathingEstimator(Node):

    def __init__(self):
        super().__init__('breathing_estimator')

        self.window_size = 30
        self.motion_threshold = 1.0
        self.filter_period = 1.0

        self.p_stop = 0.05
        self.p_start = 0.05

        self.p_motion_given_breathing = 0.85
        self.p_motion_given_apnea = 0.25

        self.bel_breathing = 0.5
        self.bel_apnea = 0.5

        self.window = []
        self.last_radar_at = None

        self.sub = self.create_subscription(
            Float32, '/radar/chest_displacement', self.radar_callback, 10)
        self.prob_pub = self.create_publisher(Float32, '/breathing/apnea_probability', 10)
        self.status_pub = self.create_publisher(String, '/breathing/status', 10)
        self.timer = self.create_timer(self.filter_period, self.filter_step)

        self.get_logger().info('Breathing estimator (Bayes filter) started')

    def radar_callback(self, msg):
        now = monotonic()
        self.expire_radar_window(now)
        self.last_radar_at = now
        self.window.append(msg.data)
        if len(self.window) > self.window_size:
            self.window.pop(0)

    def expire_radar_window(self, now):
        if self.last_radar_at is not None and now - self.last_radar_at >= 0.5:
            self.window.clear()
            self.last_radar_at = None
            self.bel_breathing = 0.5
            self.bel_apnea = 0.5

    def get_measurement(self):
        movement = max(self.window) - min(self.window)
        return 'motion' if movement > self.motion_threshold else 'no_motion'

    def predict(self):
        prev_b = self.bel_breathing
        prev_a = self.bel_apnea
        self.bel_breathing = (1.0 - self.p_stop) * prev_b + self.p_start * prev_a
        self.bel_apnea = self.p_stop * prev_b + (1.0 - self.p_start) * prev_a

    def update(self, z):
        if z == 'motion':
            like_b = self.p_motion_given_breathing
            like_a = self.p_motion_given_apnea
        else:
            like_b = 1.0 - self.p_motion_given_breathing
            like_a = 1.0 - self.p_motion_given_apnea

        unnorm_b = like_b * self.bel_breathing
        unnorm_a = like_a * self.bel_apnea
        eta = 1.0 / (unnorm_b + unnorm_a)
        self.bel_breathing = eta * unnorm_b
        self.bel_apnea = eta * unnorm_a

    def filter_step(self):
        self.expire_radar_window(monotonic())
        if len(self.window) < self.window_size:
            return

        self.predict()
        z = self.get_measurement()
        self.update(z)

        prob_msg = Float32()
        prob_msg.data = self.bel_apnea
        self.prob_pub.publish(prob_msg)

        status_msg = String()
        if self.bel_apnea > 0.9:
            status_msg.data = 'apnea'
        elif self.bel_apnea > 0.5:
            status_msg.data = 'possible apnea'
        else:
            status_msg.data = 'breathing'
        self.status_pub.publish(status_msg)

        self.get_logger().info(f'z = {z:<9}  P(apnea) = {self.bel_apnea:.3f}  -> {status_msg.data}')


def main(args=None):
    rclpy.init(args=args)
    node = BreathingEstimator()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
