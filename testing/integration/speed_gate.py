"""One mission per process. Clamp fresh smoother commands upstream of the safety mux."""
import math
import time

MIN_MM = 50
MAX_MM = 100
TOPIC = '/mission/forward_limit_mm_s'
INPUT = '/course/smoothed'
APPLIED = '/mission/applied_limit_mm_s'
MAX_AGE = 200_000_000


def valid(value):
    return type(value) is int and MIN_MM <= value <= MAX_MM


def bounded(msg, cap):
    if (not valid(cap) or not math.isfinite(msg.linear.x) or msg.linear.x < 0
            or not math.isfinite(msg.angular.z) or abs(msg.angular.z) > .300001
            or any((msg.linear.y, msg.linear.z, msg.angular.x, msg.angular.y))):
        raise ValueError('Invalid velocity or speed limit')
    return min(msg.linear.x, cap/1000.), msg.angular.z


class Gate:
    def __init__(self):
        import rclpy
        from std_msgs.msg import UInt16, Bool
        from geometry_msgs.msg import Twist
        from rclpy.qos import QoSProfile, DurabilityPolicy
        self.twist = Twist
        self.integer = UInt16
        self.node = rclpy.create_node('course_speed_gate')
        self.output = self.node.create_publisher(Twist, '/nav/nav2_cmd_vel', 1)
        self.feedback = self.node.create_publisher(UInt16, APPLIED, 1)
        self.latched = False
        self.cap = None
        self.until = 0
        self.last = 0
        self.node.create_subscription(UInt16, TOPIC, self.limit, 1)
        self.node.create_subscription(Twist, INPUT, self.apply, 1)
        sticky = QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for topic in ('estop','remote_estop','pause'):
            self.node.create_subscription(Bool,'/safety/'+topic,
                                          lambda m:self.stop() if m.data else None,
                                          1 if topic=='estop' else sticky)
        self.node.create_timer(.025,self.check)

    def stop(self):
        if not self.latched:
            self.latched = True
            self.output.publish(self.twist())
            self.feedback.publish(self.integer(data=0))
            self.node.get_logger().warn('Speed gate stopped until a new session')

    def check(self):
        if self.cap is not None and time.monotonic_ns() >= self.until:
            self.stop()
        return not self.latched

    def limit(self, msg, info):
        if not self.check():
            return
        stamp = info['source_timestamp']
        age = time.time_ns()-stamp
        if (not valid(msg.data) or stamp <= self.last or not 0 <= age < MAX_AGE
                or [p.node_name for p in self.node.get_publishers_info_by_topic(TOPIC)] != ['limo_final_mission']):
            self.stop()
            return
        if self.cap != msg.data:
            self.node.get_logger().info(f'Forward cap {msg.data} mm/s')
        self.last = stamp
        self.cap = msg.data
        self.until = time.monotonic_ns()+MAX_AGE-age
        self.feedback.publish(self.integer(data=self.cap))

    def apply(self, msg, info):
        if not self.check() or self.cap is None:
            return
        try:
            if not 0 <= time.time_ns()-info['source_timestamp'] < MAX_AGE:
                raise ValueError('Stale velocity')
            out = self.twist()
            out.linear.x,out.angular.z = bounded(msg,self.cap)
            self.output.publish(out)
        except ValueError:
            self.stop()


if __name__ == '__main__':
    import rclpy
    rclpy.init()
    gate = Gate()
    try:
        rclpy.spin(gate.node)
    except KeyboardInterrupt:
        pass
    finally:
        gate.node.destroy_node()
        rclpy.try_shutdown()
