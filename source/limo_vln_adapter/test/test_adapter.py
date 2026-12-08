from geometry_msgs.msg import TwistStamped

from limo_vln_adapter.adapter import to_twist


def test_clamps_and_drops_unused_axes():
    msg = TwistStamped()
    msg.twist.linear.x, msg.twist.linear.y, msg.twist.angular.z = 0.8, 0.2, -2.0
    out = to_twist(msg, 0.3, 1.0)
    assert (out.linear.x, out.linear.y, out.angular.z) == (0.3, 0.0, -1.0)


def test_passes_small_commands():
    msg = TwistStamped()
    msg.twist.linear.x, msg.twist.angular.z = -0.1, 0.4
    out = to_twist(msg, 0.3, 1.0)
    assert (out.linear.x, out.angular.z) == (-0.1, 0.4)
