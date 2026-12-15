"""Is Nav2 ready to drive? Its action server exists long before it takes goals: until bt_navigator is
active every goal is refused, and a search would cross off one place after the other."""
import rclpy
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState


def nav_active(node, client, timeout=2.0):
    """client: node.create_client(GetState, '/bt_navigator/get_state'). Spins node meanwhile."""
    if not client.service_is_ready():
        rclpy.spin_once(node, timeout_sec=0.2)
        return False
    future = client.call_async(GetState.Request())
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
    if not future.done():
        client.remove_pending_request(future)
        return False
    return future.result().current_state.id == State.PRIMARY_STATE_ACTIVE
