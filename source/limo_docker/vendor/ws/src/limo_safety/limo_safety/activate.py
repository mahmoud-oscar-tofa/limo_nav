"""Bring the collision monitor to active, and keep trying until it is.

nav2's lifecycle_manager calls each transition once and waits for the answer. On the robot (Fast DDS
discovery server) that answer can get lost: "failed to send response to
/collision_monitor/change_state (timeout)". The collision monitor then stays configured but never
active, nothing reaches /cmd_vel, and the robot does not move while Nav2 and the tests think it
does. This node instead asks for the current state, requests the next transition, and repeats with
timeouts until every node is active; a lost answer only costs one retry. (The same as limo_mapping's
activate; a copy, so the safety layer needs no other package of ours.)

  ros2 run limo_safety activate --ros-args -p node_names:="['collision_monitor']"
"""
import rclpy
from lifecycle_msgs.msg import State, Transition
from lifecycle_msgs.srv import ChangeState, GetState
from rclpy.node import Node

NEXT = {State.PRIMARY_STATE_UNCONFIGURED: Transition.TRANSITION_CONFIGURE,
        State.PRIMARY_STATE_INACTIVE: Transition.TRANSITION_ACTIVATE}


class Activator(Node):
    def __init__(self):
        super().__init__('lifecycle_activate')
        self.declare_parameter('node_names', ['collision_monitor'])
        self.declare_parameter('call_timeout', 5.0)
        self.names = list(self.get_parameter('node_names').value)
        self.timeout = self.get_parameter('call_timeout').value
        self.get_clients = {n: self.create_client(GetState, f'{n}/get_state') for n in self.names}
        self.change_clients = {n: self.create_client(ChangeState, f'{n}/change_state') for n in self.names}

    def call(self, client, request):
        if not client.wait_for_service(timeout_sec=self.timeout):
            return None
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=self.timeout)
        if not future.done():
            client.remove_pending_request(future)
            return None
        return future.result()

    def state(self, name):
        result = self.call(self.get_clients[name], GetState.Request())
        return None if result is None else result.current_state.id

    def step(self, name):
        """One attempt to move name towards active. True once it is active."""
        state = self.state(name)
        if state == State.PRIMARY_STATE_ACTIVE:
            return True
        if state not in NEXT:
            self.get_logger().info(f'{name}: state {state}, waiting')
            return False
        transition = NEXT[state]
        self.get_logger().info(f'{name}: {"configure" if transition == Transition.TRANSITION_CONFIGURE else "activate"}')
        self.call(self.change_clients[name], ChangeState.Request(transition=Transition(id=transition)))
        return False

    def run(self):
        pending = list(self.names)
        while rclpy.ok() and pending:
            pending = [n for n in pending if not self.step(n)]
            if pending:
                rclpy.spin_once(self, timeout_sec=1.0)
        self.get_logger().info(f'active: {", ".join(self.names)}')


def main():
    rclpy.init()
    node = Activator()
    node.run()
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
