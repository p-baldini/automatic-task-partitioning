"""A random behavioral policy based on FSMs."""
import random
import rclpy

from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import Twist
from std_msgs.msg import Float32MultiArray

from .fsms import random_fsm
from .state import State


class Policy(Node):

    def __init__(self) -> None:
        super().__init__("policy")
        param = lambda name, value: self.declare_parameter(name, value).value
        max_behaviors = param("max_behaviors", 5)
        max_transitions = param("max_transitions", 3)                # per behavior
        seed = param("seed", -1)                                     # < 0: random
        control_period = param("control_period", 0.1)                # s

        rng = random.Random(None if seed < 0 else seed)
        self.robot = State(step_counter=0, proximity=[0.0] * 7, ground=[], motors=[0.0, 0.0])
        self.fsm = random_fsm(self.robot, max_behaviors, max_transitions, rng)
        self.fsm.state.reset()  # the FSM resets only the states it enters
        self.get_logger().info(
            f"random FSM: {len(self.fsm.behaviors)} behaviors, {len(self.fsm.transitions)} transitions"
        )

        self.cmd_vel_pub = self.create_publisher(Twist, "cmd_vel", 10)
        self.create_subscription(Float32MultiArray, "proximity", self._on_proximity, 10)
        self.create_subscription(Float32MultiArray, "ground", self._on_ground, 10)
        self.create_timer(control_period, self._step)

    def _on_proximity(self, msg: Float32MultiArray) -> None:
        self.robot.proximity = list(msg.data)

    def _on_ground(self, msg: Float32MultiArray) -> None:
        self.robot.ground = list(msg.data)

    def _step(self) -> None:
        previous = self.fsm.state
        self.fsm.step()
        if self.fsm.state is not previous:
            self._log_switch(previous)
        self.robot.step_counter += 1

        linear, angular = self.robot.direction()
        cmd = Twist()
        cmd.linear.x = float(linear)
        cmd.angular.z = float(angular)
        self.cmd_vel_pub.publish(cmd)

    def _log_switch(self, previous) -> None:
        name = lambda b: f"{type(b).__name__}#{self.fsm.behaviors.index(b)}"
        zone = self.robot.zone
        self.get_logger().debug(f"{name(previous)} -> {name(self.fsm.state)} ({zone and zone.value})")

    def stop(self) -> None:
        self.cmd_vel_pub.publish(Twist())


def main() -> None:
    # Keep the context alive on Ctrl+C, so the final stop command can still be published
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Policy()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
