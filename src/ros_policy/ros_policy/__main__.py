"""A random behavioral policy based on FSMs."""
import math
import random
import rclpy

from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import Twist
from std_msgs.msg import Float32MultiArray

from .evaluation import Evaluation
from .fsms import mutate, random_fsm
from .state import State


class Policy(Node):

    def __init__(self) -> None:
        super().__init__("policy")
        param = lambda name, value: self.declare_parameter(name, value).value
        self.max_behaviors = param("max_behaviors", 5)
        self.max_transitions = param("max_transitions", 3)                # per behavior
        self.mutation_rate = param("mutation_rate", 0.2)             # probability of each change (see mutate)
        evaluation_period = param("evaluation_period", 90.0)         # s each FSM runs before being evaluated
        seed = param("seed", -1)                                     # < 0: random
        control_period = param("control_period", 0.1)                # s
        threshold = param("obstacle_threshold", 0.1)                 # proximity in [0,1]
        wall_penalty = param("wall_penalty", 1.0)                    # per step moving against a wall
        transport_reward = param("transport_reward", 1.0)            # per step moving with a prey ahead
        deposit_reward = param("deposit_reward", 1000.0)             # per prey moved into the nest
        removal_factor = param("removal_factor", 1.0)                # per prey moved out of the nest, x deposit_reward
        turn_penalty = param("turn_penalty", 0.1)                    # per step spinning in place at full speed
        backward_penalty = param("backward_penalty", 0.1)            # per step moving backward at full speed

        self.rng = rng = random.Random(None if seed < 0 else seed)
        self.robot = State(step_counter=0, proximity=[0.0] * 7, ground=[], motors=[0.0, 0.0])
        self.fsm = random_fsm(self.robot, self.max_behaviors, self.max_transitions, rng)
        self.fsm.state.reset()  # the FSM resets only the states it enters
        self.evaluation = Evaluation(self.robot, threshold, wall_penalty, transport_reward, deposit_reward,
                                     removal_factor, turn_penalty, backward_penalty)
        self.get_logger().info(
            f"random FSM: {len(self.fsm.behaviors)} behaviors, {len(self.fsm.transitions)} transitions"
        )
        self.best, self.best_score = self.fsm, -math.inf  # the first evaluation always sets it

        self.cmd_vel_pub = self.create_publisher(Twist, "cmd_vel", 10)
        self.create_subscription(Float32MultiArray, "proximity", self._on_proximity, 10)
        self.create_subscription(Float32MultiArray, "ground", self._on_ground, 10)
        self.create_timer(control_period, self._step)
        self.create_timer(evaluation_period, self._evaluate)

    def _on_proximity(self, msg: Float32MultiArray) -> None:
        self.robot.proximity = list(msg.data)

    def _on_ground(self, msg: Float32MultiArray) -> None:
        self.robot.ground = list(msg.data)

    def _step(self) -> None:
        previous = self.fsm.state
        self.fsm.step()
        if self.fsm.state is not previous:
            self._log_switch(previous)
        self.evaluation.step()
        self.robot.step_counter += 1

        linear, angular = self.robot.direction()
        cmd = Twist()
        cmd.linear.x = float(linear)
        cmd.angular.z = float(angular)
        self.cmd_vel_pub.publish(cmd)

    def _evaluate(self) -> None:
        """Score the running FSM, keep it if the best so far, then run a mutant of the best."""
        score = self.evaluation.score
        if score >= self.best_score:
            self.best, self.best_score = self.fsm, score
        self.get_logger().info(f"FSM score {score:.3f} (best {self.best_score:.3f})")
        self.fsm = mutate(self.best, self.robot, self.max_behaviors, self.max_transitions, self.mutation_rate, self.rng)
        self.fsm.state.reset() # the FSM resets only the states it enters
        self.evaluation.reset()
        self.get_logger().info(
            f"mutant FSM: {len(self.fsm.behaviors)} behaviors, {len(self.fsm.transitions)} transitions"
        )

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
