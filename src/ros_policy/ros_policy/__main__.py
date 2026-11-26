"""A random behavioral policy based on FSMs."""
import math
import random
import rclpy

from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import Twist, Vector3
from std_msgs.msg import Bool, Float32MultiArray, Float64
from std_srvs.srv import Trigger

from .fsms import mutate, random_fsm
from .state import State, Zone
from .transitions.wide import is_wide


class Policy(Node):

    def __init__(self) -> None:
        super().__init__("policy")
        param = lambda name, value: self.declare_parameter(name, value).value
        self.max_behaviors = param("max_behaviors", 5)
        self.max_transitions = param("max_transitions", 3)           # per behavior
        self.mutation_rate = param("mutation_rate", 0.2)             # probability of each change (see mutate)
        evaluation_period = param("evaluation_period", 90.0)         # s each FSM runs before being evaluated
        seed = param("seed", -1)                                     # < 0: random
        control_period = param("control_period", 0.1)                # s, a simulation tick (1 / ticks_per_second)
        self.evaluation_steps = max(1, round(evaluation_period / control_period))
        self.threshold = param("obstacle_threshold", 0.1)            # proximity in [0,1]

        self.rng = rng = random.Random(None if seed < 0 else seed)
        self.robot = State(step_counter=0, proximity=[0.0] * 7, ground=[], motors=[0.0, 0.0])
        self.fsm = random_fsm(self.robot, self.max_behaviors, self.max_transitions, rng)
        self.fsm.state.reset()  # the FSM resets only the states it enters
        self.get_logger().info(
            f"random FSM: {len(self.fsm.behaviors)} behaviors, {len(self.fsm.transitions)} transitions"
        )
        self.best, self.best_score = self.fsm, -math.inf  # the first evaluation always sets it
        self.score = self.evaluated = 0.0  # score from the evaluation node: latest, and at the last evaluation

        # Lockstep with ros_thymio: it publishes proximity and ground once per tick, then waits for the command.
        # The policy steps once per pair of readings, so the steps are its clock. Transient local, so that neither
        # side misses the other's last message when it joins late (it would stall the simulation).
        lockstep = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.fresh = set()  # sensors read since the last step
        self.motors_pub = self.create_publisher(Twist, "motors", lockstep)
        self.create_subscription(Float32MultiArray, "proximity", self._on_proximity, lockstep)
        self.create_subscription(Float32MultiArray, "ground", self._on_ground, lockstep)
        self.create_subscription(Bool, "robot_ahead", self._on_robot_ahead, 10)
        self.create_subscription(Float64, "score", self._on_score, 10)
        self.create_subscription(Vector3, "positions/nest", self._on_nest, 10)
        self.register_nest = self.create_client(Trigger, "register/nest")  # ros_odometry

    def _on_proximity(self, msg: Float32MultiArray) -> None:
        self.robot.proximity = list(msg.data)
        self._on_reading("proximity")

    def _on_ground(self, msg: Float32MultiArray) -> None:
        self.robot.ground = list(msg.data)
        self._on_reading("ground")

    def _on_reading(self, sensor: str) -> None:
        self.fresh.add(sensor)
        if len(self.fresh) == 2:
            self.fresh.clear()
            if self.robot.step_counter > 0 and self.robot.step_counter % self.evaluation_steps == 0:
                self._evaluate()
            self._step()

    def _on_robot_ahead(self, msg: Bool) -> None:
        self.robot.robot_ahead = msg.data

    def _on_nest(self, msg: Vector3) -> None:
        self.robot.nest = (msg.x, msg.y)

    def _on_score(self, msg: Float64) -> None:
        self.score = msg.data

    def _step(self) -> None:
        previous = self.fsm.state
        self.fsm.step()
        if is_wide(self.robot.front, self.threshold):  # never push against walls: odometry would count it as motion
            linear, angular = self.robot.direction()
            self.robot.set_velocity(min(0.0, linear), angular)  # TODO move in behaviors
        if self.fsm.state is not previous:
            self._log_switch(previous)
        self.robot.step_counter += 1

        # Keep the nest at the last place the robot visited in it; no need to wait for the response
        if self.robot.zone is Zone.NEST and self.register_nest.service_is_ready():
            self.register_nest.call_async(Trigger.Request())

        linear, angular = self.robot.direction()
        cmd = Twist()
        cmd.linear.x = float(linear)
        cmd.angular.z = float(angular)
        self.motors_pub.publish(cmd)

    def _evaluate(self) -> None:
        """Score the running FSM, keep it if the best so far, then run a mutant of the best."""
        score, self.evaluated = self.score - self.evaluated, self.score
        if score >= self.best_score:
            self.best, self.best_score = self.fsm, score
        self.get_logger().info(f"FSM score {score:.3f} (best {self.best_score:.3f})")
        self.fsm = mutate(self.best, self.robot, self.max_behaviors, self.max_transitions, self.mutation_rate, self.rng)
        self.fsm.state.reset() # the FSM resets only the states it enters
        self.get_logger().info(
            f"mutant FSM: {len(self.fsm.behaviors)} behaviors, {len(self.fsm.transitions)} transitions"
        )

    def _log_switch(self, previous) -> None:
        name = lambda b: f"{type(b).__name__}#{self.fsm.behaviors.index(b)}"
        zone = self.robot.zone
        self.get_logger().debug(
            f"step {self.robot.step_counter}: {name(previous)} -> {name(self.fsm.state)} ({zone and zone.name})"
        )

    def stop(self) -> None:
        self.motors_pub.publish(Twist())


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
