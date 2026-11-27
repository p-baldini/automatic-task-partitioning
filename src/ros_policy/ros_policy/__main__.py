"""A random behavioral policy based on FSMs."""
import math
import random
import rclpy

from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import Twist, Vector3
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Bool, Float32MultiArray, Float64
from std_srvs.srv import Trigger

from .fsm import FSM
from .fsms import mutate, random_fsm
from .state import State, Zone
from .transitions.wide import is_wide


class Policy(Node):

    def __init__(self) -> None:
        super().__init__("policy")
        param = lambda name, value: self.declare_parameter(name, value).value
        self.max_behaviors = param("max_behaviors", 5)
        self.max_transitions = param("max_transitions", 3)           # per behavior
        self.mutation_rate = param("mutation_rate", 0.05)            # probability of each change (see mutate)
        evaluation_period = param("evaluation_period", 300.0)        # s each FSM runs before being evaluated
        grace_period = param("grace_period", 10.0)                   # s at the start of a trial that are not scored
        self.reevaluation = param("reevaluation_probability", 0.1)   # chance to run the best again, not a mutant
        self.discount = param("discount", 0.95)                      # the best score shrinks by this at each evaluation
        self.bootstrap_score = param("bootstrap_score", 0.0)         # random FSMs are run until one scores this much
        seed = param("seed", -1)                                     # < 0: random
        control_period = param("control_period", 0.1)                # s, the ARGoS tick (1 / ticks_per_second)
        self.threshold = param("obstacle_threshold", 0.1)            # proximity in [0,1]

        self.rng = rng = random.Random(None if seed < 0 else seed)
        self.robot = State(step_counter=0, proximity=[0.0] * 7, ground=[], motors=[0.0, 0.0])
        self.fsm = random_fsm(self.robot, self.max_behaviors, self.max_transitions, rng)
        self.fsm.state.reset()  # the FSM resets only the states it enters
        self.get_logger().info(
            f"random FSM: {len(self.fsm.behaviors)} behaviors, {len(self.fsm.transitions)} transitions"
        )
        self.best, self.best_score = self.fsm, -math.inf  # the first evaluation always sets it
        self.best_evaluations = 0  # evaluations averaged in best_score
        self.reevaluating = False  # whether the running FSM is the best one, run again
        self.bootstrapping = True  # whether no FSM scored bootstrap_score yet (see _evaluate)
        self.score = self.evaluated = 0.0  # score from the evaluation node: latest, and at the start of the trial
        evaluation_steps = max(1, round(evaluation_period / control_period))
        self.grace_steps = min(evaluation_steps - 1, max(0, round(grace_period / control_period)))
        self.trial_start = 0  # step at which the running FSM started

        # Lockstep with ros_thymio: each tick, it waits for the command answering its last readings. The policy steps
        # once per tick of the ARGoS clock (/clock, published after each tick): as soon as a new time arrives, rather
        # than on a timer, since a sim-time timer wakes only at the next /clock message (the loop functions republish
        # it every 100 ms of wall time), which would hold the simulation at about real time. Transient local, so that
        # neither side misses the other's last message when it joins late (it would stall the simulation).
        lockstep = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.tick = None  # time [ns] of the last tick stepped, to skip the republished ones
        self.motors_pub = self.create_publisher(Twist, "motors", lockstep)
        self.create_subscription(Float32MultiArray, "proximity", self._on_proximity, lockstep)
        self.create_subscription(Float32MultiArray, "ground", self._on_ground, lockstep)
        self.create_subscription(Bool, "robot_ahead", self._on_robot_ahead, 10)
        self.create_subscription(Float64, "score", self._on_score, 10)
        self.create_subscription(Vector3, "positions/nest", self._on_nest, 10)
        self.register_nest = self.create_client(Trigger, "register/nest")  # ros_odometry
        self.create_subscription(Clock, "/clock", self._on_clock, QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_timer(evaluation_period, self._evaluate)

    def _on_clock(self, msg: Clock) -> None:
        tick = msg.clock.sec * 1_000_000_000 + msg.clock.nanosec
        if self.tick is None or tick > self.tick:
            self.tick = tick
            self._step()

    def _on_proximity(self, msg: Float32MultiArray) -> None:
        self.robot.proximity = list(msg.data)

    def _on_ground(self, msg: Float32MultiArray) -> None:
        self.robot.ground = list(msg.data)

    def _on_robot_ahead(self, msg: Bool) -> None:
        self.robot.robot_ahead = msg.data

    def _on_nest(self, msg: Vector3) -> None:
        self.robot.nest = (msg.x, msg.y)

    def _on_score(self, msg: Float64) -> None:
        self.score = msg.data

    def _step(self) -> None:
        if self.robot.step_counter - self.trial_start == self.grace_steps:
            self.evaluated = self.score  # the score counts from here: the start is still the previous FSM's doing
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
        """
        Score the running FSM and keep it if the best so far, then run a mutant of the best (or, rarely, the best
        again); until an FSM scores `bootstrap_score`, run a new random FSM instead (mutants of FSMs that never
        complete the task hardly ever lead to one that does). The best score is discounted at each evaluation, so that
        an old lucky score does not last forever; a re-evaluation of the best is averaged into its score, so that a
        single unlucky run does not discard it.
        """
        score = self.score - self.evaluated
        self.get_logger().info(f"step {self.robot.step_counter}: FSM score {score:.3f} (best {self.best_score:.3f})")
        if math.isfinite(self.best_score):
            self.best_score -= (1 - self.discount) * abs(self.best_score)  # lower it, whatever its sign
        if self.reevaluating:
            self.best_evaluations += 1
            self.best_score += (score - self.best_score) / self.best_evaluations  # running mean
        elif score >= self.best_score:
            self.best, self.best_score, self.best_evaluations = self.fsm, score, 1
        self.bootstrapping = self.bootstrapping and score < self.bootstrap_score
        self.reevaluating = not self.bootstrapping and self.rng.random() < self.reevaluation
        if self.reevaluating:
            self.fsm = FSM(self.best.behaviors, self.best.transitions)  # the best again, from its initial state
        elif self.bootstrapping:
            self.fsm = random_fsm(self.robot, self.max_behaviors, self.max_transitions, self.rng)
        else:
            self.fsm = mutate(self.best, self.robot, self.max_behaviors, self.max_transitions, self.mutation_rate,
                              self.rng)
        self.fsm.state.reset()  # the FSM resets only the states it enters
        for transition in self.fsm.transitions:
            transition.reset()  # e.g., timers restart with the trial
        self.evaluated = self.score
        self.trial_start = self.robot.step_counter
        kind = "re-evaluating the best" if self.reevaluating else "random" if self.bootstrapping else "mutant"
        self.get_logger().info(
            f"{kind} FSM: {len(self.fsm.behaviors)} behaviors, {len(self.fsm.transitions)} transitions"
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
