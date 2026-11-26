"""A random behavioral policy based on FSMs."""
import math
import random
import rclpy

from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import Twist
from std_msgs.msg import Float32MultiArray

from .evaluation import Evaluation
from .fsm import FSM
from .minimal import minimal_fsm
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
        kind = param("fsm", "evolve")                                # "evolve" | "minimal" (kept as is)
        self.evolve = kind == "evolve"
        evaluation_period = param("evaluation_period", 300.0)        # s each FSM runs before being evaluated
        grace_period = param("grace_period", 10.0)                   # s at the start of a trial that are not scored
        self.reevaluation = param("reevaluation_probability", 0.1)   # chance to run the best again, not a mutant
        self.discount = param("discount", 0.95)                      # the best score shrinks by this at each evaluation
        self.bootstrap_score = param("bootstrap_score", 0.0)      # random FSMs are run until one scores this much
        seed = param("seed", -1)                                     # < 0: random
        control_period = param("control_period", 0.1)                # s, a simulation step (the policy clock)
        self.threshold = param("obstacle_threshold", 0.1)            # proximity in [0,1]

        self.rng = rng = random.Random(None if seed < 0 else seed)
        self.robot = State(step_counter=0, proximity=[0.0] * 7, ground=[], motors=[0.0, 0.0], neighbors=[])
        if self.evolve:
            self.fsm = random_fsm(self.robot, self.max_behaviors, self.max_transitions, rng)
        else:
            self.fsm = minimal_fsm(self.robot)
        self.fsm.state.reset()  # the FSM resets only the states it enters
        self.evaluation = Evaluation(self.robot, self.threshold)
        self.get_logger().info(
            f"{'random' if self.evolve else kind} FSM: {len(self.fsm.behaviors)} behaviors, "
            f"{len(self.fsm.transitions)} transitions"
        )
        self.best, self.best_score = self.fsm, -math.inf  # the first evaluation always sets it
        self.best_evaluations = 0  # evaluations averaged in best_score
        self.reevaluating = False  # whether the running FSM is the best one, run again
        self.bootstrapping = self.evolve  # whether no FSM scored bootstrap_score yet (see _evaluate)
        self.evaluation_steps = max(1, round(evaluation_period / control_period))
        self.grace_steps = min(self.evaluation_steps - 1, max(0, round(grace_period / control_period)))
        self.trial_start = 0  # step at which the running FSM started

        # The simulator publishes one reading per sensor at each step, then waits for the command (lockstep):
        # one step of the policy per set of readings (proximity, ground, neighbors). The topics keep their last message (see ros_thymio).
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.fresh = set()  # sensors read since the last step
        self.cmd_vel_pub = self.create_publisher(Twist, "cmd_vel", qos)
        self.create_subscription(Float32MultiArray, "proximity", self._on_proximity, qos)
        self.create_subscription(Float32MultiArray, "ground", self._on_ground, qos)
        self.create_subscription(Float32MultiArray, "neighbors", self._on_neighbors, qos)

    def _on_proximity(self, msg: Float32MultiArray) -> None:
        self.robot.proximity = list(msg.data)
        self._on_reading("proximity")

    def _on_neighbors(self, msg: Float32MultiArray) -> None:
        self.robot.neighbors = list(zip(msg.data[0::2], msg.data[1::2]))  # (range, bearing) pairs
        self._on_reading("neighbors")

    def _on_ground(self, msg: Float32MultiArray) -> None:
        self.robot.ground = list(msg.data)
        self._on_reading("ground")

    def _on_reading(self, sensor: str) -> None:
        self.fresh.add(sensor)
        if len(self.fresh) == 3:
            self.fresh.clear()
            elapsed = self.robot.step_counter - self.trial_start
            if elapsed >= self.evaluation_steps:
                self._evaluate()
            elif elapsed == self.grace_steps:
                self.evaluation.reset()  # the score counts from here: the start is still the previous FSM's doing
            self._step()

    def _step(self) -> None:
        if self.robot.zone is Zone.NEST:
            self.robot.set_nest()  # odometry tracks the nest from the last point the robot saw it
        previous = self.fsm.state
        self.fsm.step()
        if is_wide(self.robot.front, self.threshold):  # never push against walls: odometry would count it as motion
            linear, angular = self.robot.direction()
            self.robot.set_velocity(min(0.0, linear), angular) # TODO move in behaviors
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
        """
        Score the running FSM and keep it if the best so far, then run a mutant of the best (or, rarely, the best
        again); until an FSM scores `bootstrap_score`, run a new random FSM instead (mutants of FSMs that never
        complete the task hardly ever lead to one that does). The best score is discounted at each evaluation, so that an old lucky score does not last forever;
        a re-evaluation of the best is averaged into its score, so that a single unlucky run does not discard it.
        With the hand-designed FSM, just log the score and keep running it.
        """
        score = self.evaluation.score
        self.get_logger().info(f"step {self.robot.step_counter}: FSM score {score:.3f} (best {self.best_score:.3f})")
        if not self.evolve:
            self.evaluation.reset()
            self.trial_start = self.robot.step_counter - self.grace_steps  # no grace: the FSM goes on
            return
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
        self.fsm.state.reset() # the FSM resets only the states it enters
        for transition in self.fsm.transitions:
            transition.reset()  # e.g., timers restart with the trial
        self.evaluation.reset()
        self.trial_start = self.robot.step_counter
        self.get_logger().info(
            f"{'re-evaluating the best' if self.reevaluating else 'random' if self.bootstrapping else 'mutant'} FSM: {len(self.fsm.behaviors)} behaviors, "
            f"{len(self.fsm.transitions)} transitions"
        )

    def _log_switch(self, previous) -> None:
        name = lambda b: f"{type(b).__name__}#{self.fsm.behaviors.index(b)}"
        zone = self.robot.zone
        self.get_logger().debug(
            f"step {self.robot.step_counter}: {name(previous)} -> {name(self.fsm.state)} ({zone and zone.name})"
        )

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
