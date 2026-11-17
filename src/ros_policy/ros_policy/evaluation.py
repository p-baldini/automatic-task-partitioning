"""Online, robot-local evaluation of the running FSM, accumulated step by step."""
from .state import State, Zone
from .transitions.wide import is_wide


class Evaluation:
    """
    Score of the robot behavior since the last reset; higher is better. Each step:
    - moving forward against a wall (something wider than a prey ahead) costs `wall_penalty`;
    - moving forward with a prey ahead (transporting it) earns `transport_reward`;
    - entering the nest with a prey ahead (the prey moved into the nest) earns `deposit_reward`;
    - leaving the nest with a prey ahead (the prey moved out of the nest) costs `removal_factor * deposit_reward`;
    - turning costs up to `turn_penalty`, proportionally to the turn rate (full at a spin in place at full speed);
    - moving backward costs up to `backward_penalty`, proportionally to the speed (full at full speed).
    """

    def __init__(self, robot: State, threshold: float = 0.1, wall_penalty: float = 1.0,
                 transport_reward: float = 1.0, deposit_reward: float = 10000.0, removal_factor: float = 1.0,
                 turn_penalty: float = 0.1, backward_penalty: float = 0.1) -> None:
        self.robot, self.threshold = robot, threshold
        self.wall_penalty, self.transport_reward = wall_penalty, transport_reward
        self.deposit_reward, self.removal_factor = deposit_reward, removal_factor
        self.turn_penalty, self.backward_penalty = turn_penalty, backward_penalty
        self.score, self.in_nest = 0.0, None  # in_nest: None until the first ground reading

    def reset(self) -> None:
        self.score = 0.0

    def step(self) -> None:
        """Update the score with the current robot state (call once per step, after the FSM set the motors)."""
        front = self.robot.front
        seen = max(front) > self.threshold
        wide = is_wide(front, self.threshold)
        carrying = seen and not wide
        forward = self.robot.direction()[0] > 0

        if forward and wide:
            self.score -= self.wall_penalty
        if forward and carrying:
            self.score += self.transport_reward

        left, right = self.robot.motors  # in [-1,1]
        self.score -= self.turn_penalty * abs(right - left) / 2
        self.score -= self.backward_penalty * max(0.0, -(left + right) / 2)

        zone = self.robot.zone
        if zone is None:
            return
        in_nest = zone is Zone.NEST
        if carrying and self.in_nest is not None and in_nest != self.in_nest:
            self.score += self.deposit_reward if in_nest else -self.removal_factor * self.deposit_reward
        self.in_nest = in_nest
