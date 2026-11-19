"""The hand-designed foraging FSM (kept as a reference/baseline for the random ones).

Preys lie in the uniform gray source (right side) and must be pushed into the black nest (left side). The robot has no
position nor compass, only the floor to navigate: the source gives no direction, while on the left side the floor gets
darker towards the nest. The white band in the middle separates the two sides.

    explore --on the gradient--> climb --in the source--> explore (climbing goes back to the source)
    explore, climb --prey ahead--> transport --nest reached--> push --a while--> deposit --> wander --a while--> explore
    explore, climb, wander --obstacle--> avoid --clear--> explore
    explore, wander --band reached--> bounce --> explore (explorers stay in the source)
    orbit --prey ahead--> transport
    transport --prey lost--> explore <--prey not found again-- orbit
    transport --wall--> leave --> wander

Wandering for a while before exploring again keeps the robot from picking up the prey it just left.
"""
import math

from .behaviors import Avoidance, Behavior, Bypass, Exploration, Leave, Thigmotaxis, Transport
from .fsm import FSM
from .state import State, Zone
from .transitions import Ground, Obstacle, Prey, Timed, Transition, Wall

WIDE_STEPS = 3        # consecutive steps an object must look wide to be told apart from the pushed prey


def foraging_fsm(robot: State,
                 linear_speed: float = 0.08,        # m/s
                 angular_speed: float = 1.5,        # rad/s
                 threshold: float = 0.1,            # proximity in [0,1]
                 centering_gain: float = 1.0,       # rad/s per unit of left-right proximity
                 orbit_angle: float = 75.0,         # deg off the way to the nest that needs an orbit,
                                                    # and arc driven around the prey by each orbit
                 orbit_time: float = 3.0,           # s before the orbit looks for the prey again
                 deposit_time: float = 2.0,         # s pushing once the nest is reached
                 backoff_time: float = 1.0,         # s backing off when leaving a prey
                 pickup_cooldown: float = 3.0,      # s ignoring preys after leaving one
                 gradient_window: float = 1.5,      # s over which the floor change is measured,
                 gradient_threshold: float = 0.006, # floor change [0,1] that sets the direction
                 max_straight_time: float = 5.0,    # s
                 control_period: float = 0.1,       # s
                 ) -> FSM:
    """The foraging FSM described in the module docstring; explore is the initial state."""
    steps = lambda seconds: max(1, round(seconds / control_period))
    leave_steps = steps(backoff_time + math.pi / angular_speed) + 1  # backoff + the longest turn

    explore = Exploration(robot, steps(max_straight_time))
    wander = Exploration(robot, steps(max_straight_time))
    climb = Thigmotaxis(robot, steps(gradient_window), gradient_threshold)
    avoid = Avoidance(robot)
    transport = Transport(robot, centering_gain)
    orbit = Bypass(robot, control_period, math.radians(orbit_angle), linear_speed)
    push = Transport(robot, centering_gain)  # the prey well inside the nest
    deposit = Leave(robot, control_period, backoff_time, linear_speed, angular_speed, min_angle=math.pi)
    leave = Leave(robot, control_period, backoff_time, linear_speed, angular_speed)
    bounce = Leave(robot, control_period, backoff_time, linear_speed, angular_speed)
    behaviors = [explore, climb, wander, avoid, transport, orbit, push, deposit, leave, bounce]  # first is initial
    transitions = []

    def add(origin: Behavior, transition: Transition, target: Behavior) -> None:
        transition.origin, transition.target = origin, target
        transitions.append(transition)

    pickup = lambda: Prey(robot, threshold) & ~Ground(robot, Zone.NEST.value)  # no pickups in the nest
    add(explore, pickup(), transport)
    add(explore, Obstacle(robot, threshold), avoid)
    add(explore, Ground(robot, Zone.BAND.value), bounce)
    add(explore, Ground(robot, Zone.GRADIENT.value), climb)
    add(climb, pickup(), transport)
    add(climb, Obstacle(robot, threshold), avoid)
    add(climb, Ground(robot, Zone.SOURCE.value), explore)
    add(wander, Obstacle(robot, threshold), avoid)
    add(wander, Ground(robot, Zone.BAND.value), bounce)
    add(wander, Timed(robot, steps(pickup_cooldown)), explore)
    add(avoid, ~Obstacle(robot, threshold), explore)
    add(bounce, Timed(robot, leave_steps), explore)
    add(transport, Ground(robot, Zone.NEST.value), push)
    add(transport, Wall(robot, threshold, WIDE_STEPS), leave)  # not a prey, or something in the way of the prey
    add(transport, ~Obstacle(robot, threshold), explore)  # prey lost
    add(orbit, Timed(robot, steps(orbit_time)) & Prey(robot, threshold), transport)
    add(orbit, Timed(robot, steps(orbit_time + math.pi / (0.5 * angular_speed))), explore)  # half a turn: lost
    add(push, Timed(robot, steps(deposit_time)), deposit)
    add(deposit, Timed(robot, leave_steps), wander)
    add(leave, Timed(robot, leave_steps), wander)
    return FSM(behaviors, transitions)
