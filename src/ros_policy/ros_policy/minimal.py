"""A minimal foraging FSM, made only of what evolution can build (see fsms.py): the pool's behaviors and conditions, with
the pool's parameters (conditions at most conjunctions of two), within the default limits (5 behaviors, at most 3
transitions out of each). It shows that the search space holds a solution.

    descend, climb --prey ahead, not in the nest--> transport
    descend --nest reached--> climb --in the source--> descend
    descend, climb --wall--> bypass
    transport --done--> bypass (the deposit, or not a prey, the prey lost, the nest still unknown)
    bypass --a while, in the nest--> climb
    bypass --a while--> descend

Descending the gradient is the default: on the uniform source it goes straight, and once on the gradient it leads to
the nest, where the robot learns where the nest is (odometry). From the nest, and after a deposit, the robot climbs back
to the source. So the robots patrol between source and nest, picking up the preys they meet, and know where the nest is
whenever they push one. Bypassing (back off, turn sideways, arc) gets the robot off walls and away from the prey it just
left, without pushing it: climbing straight on from a deposit would push the prey across the nest and out of it.
"""
import math

from .behaviors import Behavior, Bypass, Thigmotaxis, Transport
from .fsm import FSM
from .fsms import PERIOD, THRESHOLD, steps
from .state import State, Zone
from .transitions import Done, Ground, Prey, Timed, Transition, Wall


def minimal_fsm(robot: State) -> FSM:
    """The FSM described in the module docstring; descend is the initial state."""
    # Exactly as the pool builds them (fsms._behavior, fsms._transition)
    descend = Thigmotaxis(robot, steps(1.5), climb=False)
    climb = Thigmotaxis(robot, steps(1.5), climb=True)
    transport = Transport(robot, lambda: robot.nest_location)
    bypass = Bypass(robot, PERIOD, math.radians(75.0), 0.08)
    transitions = []

    def add(origin: Behavior, transition: Transition, target: Behavior) -> None:
        transition.origin, transition.target = origin, target
        transitions.append(transition)

    pickup = lambda: Prey(robot, THRESHOLD) & ~Ground(robot, Zone.NEST.value)
    add(descend, pickup(), transport)
    add(descend, Ground(robot, Zone.NEST.value), climb)
    add(descend, Wall(robot, THRESHOLD, 3), bypass)
    add(climb, pickup(), transport)
    add(climb, Ground(robot, Zone.SOURCE.value), descend)
    add(climb, Wall(robot, THRESHOLD, 3), bypass)
    add(transport, Done(), bypass)
    add(bypass, Timed(robot, steps(3.0)) & Ground(robot, Zone.NEST.value), climb)
    add(bypass, Timed(robot, steps(3.0)), descend)
    return FSM([descend, climb, transport, bypass], transitions)
