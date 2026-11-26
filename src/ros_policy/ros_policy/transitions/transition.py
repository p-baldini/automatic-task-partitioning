from __future__ import annotations

from ..behaviors.behavior import Behavior


class Transition:
    """A condition to enable the passage from one behavior to another."""
    origin: Behavior = None
    target: Behavior = None

    def reset(self) -> None:
        """Called whenever a behavioral transition (switch) occurs."""
        ...

    def is_active(self) -> bool:
        """Checks if the condition of the transition is true."""
        return False

    def __and__(self, other: Transition) -> Transition:
        """True when both are; `other` is checked only if `self` is true."""
        return And(self, other)

    def __invert__(self) -> Transition:
        """True when `self` is false."""
        return Not(self)


class Composite(Transition):
    """
    A transition made of others. They are kept as attributes (so that a deep copy copies them too) and share its origin
    (so that the ones reading it, e.g. Done, work inside a composite too).
    """
    _origin: Behavior = None

    def __init__(self, *parts: Transition) -> None:
        self.parts = parts

    @property
    def origin(self) -> Behavior:
        return self._origin

    @origin.setter
    def origin(self, behavior: Behavior) -> None:
        self._origin = behavior
        for part in self.parts:
            part.origin = behavior

    def reset(self) -> None:
        for part in self.parts:
            part.reset()


class And(Composite):
    def is_active(self) -> bool:
        return all(part.is_active() for part in self.parts)


class Not(Composite):
    def is_active(self) -> bool:
        return not self.parts[0].is_active()


__all__ = ["And", "Not", "Transition"]
