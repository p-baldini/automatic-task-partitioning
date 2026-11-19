class Behavior:
    """Represents a behavioral policy usable by the robot."""

    @property
    def done(self) -> bool:
        """Whether the behavior has finished (see the Done transition); never, for the open-ended ones."""
        return False

    def reset(self) -> None:
        """Called when the behavior becomes active."""
        ...

    def step(self) -> None:
        """Execute the behavioral policy."""
        ...
