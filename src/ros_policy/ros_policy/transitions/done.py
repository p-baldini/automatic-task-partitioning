from .transition import Transition


class Done(Transition):
    """Active when the behavior it leaves (its origin) has finished."""

    def is_active(self) -> bool:
        return self.origin is not None and self.origin.done
