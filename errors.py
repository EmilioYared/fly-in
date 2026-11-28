"""Errors reported to the user (printed as 'Error: ...', exit code 1)."""


class FlyInError(Exception):
    """Base class of every error raised on purpose by Fly-in."""


class MapError(FlyInError):
    """The map file cannot be read or is invalid.

    Attributes:
        reason: What is wrong.
        line: 1-based line number, or None when the whole map is concerned.
    """

    def __init__(self, reason: str, line: int | None = None) -> None:
        """Build the message 'line <n>: <reason>' (or 'map: <reason>').

        Args:
            reason: What is wrong.
            line: 1-based line number, or None.
        """
        self.reason: str = reason
        self.line: int | None = line
        where = "map" if line is None else f"line {line}"
        super().__init__(f"{where}: {reason}")


class RoutingError(FlyInError):
    """No route can bring the drones from the start to the end."""


class SimulationError(FlyInError):
    """A plan breaks a movement or capacity rule during the simulation."""

    def __init__(self, turn: int, reason: str) -> None:
        """Build the message 'turn <n>: <reason>'.

        Args:
            turn: Turn at which the rule is broken.
            reason: Which rule is broken.
        """
        super().__init__(f"turn {turn}: {reason}")
