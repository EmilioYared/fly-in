"""Print the simulation, colored when the output is a terminal."""

import os
import sys

from models import Network, is_in_flight
from simulation import Turn

RESET = "\033[0m"
BOLD = "\033[1m"
DIM = "\033[2m"
# 256-color terminal codes for the color names used in the maps.
COLORS: dict[str, int] = {
    "black": 240, "white": 255, "gray": 245, "grey": 245, "red": 196,
    "darkred": 88, "crimson": 161, "maroon": 52, "brown": 130,
    "orange": 208, "gold": 220, "yellow": 226, "lime": 118, "green": 34,
    "cyan": 51, "blue": 33, "purple": 129, "violet": 177, "magenta": 201,
    "pink": 218,
}
DRONE_COLORS = (51, 214, 118, 207, 226, 141)


class TerminalDisplay:
    """Show each turn as one line: 'D1-roof1 D2-corridorA'.

    With colors, every drone id has its own bold color, each zone name
    has the color given in the map, and a connection name (a drone half
    way to a restricted zone) is dimmed. Colors are only escape codes
    around the words, so the text itself never changes. They are turned
    off when the output goes to a file or a pipe, or when NO_COLOR is set.
    """

    def __init__(self, network: Network) -> None:
        """Decide whether to use colors.

        Args:
            network: The parsed network (for the zone colors).
        """
        self._network: Network = network
        self.color: bool = (sys.stdout.isatty()
                            and not os.environ.get("NO_COLOR"))
        if self.color and sys.platform == "win32":
            os.system("")  # turns on escape codes in the Windows console

    def show(self, turns: list[Turn]) -> None:
        """Print one line per turn, then a summary on standard error.

        Args:
            turns: The moves of every turn, from the simulation.
        """
        for moves in turns:
            print(" ".join(self._token(drone, where)
                           for drone, where in moves))
        arrivals = [number for number, moves in enumerate(turns, 1)
                    for _, where in moves if where == self._network.end]
        average = sum(arrivals) / max(len(arrivals), 1)
        print(f"# {len(turns)} turns, {self._network.nb_drones} drones, "
              f"{average:.1f} turns per drone on average", file=sys.stderr)

    def _token(self, drone: int, where: str) -> str:
        """Return 'D<id>-<position>', colored if enabled."""
        if not self.color:
            return f"D{drone}-{where}"
        drone_color = DRONE_COLORS[drone % len(DRONE_COLORS)]
        label = f"{BOLD}\033[38;5;{drone_color}mD{drone}{RESET}"
        if is_in_flight(where):
            return f"{label}-{DIM}{where}{RESET}"
        code = COLORS.get((self._network.zones[where].color or "").lower())
        if code is None:
            return f"{label}-{where}"
        return f"{label}-\033[38;5;{code}m{where}{RESET}"
