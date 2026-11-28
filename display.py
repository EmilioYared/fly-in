"""Print the simulation, colored when the output is a terminal."""

import os
import sys
from collections import Counter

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

    def show(self, turns: list[Turn]) -> None:
        """Print one line per turn, then a summary.

        Under every turn, how full each hub is goes to standard error,
        like the summary, so standard output keeps the exact format.

        Args:
            turns: The moves of every turn, from the simulation.
        """
        # initially all the drones are at the start
        position = {drone: self._network.start
                    for drone in range(1, self._network.nb_drones + 1)}
        # turns is a list of lists, for each list represent the moves that
        # where done at a certain turn
        for moves in turns:
            # we print the drones and where they are after the turn
            print(" ".join(self._token(drone, where)
                           for drone, where in moves), flush=True)
            # we update the position of the drone
            for drone, where in moves:
                position[drone] = where
            # we print the state of the drones
            print(self._zone_states(position), file=sys.stderr, flush=True)
        # number represents the turn, we track what moves get to the end and
        # save the number
        arrivals = [number for number, moves in enumerate(turns, 1)
                    for _, where in moves if where == self._network.end]
        average = sum(arrivals) / max(len(arrivals), 1)
        # the summary line at the end
        print(f"# {len(turns)} turns, {self._network.nb_drones} drones, "
              f"{average:.1f} turns per drone on average", file=sys.stderr)

    def _zone_states(self, position: dict[int, str]) -> str:
        """Return how full each hub is, for example '   junction 2/2'.

        Only hubs holding drones are listed, in map order. The start and
        end hubs have no limit, so they are left out.

        Args:
            position: Where every drone is at the end of the turn.
        """
        hubs = (self._network.start, self._network.end)
        used = Counter(where for where in position.values()
                       if where not in hubs and not is_in_flight(where))
        states = [f"{name} {used[name]}/{zone.max_drones}"
                  for name, zone in self._network.zones.items()
                  if used[name]]
        text = "   " + ("  ".join(states) or "(hubs empty)")
        return f"{DIM}{text}{RESET}" if self.color else text

    def _token(self, drone: int, where: str) -> str:
        """Return 'D<id>-<position>', colored if enabled."""
        # in case color boolean is false, we print it without color
        if not self.color:
            return f"D{drone}-{where}"
        # we recycle the drone colors among the list of colors we alrleady have
        drone_color = DRONE_COLORS[drone % len(DRONE_COLORS)]
        # 38 means we set the foreground text, and 5 means we use the 256
        # terminal color palette
        # m marks the end of the format and \033 marks the beginning
        # this only gives us the donr
        label = f"{BOLD}\033[38;5;{drone_color}mD{drone}{RESET}"
        # if it was in flight we print the label
        # and DIM where and then Reset again
        if is_in_flight(where):
            return f"{label}-{DIM}{where}{RESET}"
        # we get the code for the zone color
        code = COLORS.get((self._network.zones[where].color or "").lower())
        # if we dont get one no need to add its color
        if code is None:
            return f"{label}-{where}"
        # if we do we print it with its coloring
        return f"{label}-\033[38;5;{code}m{where}{RESET}"
