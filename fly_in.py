"""Fly-in: route a fleet of drones from start to end in few turns.

Usage: python3 fly_in.py <map_file>
"""

import sys

from display import TerminalDisplay
from errors import FlyInError
from parser import MapParser
from planner import Planner
from simulation import Simulation


class FlyIn:
    """The program: parse the map, plan the drones, simulate, display."""

    def __init__(self, map_path: str) -> None:
        """Remember which map to solve.

        Args:
            map_path: Path of the map file.
        """
        self.map_path: str = map_path

    def run(self) -> int:
        """Run the whole pipeline.

        Returns:
            The exit code: 0 on success, 1 on any error.
        """
        try:
            network = MapParser().parse_file(self.map_path)
            plans = Planner(network).plan_all()
            turns = Simulation(network).run(plans)
            TerminalDisplay(network).show(turns)
        except FlyInError as error:
            print(f"Error: {error}", file=sys.stderr)
            return 1
        except KeyboardInterrupt:
            print("Interrupted", file=sys.stderr)
            return 1
        return 0


def main() -> int:
    """Check the command line and run the program.

    Returns:
        The exit code.
    """
    if len(sys.argv) != 2:
        print("Usage: python3 fly_in.py <map_file>", file=sys.stderr)
        return 1
    return FlyIn(sys.argv[1]).run()


if __name__ == "__main__":
    sys.exit(main())
