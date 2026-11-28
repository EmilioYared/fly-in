"""Turn by turn simulation that checks every rule of the subject."""

from collections import Counter

from errors import SimulationError
from models import Network, ZoneType, is_in_flight
from planner import Plan

Turn = list[tuple[int, str]]
"""The drones that moved during one turn: (drone id, new position)."""


class Simulation:
    """Replay the plans and refuse any move that breaks a rule.

    The planner already avoids conflicts; this second, independent check
    makes sure an invalid simulation is never printed.

    Rules checked every turn:
        - a move follows a connection and never enters a blocked zone;
        - entering a restricted zone takes 2 turns, the drone lands on
          the second one and never waits on the connection;
        - zones hold at most max_drones drones at the end of the turn
          (drones leaving free their place in the same turn), except the
          start and end hubs;
        - connections carry at most max_link_capacity drones per turn.
    """

    def __init__(self, network: Network) -> None:
        """Create a simulation of a network.

        Args:
            network: The parsed network.
        """
        self._network: Network = network

    def run(self, plans: list[Plan]) -> list[Turn]:
        """Simulate until every drone is delivered.

        Args:
            plans: One plan per drone, D1 first.

        Returns:
            The moves of every turn, in order.

        Raises:
            SimulationError: As soon as a rule is broken.
        """
        end = self._network.end
        position = {drone: plan[0] for drone, plan in enumerate(plans, 1)}
        landing: dict[int, str] = {}
        turns: list[Turn] = []
        while position:
            turn = len(turns) + 1
            moves: Turn = []
            links: Counter[str] = Counter()
            for drone, before in position.items():
                plan = plans[drone - 1]
                if turn >= len(plan):
                    raise SimulationError(turn, f"D{drone} never arrives")
                after = plan[turn]
                link = self._check_move(turn, drone, before, after, landing)
                if link:
                    links[link] += 1
                if after != before:
                    moves.append((drone, after))
            for drone, after in moves:
                position[drone] = after
            self._check_capacity(turn, position, links)
            position = {drone: where for drone, where in position.items()
                        if where != end}
            turns.append(moves)
        return turns

    def _check_move(self, turn: int, drone: int, before: str, after: str,
                    landing: dict[int, str]) -> str:
        """Check one move and return the connection it uses ('' if none).

        Args:
            turn: Current turn.
            drone: Id of the drone.
            before: Position at the end of the previous turn.
            after: Position at the end of this turn.
            landing: Destination of each drone flying on a connection.
        """
        who = f"D{drone}"
        if drone in landing:
            if after != landing.pop(drone):
                raise SimulationError(
                    turn, f"{who} must land, it cannot wait on '{before}'")
            return before
        if after == before:
            return ""
        if is_in_flight(after):
            connection = self._network.connection_named(after)
            if connection is None or before not in (connection.zone_a,
                                                    connection.zone_b):
                raise SimulationError(turn, f"{who} cannot fly on '{after}'")
            target = connection.other(before)
            if self._network.zones[target].zone_type is not \
                    ZoneType.RESTRICTED:
                raise SimulationError(
                    turn, f"{who}: only restricted zones take 2 turns")
            landing[drone] = target
            return after
        connection = self._network.connection(before, after)
        if connection is None:
            raise SimulationError(turn, f"{who}: no connection "
                                  f"{before}-{after}")
        zone_type = self._network.zones[after].zone_type
        if zone_type is ZoneType.BLOCKED:
            raise SimulationError(turn, f"{who} enters blocked '{after}'")
        if zone_type is ZoneType.RESTRICTED:
            raise SimulationError(turn, f"{who} enters restricted '{after}' "
                                  "in 1 turn instead of 2")
        return connection.name

    def _check_capacity(self, turn: int, position: dict[int, str],
                        links: Counter[str]) -> None:
        """Check zone and connection capacities at the end of a turn."""
        zones = Counter(where for where in position.values()
                        if not is_in_flight(where))
        for name, used in zones.items():
            if used > self._network.capacity(name):
                raise SimulationError(
                    turn, f"zone '{name}' holds {used} drones "
                    f"(max_drones={self._network.capacity(name)})")
        for name, used in links.items():
            connection = self._network.connection_named(name)
            if connection is not None \
                    and used > connection.max_link_capacity:
                raise SimulationError(
                    turn, f"connection '{name}' is used by {used} drones "
                    f"(max_link_capacity={connection.max_link_capacity})")
