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
        # here we get for each drone, its starting location, a mapping
        position = {drone: plan[0] for drone, plan in enumerate(plans, 1)}
        # tracks drones that are in flight
        landing: dict[int, str] = {}
        # Turn is what drones moved during a certain turn
        # a list of turn basically stored for each turn what doesn have moved
        turns: list[Turn] = []
        while position:
            # we always start with the first turn, as the turns list is empty,
            # and we keep on incrementing
            turn = len(turns) + 1
            # we start tracking the drones that moved during that turn
            moves: Turn = []
            # we also track how many drones used each connection during that
            # turn
            links: Counter[str] = Counter()
            # we iterate over every active drone and its last position
            for drone, before in position.items():
                # because we mapped each drone to a plan we can assign the plan
                # to that drone
                plan = plans[drone - 1]
                if turn >= len(plan):
                    raise SimulationError(turn, f"D{drone} never arrives")
                # we get the next move for that drone according to that plan
                after = plan[turn]
                # we locally check if something is wrong
                # if not moves we get an empty string
                # if normal movement we get the connection name
                # if on a connection we get the before which is a connection
                # name
                # if going to a connection we get the after which is also a
                # connection name
                link = self._check_move(turn, drone, before, after, landing)
                # so if we move we should track that the link was used by a
                # drone
                if link:
                    links[link] += 1
                # as well as track what the drone moved to
                if after != before:
                    moves.append((drone, after))
            # we are iterating over the moves of that turn
            for drone, after in moves:
                # we are saving that the drone is going at that position
                position[drone] = after
            # this is a global rule, that we need to check in order to also
            # make sure that everything is working right
            # we check if the drones going to that position exceed the capacity
            # of the zone or connection we are using during
            # that movement
            self._check_capacity(turn, position, links)
            # we remove the drones that got to the end
            position = {drone: where for drone, where in position.items()
                        if where != end}
            # we save the moves that were done for display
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
        # if the drone was going for a restricted hub
        # means that it was currently on the connection
        # tracked by landing
        # then it should land on the thing saved in landing and be equal to
        # after
        if drone in landing:
            if after != landing.pop(drone):
                raise SimulationError(
                    turn, f"{who} must land, it cannot wait on '{before}'")
            return before
        # this means the drone waited, we do not return anything
        # so we return an empty string if the drone did not move
        if after == before:
            return ""
        # if they are inflight afterwards, meaning they are going to a
        # connection
        # then we shall save them in the landing dictionnary
        if is_in_flight(after):
            # we get the connection the drone is going to land at
            connection = self._network.connection_named(after)
            # safety check locally
            if connection is None or before not in (connection.zone_a,
                                                    connection.zone_b):
                raise SimulationError(turn, f"{who} cannot fly on '{after}'")
            # we get the zone that it will land on after the connection as
            # target
            target = connection.other(before)
            # we check whether the raget zone is restricted or not
            if self._network.zones[target].zone_type is not \
                    ZoneType.RESTRICTED:
                raise SimulationError(
                    turn, f"{who}: only restricted zones take 2 turns")
            # we save the information that that drone is in a connection
            landing[drone] = target
            # we return the connection name, meaning the drone moved
            return after
        # if the drone is landing on a normal zone we get the connection itself
        connection = self._network.connection(before, after)
        if connection is None:
            raise SimulationError(turn, f"{who}: no connection "
                                  f"{before}-{after}")
        # we check the zonetype
        zone_type = self._network.zones[after].zone_type
        if zone_type is ZoneType.BLOCKED:
            raise SimulationError(turn, f"{who} enters blocked '{after}'")
        # it cannot be the case because this should be caught by the landing
        if zone_type is ZoneType.RESTRICTED:
            raise SimulationError(turn, f"{who} enters restricted '{after}' "
                                  "in 1 turn instead of 2")
        # we return the connection name
        return connection.name

    def _check_capacity(self, turn: int, position: dict[int, str],
                        links: Counter[str]) -> None:
        """Check zone and connection capacities at the end of a turn."""
        # a dictionnary counting the zones and the amounr od drones in them
        zones = Counter(where for where in position.values()
                        if not is_in_flight(where))
        # for each zone, we check how much was used
        for name, used in zones.items():
            if used > self._network.capacity(name):
                raise SimulationError(
                    turn, f"zone '{name}' holds {used} drones "
                    f"(max_drones={self._network.capacity(name)})")
        # same idea for links
        for name, used in links.items():
            connection = self._network.connection_named(name)
            if connection is not None \
                    and used > connection.max_link_capacity:
                raise SimulationError(
                    turn, f"connection '{name}' is used by {used} drones "
                    f"(max_link_capacity={connection.max_link_capacity})")
