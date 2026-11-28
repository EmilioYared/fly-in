"""Route planning: each drone takes the earliest path still free.

A plan is the position of one drone at the end of every turn, turn 0
first: a zone name, or a connection name for the turn spent flying
toward a restricted zone. Example: ['hub', 'roof1', 'roof1-goal', 'goal'].
"""

import heapq
from collections import Counter
from itertools import count

from errors import RoutingError
from models import Connection, Network, ZoneType, is_in_flight

Plan = list[str]
State = tuple[str, int]
"""A search state: (zone name, turn)."""


class Planner:
    """Prioritized planning with a space-time A* search.

    Drones are planned one after the other. Each one runs an A* search
    over (zone, turn) states, where waiting is a move in time, and avoids
    the zones and connections booked by the drones planned before it.
    Then it books its own path. Every plan is therefore valid.

    Complexity: one search costs about O(Z * T * log(Z * T)) for Z zones
    and T turns, so the whole fleet costs D times that. Distances to the
    end are computed once (Dijkstra) and reused by every search.
    """

    def __init__(self, network: Network) -> None:
        """Prepare the search.

        Args:
            network: The parsed network.

        Raises:
            RoutingError: If the end hub cannot be reached from the start.
        """
        self._network: Network = network
        self._distance: dict[str, int] = self._distances_to_end()
        if network.start not in self._distance:
            raise RoutingError(
                f"no path from '{network.start}' to '{network.end}'")
        self._moves: dict[str, list[tuple[str, Connection, int, int]]] = {
            name: [(zone.name, connection, zone.zone_type.cost,
                    int(zone.zone_type is ZoneType.PRIORITY))
                   for zone, connection in network.neighbors(name)
                   if zone.name in self._distance]
            for name in network.zones}
        self._zone_use: Counter[State] = Counter()
        self._link_use: Counter[State] = Counter()
        self._last_turn: int = 0

    def plan_all(self) -> list[Plan]:
        """Plan every drone, D1 first.

        Returns:
            One plan per drone, in drone order.
        """
        plans: list[Plan] = []
        for _ in range(self._network.nb_drones):
            plan = self._plan_one()
            self._book(plan)
            plans.append(plan)
        return plans

    def _distances_to_end(self) -> dict[str, int]:
        """Minimum turns from each zone to the end, ignoring other drones.

        Dijkstra run backward from the end hub: entering a zone costs 2
        turns if it is restricted, 1 otherwise. Zones that cannot reach
        the end are left out. These distances never overestimate, which
        makes them a valid A* heuristic.
        """
        end = self._network.end
        distance = {end: 0}
        heap = [(0, end)]
        while heap:
            dist, name = heapq.heappop(heap)
            if dist > distance[name]:
                continue
            cost = self._network.zones[name].zone_type.cost
            for zone, _ in self._network.neighbors(name):
                if dist + cost < distance.get(zone.name, dist + cost + 1):
                    distance[zone.name] = dist + cost
                    heapq.heappush(heap, (dist + cost, zone.name))
        return distance

    def _plan_one(self) -> Plan:
        """Find the earliest arrival of the next drone (A*).

        States are ordered by turn + distance left, then by the number of
        priority zones entered (more is better), then by insertion order.
        """
        start, end = self._network.start, self._network.end
        # Waiting at the start until everyone else has finished always
        # works, so no search needs to look further than this.
        horizon = self._last_turn + self._distance[start] + 2
        tie = count()
        first: State = (start, 0)
        heap = [(self._distance[start], 0, next(tie), first)]
        parents: dict[State, State | None] = {first: None}
        done: set[State] = set()
        while heap:
            _, bonus, _, state = heapq.heappop(heap)
            if state in done:
                continue
            done.add(state)
            if state[0] == end:
                return self._rebuild(state, parents)
            if state[1] >= horizon:
                continue
            for nxt, reward in self._next_states(state):
                if nxt not in parents:
                    parents[nxt] = state
                    heapq.heappush(heap, (nxt[1] + self._distance[nxt[0]],
                                          bonus - reward, next(tie), nxt))
        raise RoutingError(f"no free route within {horizon} turns")

    def _next_states(self, state: State) -> list[tuple[State, int]]:
        """States reachable in one action, with their priority reward.

        A drone may wait, or move to a neighbor if the connection has room
        during the move and the zone has room when it arrives. A move to
        a restricted zone takes 2 turns and uses the connection on both.
        """
        zone, turn = state
        result: list[tuple[State, int]] = []
        if self._zone_free(zone, turn + 1):
            result.append(((zone, turn + 1), 0))
        for name, connection, cost, reward in self._moves[zone]:
            arrival = turn + cost
            if not all(self._link_free(connection, t)
                       for t in range(turn + 1, arrival + 1)):
                continue
            if self._zone_free(name, arrival):
                result.append(((name, arrival), reward))
        return result

    def _zone_free(self, zone: str, turn: int) -> bool:
        """Whether one more drone fits in a zone at the end of a turn."""
        return self._zone_use[(zone, turn)] < self._network.capacity(zone)

    def _link_free(self, connection: Connection, turn: int) -> bool:
        """Whether one more drone may use a connection during a turn."""
        used = self._link_use[(connection.name, turn)]
        return used < connection.max_link_capacity

    def _rebuild(self, goal: State, parents: dict[State, State | None]
                 ) -> Plan:
        """Turn the chain of searched states into a plan."""
        chain: list[State] = []
        state: State | None = goal
        while state is not None:
            chain.append(state)
            state = parents[state]
        chain.reverse()
        plan: Plan = [chain[0][0]]
        for (origin, turn), (target, arrival) in zip(chain, chain[1:]):
            if arrival - turn == 2:
                connection = self._network.connection(origin, target)
                if connection is not None:
                    plan.append(connection.name)
            plan.append(target)
        return plan

    def _book(self, plan: Plan) -> None:
        """Reserve the zones and connections a plan uses, turn by turn."""
        for turn in range(1, len(plan)):
            before, after = plan[turn - 1], plan[turn]
            if is_in_flight(after):
                self._link_use[(after, turn)] += 1
                continue
            self._zone_use[(after, turn)] += 1
            if is_in_flight(before):
                self._link_use[(before, turn)] += 1
            elif before != after:
                connection = self._network.connection(before, after)
                if connection is not None:
                    self._link_use[(connection.name, turn)] += 1
        self._last_turn = max(self._last_turn, len(plan) - 1)
