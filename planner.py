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
        # We start by computing the distance according to cost from end
        # til every other zone that is connected to it and we save the
        # information inside
        # a dictionnary that hold the name of zone as key and how far it is
        # from end as value
        self._distance: dict[str, int] = self._distances_to_end()
        # if we dont find a path between the end and the start
        # then we raise the routing error, because this means the start and the
        # end are not connected
        if network.start not in self._distance:
            raise RoutingError(
                f"no path from '{network.start}' to '{network.end}'")
        # we save a dictionnary of all possible moves information from a
        # certain zone
        # we only care about zones that are connected to the end
        # so the key is the zone and the value is the zone we are going after,
        # the connection that leads us to the zone
        # the destination zone type cost (whether it is restricted or not) and
        # finally the priority which we will use to
        # handle tie breakers between two plans
        self._moves: dict[str, list[tuple[str, Connection, int, int]]] = {
            name: [(zone.name, connection, zone.zone_type.cost,
                    int(zone.zone_type is ZoneType.PRIORITY))
                   for zone, connection in network.neighbors(name)
                   if zone.name in self._distance]
            for name in network.zones}
        # zone use and link use, will be the main way drones are able to know
        # whether something is already reserved or not
        self._zone_use: Counter[State] = Counter()
        self._link_use: Counter[State] = Counter()
        # last_turn will be used in the horizon
        # the first drone would never wait for others, so it is set at first to
        # 0
        self._last_turn: int = 0

    def plan_all(self) -> list[Plan]:
        """Plan every drone, D1 first.

        Returns:
            One plan per drone, in drone order.
        """
        plans: list[Plan] = []
        # for each drone we give it a plan
        for _ in range(self._network.nb_drones):
            # we save the plan
            plan = self._plan_one()
            # we book the plan so that drones afterwards do not surpass
            # capacity
            self._book(plan)
            # finally we save it in a list to get the schedule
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
        # the distance from end to end is 0
        distance = {end: 0}
        # we start with the end as the first element of the heap
        heap = [(0, end)]
        while heap:
            # we pop the first element
            dist, name = heapq.heappop(heap)
            # if we find an entry already in the distance where its own
            # distance is superior we let it go
            # we already are standing the zone so it will always be in the
            # dictionnary
            if dist > distance[name]:
                continue
            # we look at the cost of the zone we are currently standing at
            cost = self._network.zones[name].zone_type.cost
            # we want to add the cost to whichever neighbours that zone
            for zone, _ in self._network.neighbors(name):
                # again we check if the distance and cost are better and worth
                # keeping
                if dist + cost < distance.get(zone.name, dist + cost + 1):
                    # if they are we save and we push to the heapq
                    distance[zone.name] = dist + cost
                    heapq.heappush(heap, (dist + cost, zone.name))
        # we return the dictionnary of zones and distance from end to each
        # connected zone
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
        # a tie counter is also used for tie breakers
        tie = count()
        first: State = (start, 0)
        # of course we start at the start with turn 0
        # and we put it in the heap
        # the heap stores the score as a first element
        # which consists of the turn + distance, for the 0th turn it will be
        # just the distance
        # for the second element it is checking whether it is a priority -1 if
        # it is 0 if it is not
        # the third is the tie counter
        # and the fourth is the state
        # implicitly the first element in the heap is the start with turn 0
        heap = [(self._distance[start], 0, next(tie), first)]
        # parents are saved so that we are able to rebuild the path
        parents: dict[State, State | None] = {first: None}
        # done are the state we already went through, it starts with empty
        done: set[State] = set()
        while heap:
            # we pop the zone we are currently in
            _, bonus, _, state = heapq.heappop(heap)
            # safety net if we already visited
            if state in done:
                continue
            # we add that zone to to the done list
            done.add(state)
            # if we are currently at the end zone then we are done
            # and taking into consideration the heapq
            # we get the minimum route to the end
            if state[0] == end:
                # the goal is sent as the end state, along with the dict of
                # parents
                return self._rebuild(state, parents)
            # another safety net and this is according to the horizon
            if state[1] >= horizon:
                continue
            # we check the next moves that we could do from that zone
            for nxt, reward in self._next_states(state):
                # another safety net
                if nxt not in parents:
                    parents[nxt] = state
                    # again we save the score which is the turn + the distance
                    # the reward says whether or not something is a priority
                    # we increment the tie counter
                    # and we save the state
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
        # we save the state we can get to, along with whether that state is a
        # priority
        result: list[tuple[State, int]] = []
        # we check if waiting is a valid next state
        if self._zone_free(zone, turn + 1):
            result.append(((zone, turn + 1), 0))
        # we check for all possible moves
        for name, connection, cost, reward in self._moves[zone]:
            arrival = turn + cost
            # Here we are checking if we are able to pass the connection and
            # taking into consideration the restricted case
            # Where we have to stay two turns in the same connection to pass to
            # the next zone
            # So if during that one turn or two turns we are able to get to the
            # next state it is valide, else it is not and we go
            # To the next set move
            if not all(self._link_free(connection, t)
                       for t in range(turn + 1, arrival + 1)):
                continue
            # we check if the zone is able to hold the drone at arrival
            if self._zone_free(name, arrival):
                result.append(((name, arrival), reward))
            # we return all valid moves a drone can make at a certain state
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
        # we start with the empty list
        chain: list[State] = []
        # the goal is the end state
        state: State | None = goal
        # once we get to the end we are left with a dict of states
        # where key is the state and value is the parent
        # we want to transform it to a list convention
        while state is not None:
            # we append the goal at first
            chain.append(state)
            # we get the parent
            state = parents[state]
            # state becomes none whenever we ask who is the parent of the state
            # which we saved before to be None
        # we reverse the chain remember we appended first the end
        chain.reverse()
        # this starts the plan with start zone
        plan: Plan = [chain[0][0]]
        # the for loop connects each zone with the next zone
        for (origin, turn), (target, arrival) in zip(chain, chain[1:]):
            # this is in case we have a restricted zone then we have to append
            # the connection
            # because this means that for a turn the zone would be in the
            # connection itself
            if arrival - turn == 2:
                connection = self._network.connection(origin, target)
                if connection is not None:
                    plan.append(connection.name)
            # regardless if it is restircted or not, we always end up at the
            # target
            # so it is always appended
            plan.append(target)
        # the plan returned from here, also has connection along with zones
        return plan

    def _book(self, plan: Plan) -> None:
        """Reserve the zones and connections a plan uses, turn by turn."""
        # after saving a valid plan for a dron and converting it to a list of
        # zones / connections
        # we need to book these across space and time so that sucessive drones
        # take into consideration the plan
        # of the previous one, here we will need to use _link_use, and zone_use
        for turn in range(1, len(plan)):
            before, after = plan[turn - 1], plan[turn]
            # we check if there is a dash in the after, this means that we have
            # and we go to the next turn
            if is_in_flight(after):
                self._link_use[(after, turn)] += 1
                continue
            # if it is not a connection then it is a zone
            self._zone_use[(after, turn)] += 1
            # we should also book if we were before in the restricted
            # connection
            if is_in_flight(before):
                self._link_use[(before, turn)] += 1
            elif before != after:
                # if it is a nomal non restricted zone, then we also book the
                # connection at that turn
                # this of course implies that before was a zone, and after is a
                # zone as well
                connection = self._network.connection(before, after)
                # safety net
                if connection is not None:
                    # so again this is the normal case, so we save the
                    # connection as well as the zone
                    self._link_use[(connection.name, turn)] += 1
        # we return the how much turns it took for that drone to reach the end
        # so that we can better estimate
        # the time horizon of the next drone
        self._last_turn = max(self._last_turn, len(plan) - 1)
