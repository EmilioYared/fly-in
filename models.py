"""The map as objects: zones, connections and the network linking them."""

from collections.abc import Iterator
from dataclasses import dataclass
from enum import Enum

from errors import MapError


class ZoneType(Enum):
    """Kind of zone. It decides how many turns it takes to enter it."""

    NORMAL = "normal"
    BLOCKED = "blocked"
    RESTRICTED = "restricted"
    PRIORITY = "priority"

    @property
    def cost(self) -> int:
        """Number of turns needed to enter a zone of this type."""
        return 2 if self is ZoneType.RESTRICTED else 1


@dataclass(frozen=True)
class Zone:
    """A zone (node) of the network.

    Attributes:
        name: Unique name, without dashes or spaces.
        x: Integer x coordinate.
        y: Integer y coordinate.
        zone_type: normal, blocked, restricted or priority.
        max_drones: How many drones the zone may hold at the same time.
        color: Optional color name, used by the terminal display.
    """

    name: str
    x: int
    y: int
    zone_type: ZoneType = ZoneType.NORMAL
    max_drones: int = 1
    color: str | None = None


@dataclass(frozen=True)
class Connection:
    """A bidirectional connection (edge) between two zones.

    Attributes:
        zone_a: First zone, as written in the map.
        zone_b: Second zone, as written in the map.
        max_link_capacity: How many drones may use it during one turn,
            both directions together.
    """

    zone_a: str
    zone_b: str
    max_link_capacity: int = 1

    @property
    def name(self) -> str:
        """Name printed for a drone flying on it, for example 'a-b'."""
        return f"{self.zone_a}-{self.zone_b}"

    def other(self, zone_name: str) -> str:
        """Return the zone at the other end of the connection.

        Args:
            zone_name: One end of the connection.
        """
        return self.zone_b if zone_name == self.zone_a else self.zone_a


def is_in_flight(position: str) -> bool:
    """Whether a position is a connection rather than a zone.

    A drone flying toward a restricted zone spends one turn on the
    connection. Zone names never contain a dash and connection names
    always do, so a plain string is enough to store any position.

    Args:
        position: A zone name or a connection name.
    """
    return "-" in position


class Network:
    """The graph of zones, with an adjacency list built by hand.

    Attributes:
        nb_drones: Number of drones to bring from start to end.
        zones: Every zone, by name, in the order of the map file.
        start: Name of the start hub ('' until it is defined).
        end: Name of the end hub ('' until it is defined).
    """

    def __init__(self, nb_drones: int) -> None:
        """Create an empty network.

        Args:
            nb_drones: Number of drones to route.
        """
        self.nb_drones: int = nb_drones
        self.zones: dict[str, Zone] = {}
        self.start: str = ""
        self.end: str = ""
        self._connections: dict[frozenset[str], Connection] = {}
        self._by_name: dict[str, Connection] = {}
        self._adjacency: dict[str, list[Connection]] = {}

    def add_zone(self, zone: Zone, kind: str) -> None:
        """Register a zone.

        Args:
            zone: The zone to add.
            kind: 'start_hub', 'end_hub' or 'hub'.

        Raises:
            MapError: On a duplicate name or a second start or end hub.
        """
        if zone.name in self.zones:
            raise MapError(f"zone '{zone.name}' is already defined")
        if kind == "start_hub":
            if self.start:
                raise MapError("start_hub is defined more than once")
            self.start = zone.name
        if kind == "end_hub":
            if self.end:
                raise MapError("end_hub is defined more than once")
            self.end = zone.name
        self.zones[zone.name] = zone
        self._adjacency[zone.name] = []

    def add_connection(self, connection: Connection) -> None:
        """Register a connection between two known zones.

        Args:
            connection: The connection to add.

        Raises:
            MapError: On an unknown zone, a self loop or a duplicate
                (a-b and b-a are the same connection).
        """
        for name in (connection.zone_a, connection.zone_b):
            if name not in self.zones:
                raise MapError(f"unknown zone '{name}' in connection")
        if connection.zone_a == connection.zone_b:
            raise MapError(
                f"connection '{connection.name}' links a zone to itself")
        key = frozenset((connection.zone_a, connection.zone_b))
        if key in self._connections:
            raise MapError(
                f"connection '{connection.name}' is defined more than once")
        self._connections[key] = connection
        self._by_name[connection.name] = connection
        self._adjacency[connection.zone_a].append(connection)
        self._adjacency[connection.zone_b].append(connection)

    def check(self) -> None:
        """Check the map once every line is read.

        Raises:
            MapError: If the start or end hub is missing or blocked.
        """
        for kind, name in (("start_hub", self.start), ("end_hub", self.end)):
            if not name:
                raise MapError(f"missing {kind}")
            if self.zones[name].zone_type is ZoneType.BLOCKED:
                raise MapError(f"'{name}' cannot be a blocked zone")

    def connection(self, zone_a: str, zone_b: str) -> Connection | None:
        """Return the connection between two zones, if there is one."""
        return self._connections.get(frozenset((zone_a, zone_b)))

    def connection_named(self, name: str) -> Connection | None:
        """Return a connection from its printed name 'a-b', if any."""
        return self._by_name.get(name)

    def neighbors(self, name: str) -> Iterator[tuple[Zone, Connection]]:
        """Yield the zones a drone can enter from a zone in one move.

        Blocked zones are skipped: drones may never enter them.

        Args:
            name: The zone the drone leaves.

        Yields:
            (neighbor zone, connection used) pairs.
        """
        for connection in self._adjacency[name]:
            neighbor = self.zones[connection.other(name)]
            if neighbor.zone_type is not ZoneType.BLOCKED:
                yield neighbor, connection

    def capacity(self, name: str) -> int:
        """How many drones a zone may hold at the end of a turn.

        The start and end hubs are exempt from occupancy rules, so they
        can hold the whole fleet.

        Args:
            name: Name of the zone.
        """
        if name in (self.start, self.end):
            return self.nb_drones
        return self.zones[name].max_drones
