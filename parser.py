"""Read a map file and build the Network, with clear error messages."""

import re

from errors import MapError
from models import Connection, Network, Zone, ZoneType

INTEGER = re.compile(r"[+-]?\d+")
ZONE_KEYS = ("zone", "color", "max_drones")
CONNECTION_KEYS = ("max_link_capacity",)


class MapParser:
    """Parse the map format of the subject, line by line.

    Any problem stops the parsing with a MapError giving the line number
    and the cause.
    """

    def parse_file(self, path: str) -> Network:
        """Read and parse a map file.

        Args:
            path: Path of the map file.

        Returns:
            The checked network.

        Raises:
            MapError: If the file cannot be read or is invalid.
        """
        try:
            with open(path, encoding="utf-8") as map_file:
                lines = map_file.read().splitlines()
        except (OSError, UnicodeDecodeError) as error:
            raise MapError(f"cannot read '{path}': {error}") from error
        return self.parse_lines(lines)

    def parse_lines(self, lines: list[str]) -> Network:
        """Parse the lines of a map.

        Args:
            lines: The lines of the map file.

        Returns:
            The checked network.

        Raises:
            MapError: If a line is invalid, with its line number.
        """
        network: Network | None = None
        for number, raw in enumerate(lines, start=1):
            line = raw.split("#", 1)[0].strip()
            if not line:
                continue
            try:
                network = self._parse_line(network, line)
            except MapError as error:
                raise MapError(error.reason, number) from None
        if network is None:
            raise MapError("missing 'nb_drones' definition")
        network.check()
        return network

    def _parse_line(self, network: Network | None, line: str) -> Network:
        """Handle one line without its comment.

        Args:
            network: The network built so far (None before nb_drones).
            line: The line content.

        Returns:
            The network, created by the first line.
        """
        key, colon, value = line.partition(":")
        key, value = key.strip(), value.strip()
        if not colon:
            raise MapError(f"expected '<keyword>: <value>', got '{line}'")
        if network is None:
            if key != "nb_drones":
                raise MapError(
                    "the first line must be 'nb_drones: <positive_integer>'")
            return Network(self._positive(value, "nb_drones"))
        if key in ("start_hub", "end_hub", "hub"):
            network.add_zone(self._zone(value), key)
        elif key == "connection":
            network.add_connection(self._connection(value))
        elif key == "nb_drones":
            raise MapError("'nb_drones' is defined more than once")
        else:
            raise MapError(f"unknown keyword '{key}'")
        return network

    def _zone(self, value: str) -> Zone:
        """Parse '<name> <x> <y> [metadata]'."""
        body, meta = self._metadata(value, ZONE_KEYS)
        parts = body.split()
        if len(parts) != 3:
            raise MapError(
                f"expected '<name> <x> <y> [metadata]', got '{value}'")
        name, x, y = parts
        if "-" in name:
            raise MapError(f"zone name '{name}' must not contain '-'")
        zone_type = meta.get("zone", "normal")
        allowed = [kind.value for kind in ZoneType]
        if zone_type not in allowed:
            raise MapError(f"invalid zone type '{zone_type}' "
                           f"(allowed: {', '.join(allowed)})")
        return Zone(
            name=name,
            x=self._integer(x, "x coordinate"),
            y=self._integer(y, "y coordinate"),
            zone_type=ZoneType(zone_type),
            max_drones=self._positive(meta.get("max_drones", "1"),
                                      "max_drones"),
            color=meta.get("color"),
        )

    def _connection(self, value: str) -> Connection:
        """Parse '<zone1>-<zone2> [metadata]'."""
        body, meta = self._metadata(value, CONNECTION_KEYS)
        ends = body.split("-")
        if len(body.split()) != 1 or len(ends) != 2 or not all(ends):
            raise MapError(f"connection '{body}' must be '<zone1>-<zone2>' "
                           "with exactly one '-'")
        capacity = self._positive(meta.get("max_link_capacity", "1"),
                                  "max_link_capacity")
        return Connection(ends[0], ends[1], capacity)

    @staticmethod
    def _metadata(value: str, allowed: tuple[str, ...]
                  ) -> tuple[str, dict[str, str]]:
        """Split 'text [key=value ...]' into the text and its metadata.

        Args:
            value: The part of the line after the keyword.
            allowed: Metadata keys accepted on this kind of line.

        Returns:
            The text before the brackets, and the key/value pairs.
        """
        if "[" not in value and "]" not in value:
            return value, {}
        body, _, block = value.partition("[")
        if not block.endswith("]") or "[" in block or block.count("]") > 1:
            raise MapError(f"malformed metadata block '[{block}'")
        meta: dict[str, str] = {}
        for token in block[:-1].split():
            key, equal, item = token.partition("=")
            if not equal or not key or not item or "=" in item:
                raise MapError(f"metadata '{token}' must be 'key=value'")
            if key not in allowed:
                raise MapError(f"unknown metadata key '{key}' "
                               f"(allowed: {', '.join(allowed)})")
            if key in meta:
                raise MapError(f"metadata key '{key}' is repeated")
            meta[key] = item
        return body.strip(), meta

    @staticmethod
    def _integer(text: str, what: str) -> int:
        """Convert text to an integer, rejecting floats and words."""
        if not INTEGER.fullmatch(text):
            raise MapError(f"{what} must be an integer, got '{text}'")
        return int(text)

    def _positive(self, text: str, what: str) -> int:
        """Convert text to a strictly positive integer."""
        value = self._integer(text, what)
        if value <= 0:
            raise MapError(f"{what} must be a positive integer, got {value}")
        return value
