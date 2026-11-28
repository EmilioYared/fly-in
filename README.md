*This project has been created as part of the 42 curriculum by eyared.*

# Fly-in

## Description

Fly-in moves a fleet of drones from a **start hub** to an **end hub** through a
network of zones, in as few simulation turns as possible. Each turn, a drone
either waits or moves to a neighbouring zone:

- A zone holds at most `max_drones` drones (default 1). The start and end hubs
  are exempt.
- A connection carries at most `max_link_capacity` drones per turn (default 1),
  both directions together.
- Entering a zone costs 1 turn, or 2 turns for a `restricted` zone. `priority`
  zones cost 1 turn and are preferred. `blocked` zones can never be entered.

The program reads a map file, plans a route for every drone, replays the
plans in a simulation that checks every rule, and prints one line per turn:

```
D1-roof1 D2-corridorA
D1-roof2 D2-tunnelB
D1-goal D2-goal
```

`D<ID>-<zone>` means the drone ends the turn in that zone. `D<ID>-<connection>`
means it is half way through a 2-turn flight to a restricted zone. Drones that
do not move are not printed. A summary goes to standard error, for example
`# 26 turns, 15 drones, 19.0 turns per drone on average`.

## Instructions

Requirements: Python 3.10 or later. The program itself needs no package;
`flake8` and `mypy` are only needed for `make lint`.

```sh
make install                                   # .venv with flake8 and mypy
make run MAP=maps/easy/01_linear_path.txt      # solve a map
make debug MAP=maps/easy/01_linear_path.txt    # same, under pdb
make lint                                      # flake8 + mypy (subject flags)
make lint-strict                               # flake8 + mypy --strict
make clean                                     # remove caches
```

Without `make`: `python3 fly_in.py <map_file>`.

The maps are not in the repository: use the ones provided with the subject
(`tar xzf maps.tar.gz`). Any problem (missing file, syntax error, duplicate
connection, unreachable end...) prints `Error: ...` with the line number when
there is one, and exits with code 1. The program never crashes with a
traceback.

### Files

| File | Content |
|---|---|
| `fly_in.py` | `FlyIn`: runs parser → planner → simulation → display |
| `errors.py` | `FlyInError` and its subclasses `MapError`, `RoutingError`, `SimulationError` |
| `models.py` | `ZoneType`, `Zone`, `Connection`, `Network` (the graph) |
| `parser.py` | `MapParser`: reads the map format, line-numbered errors |
| `planner.py` | `Planner`: Dijkstra + space-time A\*, the routing algorithm |
| `simulation.py` | `Simulation`: replays the plans turn by turn and checks the rules |
| `display.py` | `TerminalDisplay`: the (colored) output |

## Algorithm

### Choices where the subject leaves room

- **Zone capacity** is counted at the end of each turn. A drone leaving a zone
  frees its place in the same turn, so a line of drones can advance together.
- **Link capacity** counts every drone using the connection during the turn,
  in both directions.
- **Restricted zones:** the drone flies on the connection during the first
  turn and must land on the second. It uses the connection on **both** turns
  (it "occupies the connection during transit").
- **Priority zones** break ties: between two routes arriving at the same turn,
  the one through more priority zones is chosen.

### Prioritized planning with a space-time A\*

The drones are planned **one after the other**, D1 first:

1. **Distances (once).** A Dijkstra search runs backward from the end hub and
   gives every zone its minimum number of turns to the end, ignoring the
   other drones. Zones that cannot reach the end are dropped, so no drone
   walks into a dead end. If the start cannot reach the end, the program
   stops with `no path`.
2. **Search (per drone).** An A\* search explores states `(zone, turn)`.
   From a state, a drone can wait (go to `(zone, turn + 1)`) or move to a
   neighbour (`turn + 1`, or `turn + 2` for a restricted zone). A move is only
   allowed if the connection still has room on every turn of the move and the
   zone has room when the drone arrives. The A\* priority is
   `turn + distance to the end`. The distance never overestimates, so the
   first time the search reaches the end hub, it is the earliest possible
   arrival for this drone.
3. **Booking.** The chosen path is written into two reservation tables:
   drones per `(zone, turn)` and drones per `(connection, turn)`. Later drones
   see these bookings and go around them, or wait.

Because each drone avoids everything already booked, the drones spread over
the parallel routes by themselves (when the short route is full, the next
drone takes a longer one if it arrives earlier), wait when they must, and can
never collide or deadlock. Waiting at the start always works in the end, so a
search never needs to look further than the last booked turn plus the length
of the shortest path.

The **simulation** then replays all the plans and checks every rule again,
independently of the planner: legal moves, no blocked zones, landing after a
restricted flight, zone and connection capacities, every drone delivered. An
invalid simulation is never printed.

### Efficiency

With `Z` zones, `C` connections, `D` drones and `T` turns:

- Dijkstra: `O((Z + C) log Z)`, computed **once** and reused by every search,
  like the neighbour lists. Paths are not recalculated: each drone is
  searched once.
- One A\* search: at most `O(Z · T)` states, each popped from a heap, so
  about `O((Z + C) · T · log(Z · T))`. The whole fleet costs `D` times that.
- Memory: the reservation tables hold one entry per drone and turn of its
  path, `O(D · T)`; a search keeps its visited states, `O(Z · T)`.

Any number of drones works. On a single-file corridor, the worst case (each
drone waits for the previous one), 1,000 drones take about 2 s, 5,000 about
45 s and 10,000 about 3.5 minutes. Wider maps are much faster.

### Results

| Map | Drones | Turns | Target |
|---|---|---|---|
| easy / 01_linear_path | 2 | 4 | ≤ 6 |
| easy / 02_simple_fork | 4 | 4 | ≤ 8 |
| easy / 03_basic_capacity | 4 | 4 | ≤ 6 |
| medium / 01_dead_end_trap | 5 | 8 | ≤ 12 |
| medium / 02_circular_loop | 6 | 15 | ≤ 15 |
| medium / 03_priority_puzzle | 5 | 7 | ≤ 12 |
| hard / 01_maze_nightmare | 8 | 13 | ≤ 30 |
| hard / 02_capacity_hell | 12 | 16 | ≤ 35 |
| hard / 03_ultimate_challenge | 15 | 26 | ≤ 45 |
| challenger / 01_the_impossible_dream | 25 | 43 | record 45 |

Every target is matched or beaten, and the challenger map beats the 45-turn
record. Planning one drone at a time is not guaranteed to be optimal in
general (an early drone can take a spot that would have helped a later one),
but it reaches these numbers with simple, easy-to-check code.

## Visual representation

The visual feedback is a **colored terminal output**. The printed lines are
the official output; colors only add escape codes around the words, so the
text is exactly the same with or without them:

- each **drone id** (`D3`) is bold in its own color, so one drone can be
  followed from line to line;
- each **zone name** has the `color=` given in the map (unknown names stay
  uncolored), so you can see at a glance which part of the map the fleet is
  in;
- a **connection name** (a drone half way to a restricted zone) is dimmed, so
  the 2-turn moves stand out;
- under every turn, a dimmed line shows **how full each hub is**
  (`junction 2/2  path_a 1/1`), so bottlenecks are visible at a glance. It
  is written to standard error, so the standard output keeps the exact
  required format.

Colors turn off automatically when the output goes to a file or a pipe, or
when the `NO_COLOR` variable is set, so scripts always read the plain format.
The summary line gives the number of turns and the average turns per drone.

## Resources

### References

- Cormen, Leiserson, Rivest, Stein, *Introduction to Algorithms*: Dijkstra,
  heaps.
- Hart, Nilsson, Raphael, *A Formal Basis for the Heuristic Determination of
  Minimum Cost Paths* (1968): the A\* algorithm.
- Silver, *Cooperative Pathfinding* (AIIDE 2005): prioritized planning with a
  space-time A\* and a reservation table.
- Python documentation: `heapq`, `collections.Counter`, `dataclasses`,
  `enum`, `typing`.
- ANSI escape codes (256-color mode) and the `NO_COLOR` convention
  (no-color.org).
- PEP 8, PEP 257, flake8 and mypy documentation.

### How AI was used

An AI was given the codebase, and prompted to refine the README file that I created and the generation of docstrings.
