"""The arena the fake robot drives in: a grid, a lidar and a planner.

Everything here is pure Python on plain tuples and lists. No rclpy, no
messages. That is deliberate: the geometry is the part worth testing, and a
test that needs a ROS graph to check that a ray stops at a wall is a test
nobody runs.

The grid is *not* ``maps/arena_map.pgm``. That map is 45x47 cells -- 2.25 m by
2.35 m -- and the silo row in ``imdl_autonomy/config/silos.yaml`` runs out to
x = 1.95, well outside it. A fake that loaded the real map would show a robot
driving through blank unknown space for most of a batch, which is a worse
rehearsal than an arena that actually contains the installation. So the arena
below is synthetic and sized around the silo row, and the page it feeds says
so. Resolution and the trinary occupancy convention are the real ones, so a
consumer cannot tell the difference by its message.

Occupancy follows ``nav_msgs/OccupancyGrid``: 0 free, 100 occupied, -1
unknown, row-major from the origin corner.
"""

from __future__ import annotations

import heapq
import math
from dataclasses import dataclass, field

#: Cell size, matching ``slam_toolbox_params.yaml`` and the saved arena map.
RESOLUTION = 0.05

#: Lidar limits from ``slam_toolbox_params.yaml``: an RPLIDAR C1 cannot see
#: closer than 0.1 m, and the arena is nowhere near 12 m across.
LASER_MIN_RANGE = 0.1
LASER_MAX_RANGE = 12.0

#: Beams in one revolution. The C1 reports a few hundred; 360 keeps the ray
#: cast cheap enough to run at 10 Hz in Python while still drawing a wall as
#: a line rather than a dotted one.
LASER_BEAMS = 360

#: ``nav2_params.yaml`` inflates by this much around an obstacle. The fake
#: publishes a costmap rather than running Nav2, so the number has to be
#: repeated here; keep the two in step or the page lies about clearance.
INFLATION_RADIUS = 0.35
ROBOT_RADIUS = 0.17


@dataclass(frozen=True)
class Box:
    """An axis-aligned solid, in metres in the map frame."""

    x0: float
    y0: float
    x1: float
    y1: float
    label: str = ''

    def contains(self, x: float, y: float) -> bool:
        return self.x0 <= x <= self.x1 and self.y0 <= y <= self.y1


@dataclass
class Arena:
    """A static occupancy grid with the geometry that built it."""

    width: int
    height: int
    resolution: float
    origin_x: float
    origin_y: float
    cells: list[int] = field(repr=False)
    solids: tuple[Box, ...] = ()

    # ------------------------------------------------------------ indexing

    def cell_of(self, x: float, y: float) -> tuple[int, int]:
        """Grid coordinates of a point. May be outside the grid."""
        return (int(math.floor((x - self.origin_x) / self.resolution)),
                int(math.floor((y - self.origin_y) / self.resolution)))

    def centre_of(self, col: int, row: int) -> tuple[float, float]:
        return (self.origin_x + (col + 0.5) * self.resolution,
                self.origin_y + (row + 0.5) * self.resolution)

    def inside(self, col: int, row: int) -> bool:
        return 0 <= col < self.width and 0 <= row < self.height

    def at(self, col: int, row: int) -> int:
        """Occupancy of a cell; outside the grid reads as unknown."""
        if not self.inside(col, row):
            return -1
        return self.cells[row * self.width + col]

    def occupied(self, x: float, y: float) -> bool:
        """True for a wall or a solid. Off-grid counts as blocked: the fake
        robot has no business leaving the arena, and treating unknown as free
        would let the planner escape through a corner."""
        col, row = self.cell_of(x, y)
        return self.at(col, row) != 0

    # ------------------------------------------------------------- raycast

    def cast(self, x: float, y: float, angle: float,
             max_range: float = LASER_MAX_RANGE) -> float:
        """Range to the first occupied cell along a ray, or ``inf``.

        A plain fixed-step march rather than a DDA. At 0.02 m the error is
        under half a cell, the arena is six metres wide, and the readable
        version is the one that gets fixed when the geometry changes.
        """
        step = self.resolution * 0.4
        dx, dy = math.cos(angle) * step, math.sin(angle) * step
        steps = int(max_range / step)
        px, py = x, y
        for i in range(1, steps + 1):
            px += dx
            py += dy
            if self.occupied(px, py):
                distance = i * step
                return distance if distance >= LASER_MIN_RANGE else LASER_MIN_RANGE
        return math.inf

    def scan_from(self, x: float, y: float, yaw: float,
                  beams: int = LASER_BEAMS) -> list[float]:
        """One revolution, starting at ``-pi`` relative to the robot.

        Ranges are in the lidar frame, which is what ``sensor_msgs/LaserScan``
        wants: the consumer adds the robot's yaw back through TF.
        """
        return [self.cast(x, y, yaw - math.pi + 2 * math.pi * i / beams)
                for i in range(beams)]

    # ------------------------------------------------------------ costmap

    def inflated(self, inflation_radius: float = INFLATION_RADIUS) -> list[int]:
        """A Nav2-looking costmap: 254 on an obstacle, falling off with range.

        A brute-force distance transform over a 120x100 grid, done once at
        startup. Nav2's own curve is exponential with a cost scaling factor;
        this is linear, because the page draws it as a halo and nothing
        downstream plans on it.
        """
        reach = int(math.ceil(inflation_radius / self.resolution))
        distance = [reach + 1] * (self.width * self.height)
        frontier: list[tuple[int, int]] = []
        for row in range(self.height):
            for col in range(self.width):
                if self.at(col, row) != 0:
                    distance[row * self.width + col] = 0
                    frontier.append((col, row))

        # Breadth-first from every obstacle at once gives each free cell its
        # distance to the nearest one, in cells.
        head = 0
        while head < len(frontier):
            col, row = frontier[head]
            head += 1
            here = distance[row * self.width + col]
            if here >= reach:
                continue
            for dcol, drow in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                ncol, nrow = col + dcol, row + drow
                if not self.inside(ncol, nrow):
                    continue
                index = nrow * self.width + ncol
                if distance[index] > here + 1:
                    distance[index] = here + 1
                    frontier.append((ncol, nrow))

        lethal = int(math.ceil(ROBOT_RADIUS / self.resolution))
        costs = []
        for value in distance:
            if value == 0:
                costs.append(254)
            elif value <= lethal:
                costs.append(253)
            elif value > reach:
                costs.append(0)
            else:
                span = max(1, reach - lethal)
                costs.append(int(252 * (1.0 - (value - lethal) / span)))
        return costs

    # ------------------------------------------------------------ planning

    def plan(self, start: tuple[float, float], goal: tuple[float, float],
             clearance: float = ROBOT_RADIUS) -> list[tuple[float, float]]:
        """An 8-connected A* path in metres, or ``[]`` if there is none.

        The clearance is applied by refusing cells whose own neighbourhood
        holds an obstacle, which is cruder than planning on the costmap but
        keeps the fake's plan off the walls, which is all the page shows.
        """
        pad = int(round(clearance / self.resolution))
        start_cell = self._nearest_free(self.cell_of(*start), pad)
        goal_cell = self._nearest_free(self.cell_of(*goal), pad)
        if start_cell is None or goal_cell is None:
            return []
        if start_cell == goal_cell:
            return [start, goal]

        def heuristic(cell: tuple[int, int]) -> float:
            return math.hypot(cell[0] - goal_cell[0], cell[1] - goal_cell[1])

        open_set: list[tuple[float, tuple[int, int]]] = [
            (heuristic(start_cell), start_cell)]
        came_from: dict[tuple[int, int], tuple[int, int]] = {}
        best = {start_cell: 0.0}
        neighbours = ((1, 0), (-1, 0), (0, 1), (0, -1),
                      (1, 1), (1, -1), (-1, 1), (-1, -1))

        while open_set:
            _, cell = heapq.heappop(open_set)
            if cell == goal_cell:
                return self._trace(came_from, cell, start, goal)
            for dcol, drow in neighbours:
                nxt = (cell[0] + dcol, cell[1] + drow)
                if not self._free_with_pad(nxt, pad):
                    continue
                step = math.hypot(dcol, drow)
                cost = best[cell] + step
                if cost < best.get(nxt, math.inf):
                    best[nxt] = cost
                    came_from[nxt] = cell
                    heapq.heappush(open_set, (cost + heuristic(nxt), nxt))
        return []

    def _free_with_pad(self, cell: tuple[int, int], pad: int) -> bool:
        col, row = cell
        if not self.inside(col, row) or self.at(col, row) != 0:
            return False
        for drow in range(-pad, pad + 1):
            for dcol in range(-pad, pad + 1):
                if self.at(col + dcol, row + drow) != 0:
                    return False
        return True

    def _nearest_free(self, cell: tuple[int, int],
                      pad: int) -> tuple[int, int] | None:
        """The closest cell a padded robot fits in.

        A silo's outlet is *inside* the silo, so a goal taken straight from
        silos.yaml is always blocked. Snapping to the nearest free cell is
        what Nav2's own goal checker ends up doing, and it means the config
        can name the thing rather than a standoff pose next to it.
        """
        if self._free_with_pad(cell, pad):
            return cell
        for radius in range(1, 40):
            for drow in range(-radius, radius + 1):
                for dcol in range(-radius, radius + 1):
                    if max(abs(dcol), abs(drow)) != radius:
                        continue
                    candidate = (cell[0] + dcol, cell[1] + drow)
                    if self._free_with_pad(candidate, pad):
                        return candidate
        return None

    def _trace(self, came_from, cell, start, goal):
        path = [cell]
        while cell in came_from:
            cell = came_from[cell]
            path.append(cell)
        path.reverse()
        points = [self.centre_of(*c) for c in path]
        # The true endpoints matter more than the cell centres they snapped
        # to, except where the goal was snapped out of a solid.
        points[0] = start
        if not self.occupied(*goal):
            points[-1] = goal
        return points


def cost_to_occupancy(cost: int) -> int:
    """Costmap cost (0..254) as the 0..100 an OccupancyGrid can carry.

    ``nav2_costmap_2d`` publishes its costmap on an OccupancyGrid too, and
    scales it exactly like this so RViz's Map display can show the inflation
    layer. Keeping the same scaling is what lets one renderer draw the map
    and the costmap.
    """
    if cost >= 253:
        return 100
    return int(round(cost * 99.0 / 252.0))


def build_arena(solids: tuple[Box, ...] = (),
                bounds: tuple[float, float, float, float] = (-2.0, -2.0, 4.0, 3.0),
                resolution: float = RESOLUTION,
                wall: float = 0.10) -> Arena:
    """A walled rectangle with ``solids`` stamped into it.

    ``bounds`` is the inside of the walls, in metres. The grid origin sits on
    the outside of the wall so the wall itself is on the map, the way a SLAM
    map has the room's walls in it rather than ending at them.
    """
    x0, y0, x1, y1 = bounds
    origin_x, origin_y = x0 - wall, y0 - wall
    width = int(round((x1 - x0 + 2 * wall) / resolution))
    height = int(round((y1 - y0 + 2 * wall) / resolution))

    arena = Arena(width=width, height=height, resolution=resolution,
                  origin_x=origin_x, origin_y=origin_y,
                  cells=[0] * (width * height), solids=solids)

    for row in range(height):
        for col in range(width):
            x, y = arena.centre_of(col, row)
            on_wall = (x < x0 or x > x1 or y < y0 or y > y1)
            inside_solid = any(box.contains(x, y) for box in solids)
            if on_wall or inside_solid:
                arena.cells[row * width + col] = 100
    return arena


def feed_arena(silos) -> Arena:
    """The arena the fake run uses: the silo row, two pens and a post.

    ``silos`` is the parsed ``silos.yaml`` list, so the solids land wherever
    the config says the silos stand and the fake stays honest if someone
    finally measures them.
    """
    solids = []
    for silo in silos:
        half = 0.22
        solids.append(Box(silo['x'] - half, silo['y'] - half,
                          silo['x'] + half, silo['y'] + half,
                          label=silo.get('id', 'silo')))
    solids += [
        # Two cattle pens along the far side, and a roof post the planner has
        # to go round -- without something in the middle every plan is a
        # straight line and the page looks like it is drawing nothing.
        Box(-1.70, 2.10, 0.40, 2.90, label='pen A'),
        Box(0.90, 2.10, 3.70, 2.90, label='pen B'),
        Box(1.15, 0.15, 1.35, 0.35, label='post'),
    ]
    return build_arena(tuple(solids))
