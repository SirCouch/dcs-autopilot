"""Universal airfield surface parser, centerline A* taxi planner, and ground controller.

Works at any airfield on any DCS map from any parking spot without reading a
.miz file: consumes the Mission Hook v8 ``DCS_AI_PILOT_AIRFIELD_SURFACE|``
pavement/parking/obstacle scan (from ``land.getSurfaceType``) and routes cleanly
to the selected takeoff runway threshold via centerline-weighted A*.
"""

from __future__ import annotations

import heapq
import json
import math
from collections import deque
from dataclasses import dataclass
from pathlib import Path

from .f16lt import angle_diff
from .mission import Runway, runway_geometry
from .models import (
    AxisCommand,
    CockpitAction,
    CockpitState,
    EngineState,
    Telemetry,
    Vec3,
    clamp,
)
from .startup import CMD_HOTAS_NWS, DEV_HOTAS

SURFACE_MARKER = "DCS_AI_PILOT_AIRFIELD_SURFACE|"
SURFACE_PART_MARKER = "DCS_AI_PILOT_AIRFIELD_SURFACE_PART|"
SURFACE_SCHEMA = "DCSAI_SURFACE/1"
TAIL_BYTES = 4_000_000


@dataclass(frozen=True, slots=True)
class ParkingSpot:
    spot_id: int
    term_type: int
    north_m: float
    east_m: float


@dataclass(frozen=True, slots=True)
class GroundObstacle:
    north_m: float
    east_m: float
    radius_m: float = 14.0


@dataclass(frozen=True, slots=True)
class AirfieldSurfaceMap:
    """Decoded paved-surface occupancy grid for one DCS airbase."""

    airbase: str
    theatre: str
    emitted_t: float
    origin_x_m: float
    origin_z_m: float
    cell_m: float
    rows: int
    cols: int
    paved: bytes  # length rows * cols, values 0 or 1
    parking: tuple[ParkingSpot, ...] = ()
    obstacles: tuple[GroundObstacle, ...] = ()

    def world_to_cell(self, north_m: float, east_m: float) -> tuple[int, int]:
        r = round((north_m - self.origin_x_m) / self.cell_m)
        c = round((east_m - self.origin_z_m) / self.cell_m)
        return (max(0, min(self.rows - 1, r)), max(0, min(self.cols - 1, c)))

    def cell_to_world(self, r: int, c: int) -> tuple[float, float]:
        return (self.origin_x_m + r * self.cell_m, self.origin_z_m + c * self.cell_m)

    def is_paved_cell(self, r: int, c: int) -> bool:
        if r < 0 or r >= self.rows or c < 0 or c >= self.cols:
            return False
        return self.paved[r * self.cols + c] == 1

    def is_paved(self, north_m: float, east_m: float) -> bool:
        r = round((north_m - self.origin_x_m) / self.cell_m)
        c = round((east_m - self.origin_z_m) / self.cell_m)
        return self.is_paved_cell(r, c)

    def summary(self) -> dict[str, object]:
        paved_cells = sum(self.paved)
        return {
            "airbase": self.airbase,
            "theatre": self.theatre,
            "emitted_t": round(self.emitted_t, 1),
            "cell_m": self.cell_m,
            "grid_shape": [self.rows, self.cols],
            "paved_cells": paved_cells,
            "parking_count": len(self.parking),
            "obstacle_count": len(self.obstacles),
        }


def decode_rle_grid(rle: str, expected_len: int) -> bytes:
    buf = bytearray()
    if not rle:
        raise ValueError("empty RLE pavement grid")
    for token in rle.split(","):
        parts = token.split(":")
        if len(parts) != 2:
            raise ValueError(f"invalid RLE token: {token!r}")
        bit = int(parts[0])
        count = int(parts[1])
        if bit not in (0, 1) or count < 0:
            raise ValueError(f"invalid RLE value: {token!r}")
        if len(buf) + count > expected_len:
            raise ValueError("RLE grid exceeds rows * cols")
        buf.extend(bytes([bit]) * count)
    if len(buf) != expected_len:
        raise ValueError(f"RLE grid length {len(buf)} != expected {expected_len}")
    return bytes(buf)


def encode_rle_grid(grid: bytes) -> str:
    if not grid:
        return ""
    parts: list[str] = []
    cur = grid[0]
    count = 1
    for b in grid[1:]:
        if b == cur:
            count += 1
        else:
            parts.append(f"{cur}:{count}")
            cur = b
            count = 1
    parts.append(f"{cur}:{count}")
    return ",".join(parts)


def parse_airfield_surface(payload: str) -> AirfieldSurfaceMap:
    try:
        doc = json.loads(payload)
    except json.JSONDecodeError as exc:
        raise ValueError("airfield surface payload is not valid JSON") from exc
    if not isinstance(doc, dict) or doc.get("schema") != SURFACE_SCHEMA:
        raise ValueError("unsupported airfield surface schema")
    rows = int(doc["rows"])
    cols = int(doc["cols"])
    cell_m = float(doc["cell_m"])
    if rows < 1 or cols < 1 or rows * cols > 250_000 or not math.isfinite(cell_m) or cell_m <= 0:
        raise ValueError("invalid airfield surface grid dimensions")
    paved = decode_rle_grid(str(doc["rle"]), rows * cols)
    parking = tuple(
        ParkingSpot(
            spot_id=int(item.get("id", 0)),
            term_type=int(item.get("type", 0)),
            north_m=float(item["x"]),
            east_m=float(item["z"]),
        )
        for item in doc.get("parking") or ()
        if isinstance(item, dict) and "x" in item and "z" in item
    )
    obstacles = tuple(
        GroundObstacle(
            north_m=float(item["x"]),
            east_m=float(item["z"]),
            radius_m=float(item.get("r", 14.0)),
        )
        for item in doc.get("obstacles") or ()
        if isinstance(item, dict) and "x" in item and "z" in item
    )
    return AirfieldSurfaceMap(
        airbase=str(doc.get("airbase", "")),
        theatre=str(doc.get("theatre", "")),
        emitted_t=float(doc.get("emitted_t", 0.0)),
        origin_x_m=float(doc["origin_x_m"]),
        origin_z_m=float(doc["origin_z_m"]),
        cell_m=cell_m,
        rows=rows,
        cols=cols,
        paved=paved,
        parking=parking,
        obstacles=obstacles,
    )


def latest_airfield_surface(log_path: Path, airbase: str = "") -> AirfieldSurfaceMap | None:
    """Read the newest single-line or chunked DCS_AI_PILOT_AIRFIELD_SURFACE record."""
    if not log_path.is_file():
        return None
    with log_path.open("rb") as stream:
        stream.seek(0, 2)
        size = stream.tell()
        stream.seek(max(0, size - TAIL_BYTES))
        text = stream.read().decode("utf-8", errors="replace")
    wanted = airbase.strip().casefold()

    # Track newest complete surface by line index so single-line and chunked
    # emissions interoperate seamlessly regardless of airbase size.
    best_line = -1
    best_surface: AirfieldSurfaceMap | None = None
    chunks: dict[tuple[int, int], tuple[int, dict[int, str]]] = {}

    for idx, line in enumerate(text.splitlines()):
        at_single = line.find(SURFACE_MARKER)
        if at_single >= 0:
            try:
                surface = parse_airfield_surface(line[at_single + len(SURFACE_MARKER) :].strip())
            except (ValueError, KeyError):
                continue
            if not wanted or surface.airbase.casefold() == wanted:
                best_line = idx
                best_surface = surface
            continue

        at_part = line.find(SURFACE_PART_MARKER)
        if at_part >= 0:
            body = line[at_part + len(SURFACE_PART_MARKER) :]
            parts = body.split("|", 3)
            if len(parts) != 4:
                continue
            try:
                gen = int(parts[0])
                part_no = int(parts[1])
                total = int(parts[2])
            except ValueError:
                continue
            if total <= 0 or not (1 <= part_no <= total):
                continue
            key = (gen, total)
            _, mapping = chunks.setdefault(key, (idx, {}))
            mapping[part_no] = parts[3]
            chunks[key] = (idx, mapping)
            if len(mapping) == total:
                assembled = "".join(mapping[i] for i in range(1, total + 1))
                try:
                    surface = parse_airfield_surface(assembled)
                except (ValueError, KeyError):
                    continue
                if idx >= best_line and (not wanted or surface.airbase.casefold() == wanted):
                    best_line = idx
                    best_surface = surface
    return best_surface


@dataclass(frozen=True, slots=True)
class TaxiWaypoint:
    north_m: float
    east_m: float
    max_speed_kts: float = 14.0
    label: str = "taxi"


@dataclass(frozen=True, slots=True)
class TaxiRoute:
    airbase: str
    runway_designator: str
    waypoints: tuple[TaxiWaypoint, ...]
    total_distance_m: float
    already_on_runway: bool = False
    used_bridge_fallback: bool = False

    def summary(self) -> dict[str, object]:
        return {
            "airbase": self.airbase,
            "runway": self.runway_designator,
            "waypoint_count": len(self.waypoints),
            "total_distance_m": round(self.total_distance_m, 1),
            "already_on_runway": self.already_on_runway,
            "used_bridge_fallback": self.used_bridge_fallback,
        }


def _nearest_passable(
    passable: bytearray, rows: int, cols: int, start_r: int, start_c: int, max_radius: int = 8
) -> tuple[int, int] | None:
    if passable[start_r * cols + start_c]:
        return (start_r, start_c)
    best: tuple[int, int] | None = None
    best_d2 = 10**9
    for dr in range(-max_radius, max_radius + 1):
        rr = start_r + dr
        if rr < 0 or rr >= rows:
            continue
        for dc in range(-max_radius, max_radius + 1):
            cc = start_c + dc
            if cc < 0 or cc >= cols:
                continue
            if passable[rr * cols + cc]:
                d2 = dr * dr + dc * dc
                if d2 < best_d2:
                    best_d2 = d2
                    best = (rr, cc)
    return best


def _clearance_transform(passable: bytearray, rows: int, cols: int) -> list[int]:
    """Manhattan distance from each passable cell to the nearest blocked/off-pavement cell."""
    dist = [-1] * (rows * cols)
    queue: deque[tuple[int, int]] = deque()
    for r in range(rows):
        row_off = r * cols
        for c in range(cols):
            if not passable[row_off + c]:
                dist[row_off + c] = 0
                queue.append((r, c))
    while queue:
        r, c = queue.popleft()
        nd = dist[r * cols + c] + 1
        for dr, dc in ((-1, 0), (1, 0), (0, -1), (0, 1)):
            nr, nc = r + dr, c + dc
            if 0 <= nr < rows and 0 <= nc < cols:
                idx = nr * cols + nc
                if dist[idx] == -1:
                    dist[idx] = nd
                    queue.append((nr, nc))
    return [d if d >= 0 else 10 for d in dist]


def _astar(
    passable: bytearray,
    clearance: list[int],
    rows: int,
    cols: int,
    start: tuple[int, int],
    goal: tuple[int, int],
    *,
    allow_off_pavement: bool = False,
) -> list[tuple[int, int]] | None:
    """Centerline-preferring 8-connected A* search."""
    sr, sc = start
    gr, gc = goal
    heap: list[tuple[float, float, int, int]] = [(math.hypot(gr - sr, gc - sc), 0.0, sr, sc)]
    g_score: dict[tuple[int, int], float] = {start: 0.0}
    came_from: dict[tuple[int, int], tuple[int, int]] = {}
    neighbors = (
        (-1, 0, 1.0),
        (1, 0, 1.0),
        (0, -1, 1.0),
        (0, 1, 1.0),
        (-1, -1, 1.41421356),
        (-1, 1, 1.41421356),
        (1, -1, 1.41421356),
        (1, 1, 1.41421356),
    )
    while heap:
        _, g_cur, r, c = heapq.heappop(heap)
        if (r, c) == goal:
            path = [(r, c)]
            while (r, c) in came_from:
                r, c = came_from[(r, c)]
                path.append((r, c))
            path.reverse()
            return path
        if g_cur > g_score.get((r, c), float("inf")) + 1e-9:
            continue
        for dr, dc, step in neighbors:
            nr, nc = r + dr, c + dc
            if nr < 0 or nr >= rows or nc < 0 or nc >= cols:
                continue
            idx = nr * cols + nc
            if not passable[idx]:
                if not allow_off_pavement:
                    continue
                penalty = 35.0
            else:
                clr = clearance[idx]
                # Prefer taxiway centerlines (higher clearance) over edges.
                penalty = 1.0 + 3.5 / max(float(clr), 0.5)
            tentative = g_cur + step * penalty
            nxt = (nr, nc)
            if tentative < g_score.get(nxt, float("inf")):
                g_score[nxt] = tentative
                came_from[nxt] = (r, c)
                h = math.hypot(gr - nr, gc - nc)
                heapq.heappush(heap, (tentative + h, tentative, nr, nc))
    return None


def _simplify_polyline(
    points: list[tuple[float, float]], tol_m: float = 8.0
) -> list[tuple[float, float]]:
    if len(points) <= 2:
        return points
    x1, y1 = points[0]
    x2, y2 = points[-1]
    dx, dy = x2 - x1, y2 - y1
    seg_len = math.hypot(dx, dy)
    max_dist = -1.0
    max_idx = 0
    for i in range(1, len(points) - 1):
        px, py = points[i]
        if seg_len < 1e-6:
            d = math.hypot(px - x1, py - y1)
        else:
            d = abs(dy * px - dx * py + x2 * y1 - y2 * x1) / seg_len
        if d > max_dist:
            max_dist = d
            max_idx = i
    if max_dist > tol_m:
        left = _simplify_polyline(points[: max_idx + 1], tol_m)
        right = _simplify_polyline(points[max_idx:], tol_m)
        return left[:-1] + right
    return [points[0], points[-1]]


def plan_taxi_route(
    surface: AirfieldSurfaceMap,
    *,
    start_north_m: float,
    start_east_m: float,
    start_heading_deg: float,
    runway: Runway,
    pullout_distance_m: float = 22.0,
) -> TaxiRoute:
    """Plan an obstacle-free, centerline-hugging taxi route from any parking spot."""
    hdg = runway.heading_rad
    # Check if already lined up near the active takeoff runway threshold.
    dx_t = start_north_m - runway.threshold_x_m
    dz_t = start_east_m - runway.threshold_z_m
    along_m = dx_t * math.cos(hdg) + dz_t * math.sin(hdg)
    lateral_m = -dx_t * math.sin(hdg) + dz_t * math.cos(hdg)
    lineup_north = runway.threshold_x_m + 35.0 * math.cos(hdg)
    lineup_east = runway.threshold_z_m + 35.0 * math.sin(hdg)
    if -40.0 <= along_m <= 250.0 and abs(lateral_m) <= max(20.0, runway.width_m * 0.55):
        wps = (TaxiWaypoint(lineup_north, lineup_east, max_speed_kts=6.0, label="runway_lineup"),)
        dist = math.hypot(lineup_north - start_north_m, lineup_east - start_east_m)
        return TaxiRoute(
            airbase=surface.airbase or runway.airbase,
            runway_designator=runway.designator,
            waypoints=wps,
            total_distance_m=dist,
            already_on_runway=True,
        )

    # Mark obstacles on a copy of the pavement grid (inflated by obstacle radius + wing clearance).
    rows, cols = surface.rows, surface.cols
    passable = bytearray(surface.paved)
    for obs in surface.obstacles:
        if math.hypot(obs.north_m - start_north_m, obs.east_m - start_east_m) < 15.0:
            continue
        inflate_cells = max(1, math.ceil((obs.radius_m + 6.0) / surface.cell_m))
        or_, oc = surface.world_to_cell(obs.north_m, obs.east_m)
        for dr in range(-inflate_cells, inflate_cells + 1):
            rr = or_ + dr
            if 0 <= rr < rows:
                for dc in range(-inflate_cells, inflate_cells + 1):
                    cc = oc + dc
                    if 0 <= cc < cols and math.hypot(dr, dc) * surface.cell_m <= obs.radius_m + 6.0:
                        passable[rr * cols + cc] = 0

    clearance = _clearance_transform(passable, rows, cols)

    # Pull straight forward out of a parking spot / hardened aircraft shelter
    # before turning so wingtips clear shelter walls.
    sh = math.radians(start_heading_deg)
    pull_north = start_north_m + pullout_distance_m * math.cos(sh)
    pull_east = start_east_m + pullout_distance_m * math.sin(sh)
    start_cell = _nearest_passable(
        passable, rows, cols, *surface.world_to_cell(pull_north, pull_east)
    )
    if start_cell is None:
        start_cell = surface.world_to_cell(start_north_m, start_east_m)

    # Aim for the runway threshold entry (30 m past threshold on centerline).
    goal_north = runway.threshold_x_m + 30.0 * math.cos(hdg)
    goal_east = runway.threshold_z_m + 30.0 * math.sin(hdg)
    goal_cell = _nearest_passable(
        passable, rows, cols, *surface.world_to_cell(goal_north, goal_east)
    )
    if goal_cell is None:
        goal_cell = surface.world_to_cell(goal_north, goal_east)

    used_fallback = False
    cell_path = _astar(
        passable, clearance, rows, cols, start_cell, goal_cell, allow_off_pavement=False
    )
    if cell_path is None:
        used_fallback = True
        cell_path = _astar(
            passable, clearance, rows, cols, start_cell, goal_cell, allow_off_pavement=True
        )
    if not cell_path:
        raise ValueError("unable to find a taxi route to the selected runway")

    raw_pts: list[tuple[float, float]] = [(pull_north, pull_east)]
    for r, c in cell_path[1:]:
        raw_pts.append(surface.cell_to_world(r, c))
    raw_pts.append((goal_north, goal_east))
    # Final alignment point 80 m down runway centerline ensures straight nose-up alignment.
    align_north = runway.threshold_x_m + 80.0 * math.cos(hdg)
    align_east = runway.threshold_z_m + 80.0 * math.sin(hdg)
    simplified = _simplify_polyline(raw_pts, tol_m=max(6.0, surface.cell_m * 0.6))
    if math.hypot(simplified[-1][0] - align_north, simplified[-1][1] - align_east) > 15.0:
        simplified.append((align_north, align_east))

    # Assign curvature-aware target taxi speeds (slow down cleanly for turns & lineup).
    waypoints: list[TaxiWaypoint] = []
    total_dist = 0.0
    prev_n, prev_e = start_north_m, start_east_m
    for idx, (wn, we) in enumerate(simplified):
        total_dist += math.hypot(wn - prev_n, we - prev_e)
        if idx == 0:
            speed = 8.0
            label = "pullout"
        elif idx == len(simplified) - 1:
            speed = 5.0
            label = "runway_lineup"
        elif idx == len(simplified) - 2:
            speed = 6.5
            label = "hold_short_turn"
        else:
            nx, nz = simplified[idx + 1]
            in_hdg = math.degrees(math.atan2(we - prev_e, wn - prev_n))
            out_hdg = math.degrees(math.atan2(nz - we, nx - wn))
            turn = abs(angle_diff(out_hdg, in_hdg))
            speed = 7.0 if turn > 35.0 else (10.0 if turn > 18.0 else 14.0)
            label = "taxi_turn" if turn > 25.0 else "taxi"
        waypoints.append(TaxiWaypoint(wn, we, max_speed_kts=speed, label=label))
        prev_n, prev_e = wn, we

    return TaxiRoute(
        airbase=surface.airbase or runway.airbase,
        runway_designator=runway.designator,
        waypoints=tuple(waypoints),
        total_distance_m=total_dist,
        already_on_runway=False,
        used_bridge_fallback=used_fallback,
    )


@dataclass(frozen=True, slots=True)
class TaxiConfig:
    waypoint_capture_m: float = 16.0
    final_capture_m: float = 14.0
    lineup_heading_tol_deg: float = 8.0
    max_ground_speed_kts: float = 28.0
    steering_heading_gain: float = 0.035
    rudder_slew_per_s: float = 1.6
    throttle_slew_per_s: float = 0.45
    max_taxi_throttle: float = 0.34
    base_roll_throttle: float = 0.14


@dataclass(frozen=True, slots=True)
class TaxiGuidance:
    stage: str
    reason: str
    waypoint_index: int
    waypoint_count: int
    distance_to_waypoint_m: float
    desired_heading_deg: float
    target_speed_kts: float
    ground_speed_kts: float
    complete: bool

    def as_dict(self) -> dict[str, object]:
        return {
            "stage": self.stage,
            "reason": self.reason,
            "waypoint_index": self.waypoint_index,
            "waypoint_count": self.waypoint_count,
            "distance_to_waypoint_m": round(self.distance_to_waypoint_m, 1),
            "desired_heading_deg": round(self.desired_heading_deg, 1),
            "target_speed_kts": round(self.target_speed_kts, 1),
            "ground_speed_kts": round(self.ground_speed_kts, 1),
            "complete": self.complete,
        }


class TaxiExecutor:
    """Closed-loop F-16C NWS ground taxi controller from parking to runway lineup."""

    def __init__(
        self,
        route: TaxiRoute,
        runway: Runway,
        *,
        surface: AirfieldSurfaceMap | None = None,
        config: TaxiConfig | None = None,
    ) -> None:
        if not route.waypoints:
            raise ValueError("taxi route must contain at least one waypoint")
        self.route = route
        self.runway = runway
        self.surface = surface
        self.config = config or TaxiConfig()
        self.reset()

    def reset(self) -> None:
        self.stage = "TAXI"
        self.reason = "taxiing from parking to active runway"
        self._wp_index = 0
        self._prev_rudder = 0.0
        self._prev_throttle = 0.0
        self._last_nws_toggle_t = -1e9
        self._nws_release_pending = False
        self.last_guidance: TaxiGuidance | None = None

    @property
    def complete(self) -> bool:
        return self.stage == "COMPLETE"

    def arming_failure(self, telemetry: Telemetry) -> str | None:
        if telemetry.aircraft != "F-16C_50":
            return "taxi supports only the F-16C_50"
        if telemetry.position_m is None or telemetry.heading_deg is None:
            return "taxi requires ownship position and heading"
        if telemetry.agl_m is not None and telemetry.agl_m > 15.0:
            return "taxi requires the aircraft to be on the ground"
        if (
            telemetry.engine is not None
            and telemetry.engine.rpm_pct is not None
            and telemetry.engine.rpm_pct < 55.0
        ):
            return (
                "taxi requires running engine "
                f"(>= 55% RPM, got {telemetry.engine.rpm_pct:.1f}%)"
            )
        return None

    def envelope_failure(self, telemetry: Telemetry) -> str | None:
        if telemetry.aircraft != "F-16C_50":
            return "aircraft changed during taxi"
        if telemetry.agl_m is not None and telemetry.agl_m > 15.0:
            return "aircraft became airborne during taxi"
        gs = telemetry.ground_speed_kts or 0.0
        if gs > self.config.max_ground_speed_kts:
            return (
                f"taxi ground speed {gs:.1f} kt exceeded "
                f"{self.config.max_ground_speed_kts:.0f} kt limit"
            )
        if telemetry.bank_rad is not None and abs(math.degrees(telemetry.bank_rad)) > 10.0:
            return "excessive bank angle during ground taxi"
        return None

    def update(self, telemetry: Telemetry, *, dt: float) -> AxisCommand:
        if telemetry.position_m is None or telemetry.heading_deg is None:
            raise ValueError("taxi requires position and heading telemetry")
        if not math.isfinite(dt) or dt <= 0.0:
            raise ValueError("taxi dt must be positive and finite")

        now = telemetry.model_time
        north = telemetry.position_m.x
        east = telemetry.position_m.z
        heading = telemetry.heading_deg
        gs_kts = telemetry.ground_speed_kts or 0.0

        # Ensure NWS is engaged for ground steering.
        action: CockpitAction | None = None
        if self._nws_release_pending:
            action = CockpitAction(DEV_HOTAS, CMD_HOTAS_NWS, 0.0)
            self._nws_release_pending = False
        elif (
            not self.complete
            and telemetry.cockpit is not None
            and telemetry.cockpit.nws_engaged is not None
            and telemetry.cockpit.nws_engaged < 0.5
            and now - self._last_nws_toggle_t >= 1.5
        ):
            action = CockpitAction(DEV_HOTAS, CMD_HOTAS_NWS, 1.0)
            self._last_nws_toggle_t = now
            self._nws_release_pending = True

        # Advance waypoints as captured.
        while self._wp_index < len(self.route.waypoints) - 1:
            wp = self.route.waypoints[self._wp_index]
            if math.hypot(wp.north_m - north, wp.east_m - east) <= self.config.waypoint_capture_m:
                self._wp_index += 1
            else:
                break

        wp = self.route.waypoints[self._wp_index]
        dist_m = math.hypot(wp.north_m - north, wp.east_m - east)
        is_final = self._wp_index == len(self.route.waypoints) - 1

        if self.stage == "COMPLETE":
            self.last_guidance = TaxiGuidance(
                stage="COMPLETE",
                reason="lined up on active takeoff runway",
                waypoint_index=self._wp_index,
                waypoint_count=len(self.route.waypoints),
                distance_to_waypoint_m=dist_m,
                desired_heading_deg=self.runway.heading_deg,
                target_speed_kts=0.0,
                ground_speed_kts=gs_kts,
                complete=True,
            )
            return AxisCommand(
                rudder=0.0, throttle=0.0, gear_down=True, wheel_brake=True, cockpit_action=action
            )

        # Check final runway lineup completion.
        geom = runway_geometry(self.runway, telemetry)
        rwy_hdg_err = abs(angle_diff(heading, self.runway.heading_deg))
        if (
            is_final
            and dist_m <= self.config.final_capture_m
            and rwy_hdg_err <= self.config.lineup_heading_tol_deg
            and abs(geom.lateral_m) <= max(10.0, self.runway.width_m * 0.35)
        ):
            if gs_kts <= 3.0:
                self.stage = "COMPLETE"
                self.reason = "lined up on active takeoff runway"
                self.last_guidance = TaxiGuidance(
                    stage="COMPLETE",
                    reason=self.reason,
                    waypoint_index=self._wp_index,
                    waypoint_count=len(self.route.waypoints),
                    distance_to_waypoint_m=dist_m,
                    desired_heading_deg=self.runway.heading_deg,
                    target_speed_kts=0.0,
                    ground_speed_kts=gs_kts,
                    complete=True,
                )
                return AxisCommand(
                    rudder=0.0,
                    throttle=0.0,
                    gear_down=True,
                    wheel_brake=True,
                    cockpit_action=action,
                )
            desired_heading = self.runway.heading_deg
            target_speed_kts = 0.0
            self.stage = "LINEUP_STOP"
            self.reason = "stopping aligned on runway centerline"
        else:
            if is_final and dist_m <= 25.0:
                self.stage = "RUNWAY_LINEUP"
                self.reason = "aligning on active runway centerline"
                # Blend waypoint bearing into exact runway heading during final lineup.
                bearing = math.degrees(math.atan2(wp.east_m - east, wp.north_m - north)) % 360.0
                desired_heading = self.runway.heading_deg if dist_m <= 14.0 else bearing
            else:
                self.stage = "TAXI"
                self.reason = f"following taxiway ({wp.label})"
                desired_heading = (
                    math.degrees(math.atan2(wp.east_m - east, wp.north_m - north)) % 360.0
                )
            hdg_err_abs = abs(angle_diff(desired_heading, heading))
            turn_speed_cap = (
                5.5 if hdg_err_abs > 40.0 else (8.0 if hdg_err_abs > 20.0 else wp.max_speed_kts)
            )
            if is_final and dist_m < 30.0:
                turn_speed_cap = min(turn_speed_cap, max(3.5, dist_m * 0.25))
            target_speed_kts = turn_speed_cap

        heading_error_deg = angle_diff(desired_heading, heading)
        raw_rudder = clamp(heading_error_deg * self.config.steering_heading_gain, -0.85, 0.85)
        max_dr = self.config.rudder_slew_per_s * dt
        rudder = clamp(raw_rudder, self._prev_rudder - max_dr, self._prev_rudder + max_dr)
        self._prev_rudder = rudder

        speed_err = target_speed_kts - gs_kts
        wheel_brake = False
        if target_speed_kts <= 0.1 or speed_err < -2.2:
            target_throttle = 0.0
            wheel_brake = gs_kts > max(1.0, target_speed_kts + 1.5)
        elif speed_err < -0.5:
            target_throttle = 0.0
        else:
            target_throttle = clamp(
                self.config.base_roll_throttle + speed_err * 0.03,
                0.0,
                self.config.max_taxi_throttle,
            )
        max_dt = self.config.throttle_slew_per_s * dt
        throttle = clamp(
            target_throttle, self._prev_throttle - max_dt, self._prev_throttle + max_dt
        )
        self._prev_throttle = throttle

        self.last_guidance = TaxiGuidance(
            stage=self.stage,
            reason=self.reason,
            waypoint_index=self._wp_index,
            waypoint_count=len(self.route.waypoints),
            distance_to_waypoint_m=dist_m,
            desired_heading_deg=desired_heading,
            target_speed_kts=target_speed_kts,
            ground_speed_kts=gs_kts,
            complete=False,
        )
        return AxisCommand(
            pitch=0.0,
            roll=0.0,
            rudder=rudder,
            throttle=throttle,
            gear_down=True,
            wheel_brake=wheel_brake,
            cockpit_action=action,
        ).bounded()


class TaxiSimPlant:
    """Offline 2D tricycle-gear F-16 ground taxi simulator."""

    def __init__(
        self,
        *,
        north_m: float,
        east_m: float,
        heading_deg: float,
        elevation_m: float = 15.0,
        nws_engaged: bool = True,
    ) -> None:
        self.time_s = 0.0
        self.north_m = north_m
        self.east_m = east_m
        self.heading_rad = math.radians(heading_deg)
        self.elevation_m = elevation_m
        self.speed_mps = 0.0
        self.nws_engaged = nws_engaged

    def step(self, command: AxisCommand, dt: float) -> None:
        if (
            command.cockpit_action is not None
            and command.cockpit_action.device == DEV_HOTAS
            and command.cockpit_action.command == CMD_HOTAS_NWS
            and command.cockpit_action.value > 0.5
        ):
            self.nws_engaged = not self.nws_engaged
        # Longitudinal thrust, rolling drag, and wheel braking.
        thrust_accel = max(0.0, command.throttle - 0.06) * 5.0
        drag_accel = 0.22 + 0.008 * self.speed_mps
        brake_accel = 3.2 if command.wheel_brake else 0.0
        accel = thrust_accel - drag_accel - brake_accel
        self.speed_mps = max(0.0, self.speed_mps + accel * dt)
        # Bicycle-model NWS yaw rate (wheelbase ~4.0 m, max steering angle ~32 deg).
        if self.speed_mps > 0.05 and self.nws_engaged:
            steer_rad = clamp(command.rudder, -1.0, 1.0) * math.radians(32.0)
            yaw_rate = (self.speed_mps / 4.0) * math.tan(steer_rad)
            self.heading_rad = (self.heading_rad + yaw_rate * dt) % (2.0 * math.pi)
        self.north_m += self.speed_mps * math.cos(self.heading_rad) * dt
        self.east_m += self.speed_mps * math.sin(self.heading_rad) * dt
        self.time_s += dt

    def telemetry(self, sequence: int) -> Telemetry:
        vx = self.speed_mps * math.cos(self.heading_rad)
        vz = self.speed_mps * math.sin(self.heading_rad)
        return Telemetry(
            sequence=sequence,
            model_time=self.time_s,
            aircraft="F-16C_50",
            position_m=Vec3(self.north_m, self.elevation_m + 2.0, self.east_m),
            velocity_mps=Vec3(vx, 0.0, vz),
            angular_velocity_rps=Vec3(0.0, 0.0, 0.0),
            heading_rad=self.heading_rad,
            pitch_rad=0.0,
            bank_rad=0.0,
            ias_mps=self.speed_mps,
            tas_mps=self.speed_mps,
            vertical_speed_mps=0.0,
            aoa_rad=0.0,
            mach=self.speed_mps / 340.0,
            agl_m=2.0,
            gear_nose=1.0,
            gear_right=1.0,
            gear_left=1.0,
            engine=EngineState(rpm_pct=68.0, ftit_c=520.0, oil_pct=75.0),
            cockpit=CockpitState(nws_engaged=1.0 if self.nws_engaged else 0.0),
        )


__all__ = [
    "AirfieldSurfaceMap",
    "GroundObstacle",
    "ParkingSpot",
    "SURFACE_MARKER",
    "SURFACE_SCHEMA",
    "TaxiConfig",
    "TaxiExecutor",
    "TaxiGuidance",
    "TaxiRoute",
    "TaxiSimPlant",
    "TaxiWaypoint",
    "decode_rle_grid",
    "encode_rle_grid",
    "latest_airfield_surface",
    "parse_airfield_surface",
    "plan_taxi_route",
]
