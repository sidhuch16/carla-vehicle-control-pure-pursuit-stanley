"""Shared PID, route and error code, copied unchanged from the Pure Pursuit baseline."""
from __future__ import annotations

import hashlib
import math
from dataclasses import dataclass


DT = 0.05                # CARLA simulated seconds, 20 updates per second


KP, KI, KD = 0.20, 0.03, 0.01


DERIVATIVE_TAU = 0.30    # seconds, low-pass filtering of measured-speed derivative


INTEGRAL_LIMIT = 50.0


WARMUP_SECONDS = 1.0


PATH_SPACING_M = 1.0


MAX_ROUTE_M = 170.0


MAX_LOOKAHEAD_M = 9.0


MAX_STEER_COMMAND = 0.35     # CARLA normalized steering, not degrees


MAX_CTE_M = 2.5             # stop this experiment if far off its path


ROUTE_END_BUFFER_M = MAX_LOOKAHEAD_M + 2.0  # same stopping margin in every test


@dataclass(frozen=True)
class PathPoint:
    x: float
    y: float
    yaw_rad: float
    lane_width_m: float
    s_m: float


def clip(value: float, minimum: float, maximum: float) -> float:
    return max(minimum, min(maximum, value))


def wrap_angle(angle_rad: float) -> float:
    return math.atan2(math.sin(angle_rad), math.cos(angle_rad))


class SpeedPID:
    """Original PID-only longitudinal controller, without feedforward."""

    def __init__(self) -> None:
        self.integral = 0.0
        self.previous_speed = None
        self.filtered_derivative = 0.0
        self.p_term = 0.0
        self.i_term = 0.0
        self.d_term = 0.0

    def calculate(self, target_kmh: float, speed_kmh: float) -> float:
        error = target_kmh - speed_kmh
        p = KP * error
        d = 0.0
        if self.previous_speed is not None:
            raw_derivative = -(speed_kmh - self.previous_speed) / DT
            alpha = DT / (DERIVATIVE_TAU + DT)
            self.filtered_derivative += alpha * (
                raw_derivative - self.filtered_derivative
            )
            d = KD * self.filtered_derivative
        self.previous_speed = speed_kmh

        candidate_i = clip(self.integral + error * DT, -INTEGRAL_LIMIT, INTEGRAL_LIMIT)
        candidate_output = p + KI * candidate_i + d
        if (
            -1.0 < candidate_output < 1.0
            or (candidate_output >= 1.0 and error < 0.0)
            or (candidate_output <= -1.0 and error > 0.0)
        ):
            self.integral = candidate_i

        self.p_term = p
        self.i_term = KI * self.integral
        self.d_term = d
        return p + self.i_term + d


def horizontal_speed_kmh(vehicle) -> float:
    v = vehicle.get_velocity()
    return 3.6 * math.hypot(v.x, v.y)


def make_lane_path(road_map, spawn, carla_module, max_route_m: float = MAX_ROUTE_M,
                   allow_junctions: bool = False) -> list[PathPoint]:
    """Build a lane-connected path; optionally continue straight at junctions.

    Crossing a junction does NOT imply traffic rules are observed. Branch choices
    are deterministic (smallest heading change, then stable map identifiers).
    """
    waypoint = road_map.get_waypoint(
        spawn.location, project_to_road=True, lane_type=carla_module.LaneType.Driving
    )
    if waypoint is None or waypoint.is_junction:
        return []

    path = []
    s = 0.0
    for _ in range(round(max_route_m / PATH_SPACING_M) + 1):
        pose = waypoint.transform
        path.append(PathPoint(
            pose.location.x, pose.location.y,
            math.radians(pose.rotation.yaw), waypoint.lane_width, s,
        ))
        following = [w for w in waypoint.next(PATH_SPACING_M)
                     if w.lane_type == carla_module.LaneType.Driving]
        if not following:
            break
        if allow_junctions:
            # Select the straightest lane-connected branch. Sorting gives the
            # same choice every run, independent of CARLA's list ordering.
            following.sort(key=lambda w: (
                abs(wrap_angle(math.radians(w.transform.rotation.yaw)
                               - math.radians(pose.rotation.yaw))),
                w.road_id != waypoint.road_id,
                w.lane_id != waypoint.lane_id,
                w.road_id, w.lane_id,
                round(w.transform.location.x, 4),
                round(w.transform.location.y, 4),
            ))
            next_waypoint = following[0]
        else:
            if len(following) != 1 or following[0].is_junction:
                break
            next_waypoint = following[0]
        next_position = next_waypoint.transform.location
        distance = math.hypot(
            next_position.x - pose.location.x, next_position.y - pose.location.y
        )
        if distance < 0.05 or distance > 4 * PATH_SPACING_M:
            # Avoid path discontinuities if map topology jumps too far.
            break
        s += distance
        waypoint = next_waypoint
    return path


def choose_spawn_and_route(road_map, carla_module, requested: str,
                           minimum_length_m: float, max_route_m: float = MAX_ROUTE_M,
                           allow_junctions: bool = False):
    spawns = road_map.get_spawn_points()
    if not spawns:
        raise RuntimeError("This map has no available spawn points.")

    if requested != "auto":
        selected_index = int(requested)
        if not 0 <= selected_index < len(spawns):
            raise ValueError(f"Spawn index must be between 0 and {len(spawns) - 1}.")
        return selected_index, spawns[selected_index], make_lane_path(
            road_map, spawns[selected_index], carla_module,
            max_route_m=max_route_m, allow_junctions=allow_junctions,
        )

    # The same deterministic selection can be used later for Stanley and MPC.
    # Prefer a clear route long enough for the entire trial; among those,
    # choose a gently curving route so Pure Pursuit has something to steer for.
    options = []
    for index, spawn in enumerate(spawns):
        path = make_lane_path(road_map, spawn, carla_module,
                              max_route_m=max_route_m,
                              allow_junctions=allow_junctions)
        if len(path) < 2:
            continue
        length = path[-1].s_m
        turn = 0.0
        for a, b in zip(path, path[1:]):
            if b.s_m > minimum_length_m:
                break
            turn += abs(wrap_angle(b.yaw_rad - a.yaw_rad))
        options.append((length, turn, index, spawn, path))

    if not options:
        raise RuntimeError("Could not find a non-junction driving lane to follow.")

    suitable = [item for item in options if item[0] >= minimum_length_m]
    if suitable:
        # Modest turns are more useful for a first steering test than a long straight.
        selected = max(suitable, key=lambda v: (v[1], v[0], -v[2]))
    else:
        selected = max(options, key=lambda v: (v[0], -v[2]))
        print("Warning: No uninterrupted lane is long enough for the full test. "
              "It may stop early at a route end.")
    length, _, index, spawn, route = selected
    print(f"Selected spawn index {index}; reference path length {length:.1f} m")
    return index, spawn, route


def nearest_index(path: list[PathPoint], x: float, y: float,
                  previous_index: int) -> int:
    """Search locally so a looped road doesn't cause an unexpected path jump."""
    lo = max(0, previous_index - 5)
    hi = min(len(path), previous_index + 35)
    return min(range(lo, hi), key=lambda i: (
        (path[i].x - x) ** 2 + (path[i].y - y) ** 2
    ))


def tracking_errors(path_point: PathPoint, x: float, y: float,
                    yaw_rad: float) -> tuple[float, float]:
    """Positive cross-track error is to the right of the path center."""
    dx, dy = x - path_point.x, y - path_point.y
    cte = -math.sin(path_point.yaw_rad) * dx + math.cos(path_point.yaw_rad) * dy
    heading_error_rad = wrap_angle(path_point.yaw_rad - yaw_rad)
    return cte, heading_error_rad


def wheel_geometry(vehicle):
    """Use CARLA physics values when plausible; otherwise use documented estimates."""
    wheelbase = 2.85
    rear_offset = wheelbase / 2.0
    max_angle = math.radians(70.0)
    try:
        wheels = vehicle.get_physics_control().wheels
        front = [w for w in wheels if w.max_steer_angle > 1.0]
        rear = [w for w in wheels if w.max_steer_angle <= 1.0]
        if len(front) == 2 and len(rear) == 2:
            front_x = sum(w.position.x for w in front) / 2.0
            rear_x = sum(w.position.x for w in rear) / 2.0
            measured_wheelbase = abs(front_x - rear_x)
            if 2.0 <= measured_wheelbase <= 4.0:
                wheelbase = measured_wheelbase
                if 0.2 < -rear_x < 2.5:
                    rear_offset = -rear_x
        if front:
            degrees = sum(w.max_steer_angle for w in front) / len(front)
            if 15.0 <= degrees <= 85.0:
                max_angle = math.radians(degrees)
    except (AttributeError, RuntimeError):
        pass
    return wheelbase, rear_offset, max_angle


def route_fingerprint(path: list[PathPoint]) -> str:
    """Small checksum to confirm that different runs use the same map path."""
    data = "|".join(f"{p.x:.3f},{p.y:.3f}" for p in path)
    return hashlib.sha256(data.encode("ascii")).hexdigest()[:12]


def lane_mae_until(rows: list[dict], cutoff_m: float) -> float | None:
    """Sample-based lane MAE over a completed common route-distance window."""
    if not rows or max(r["path_s_m"] for r in rows) < cutoff_m:
        return None
    selected = [abs(r["cte_m"]) for r in rows if r["path_s_m"] <= cutoff_m]
    return sum(selected) / len(selected) if selected else None
