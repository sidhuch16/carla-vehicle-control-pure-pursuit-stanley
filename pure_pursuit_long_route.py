"""CARLA 0.9.16 | Longitudinal PID + Pure Pursuit steering.

Longer-route lookahead experiments, built from my original Pure Pursuit baseline.

  python pure_pursuit_long_route.py --speed 25 --spawn 4 --duration 18 --route-length 200 --allow-junctions --lookahead 5 --tag L5_r1
  python pure_pursuit_long_route.py --speed 25 --spawn 4 --duration 18 --route-length 200 --allow-junctions --lookahead 6 --tag L6_r1
  python pure_pursuit_long_route.py --speed 25 --spawn 4 --duration 18 --route-length 200 --allow-junctions --lookahead 7 --tag L7_r1

The speed PID uses the same gains, filtered derivative, and anti-windup as
my longitudinal baseline. Pure Pursuit is responsible ONLY for steering.

CARLA's HD map provides the reference lane center. Optional --allow-junctions
extends the route by selecting the straightest lane-connected successor at a
branch. This is a deterministic mapping heuristic, NOT traffic-light handling,
obstacle avoidance, or a general route planner. Test with an empty CARLA world.
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import math
import re
import threading
import time
from dataclasses import dataclass
from pathlib import Path

# ---- Shared PID settings from the previous CARLA speed-control project ----
DT = 0.05                # CARLA simulated seconds, 20 updates per second
KP, KI, KD = 0.20, 0.03, 0.01
DERIVATIVE_TAU = 0.30    # seconds, low-pass filtering of measured-speed derivative
INTEGRAL_LIMIT = 50.0
WARMUP_SECONDS = 1.0

# ---- Pure Pursuit setup --------------------------------------------------
PATH_SPACING_M = 1.0
MAX_ROUTE_M = 170.0
LOOKAHEAD_BASE_M = 4.5
LOOKAHEAD_SPEED_GAIN = 0.45  # added meters per m/s
MAX_LOOKAHEAD_M = 9.0
MAX_STEER_COMMAND = 0.35     # CARLA normalized steering, not degrees
MAX_CTE_M = 2.5             # stop this experiment if far off its path
ROUTE_END_BUFFER_M = MAX_LOOKAHEAD_M + 2.0  # same stopping margin in every test

CSV_COLUMNS = [
    "time_s", "spawn_index", "target_speed_kmh", "speed_kmh", "speed_error_kmh",
    "cte_m", "heading_error_deg", "lookahead_m", "target_bearing_deg",
    "front_wheel_angle_deg", "steer", "throttle", "brake",
    "p_term", "i_term", "d_term", "vehicle_x", "vehicle_y", "vehicle_yaw_deg",
    "path_s_m", "collision_detected",
]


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


def pure_pursuit_steering(path: list[PathPoint], nearest: int,
                          rear_x: float, rear_y: float, yaw_rad: float,
                          speed_mps: float, wheelbase_m: float,
                          max_wheel_steer_rad: float,
                          fixed_lookahead_m: float | None = None):
    """Find a lookahead point, then use bicycle-model geometry for steering.

    CARLA's VehicleControl.steer is normalized [-1,1], so divide the
    geometric front-wheel angle by the vehicle's maximum front-wheel angle.
    """
    lookahead = (fixed_lookahead_m if fixed_lookahead_m is not None else clip(
        LOOKAHEAD_BASE_M + LOOKAHEAD_SPEED_GAIN * speed_mps,
        LOOKAHEAD_BASE_M, MAX_LOOKAHEAD_M,
    ))
    target_s = path[nearest].s_m + lookahead
    target_index = nearest
    while target_index < len(path) - 1 and path[target_index].s_m < target_s:
        target_index += 1
    point = path[target_index]

    dx, dy = point.x - rear_x, point.y - rear_y
    distance = max(0.5, math.hypot(dx, dy))
    bearing = wrap_angle(math.atan2(dy, dx) - yaw_rad)
    curvature = 2.0 * math.sin(bearing) / distance
    wheel_angle = math.atan(wheelbase_m * curvature)
    normalized_steer = clip(
        wheel_angle / max_wheel_steer_rad, -MAX_STEER_COMMAND, MAX_STEER_COMMAND,
    )
    return normalized_steer, lookahead, bearing, wheel_angle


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


def save_metrics(rows: list[dict], path: Path, stop_reason: str,
                 chosen_spawn: int, requested_duration: float,
                 target_speed: float, lookahead_setting: float | None,
                 path_points: list[PathPoint], allow_junctions: bool):
    if not rows:
        print("No measurements were recorded.")
        return
    n = len(rows)
    speed_errors = [abs(row["speed_error_kmh"]) for row in rows]
    lateral_errors = [abs(row["cte_m"]) for row in rows]
    head_errors = [abs(row["heading_error_deg"]) for row in rows]
    steering_change = sum(
        abs(rows[i]["steer"] - rows[i - 1]["steer"])
        for i in range(1, n)
    )
    summary = {
        "controller": "pure_pursuit",
        "speed_controller": "PID",
        "spawn_index": chosen_spawn,
        "target_speed_kmh": target_speed,
        "lookahead_setting_m": lookahead_setting if lookahead_setting is not None else "adaptive",
        "junctions_allowed": int(allow_junctions),
        "route_id": route_fingerprint(path_points),
        "reference_route_length_m": round(path_points[-1].s_m, 3),
        "route_progress_m": round(max(r["path_s_m"] for r in rows), 3),
        "cte_mae_first_35m_m": lane_mae_until(rows, 35.0),
        "cte_mae_first_50m_m": lane_mae_until(rows, 50.0),
        "requested_duration_s": requested_duration,
        "recorded_samples": n,
        "recorded_duration_s": round(n * DT, 3),
        "stop_reason": stop_reason,
        "collision": int(any(row["collision_detected"] for row in rows)),
        "speed_mae_kmh": sum(speed_errors) / n,
        "cte_mae_m": sum(lateral_errors) / n,
        "cte_rmse_m": math.sqrt(sum(v*v for v in lateral_errors) / n),
        "speed_rmse_kmh": math.sqrt(sum(v*v for v in speed_errors) / n),
        "speed_iae_kmh_s": DT * sum(speed_errors),
        "cte_iae_m_s": DT * sum(lateral_errors),
        "max_abs_cte_m": max(lateral_errors),
        "heading_mae_deg": sum(head_errors) / n,
        "peak_abs_steer": max(abs(row["steer"]) for row in rows),
        "steering_total_variation": steering_change,
    }
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=summary.keys())
        writer.writeheader()
        writer.writerow(summary)

    print("\nPURE PURSUIT + SPEED PID RESULTS")
    print(f"Stop reason:              {stop_reason}")
    print(f"Samples:                  {n} (simulated {n * DT:.2f} s)")
    print(f"Mean absolute speed error: {summary['speed_mae_kmh']:.3f} km/h")
    print(f"Mean absolute lane error:  {summary['cte_mae_m']:.3f} m")
    print(f"First 35 m lane MAE:     {summary['cte_mae_first_35m_m']} m")
    print(f"First 50 m lane MAE:     {summary['cte_mae_first_50m_m']} m")
    print(f"Reference route length:  {summary['reference_route_length_m']:.1f} m")
    print(f"Route ID (compare runs): {summary['route_id']}")
    print(f"Largest lane error:       {summary['max_abs_cte_m']:.3f} m")
    print(f"Mean heading error:       {summary['heading_mae_deg']:.2f} deg")
    print(f"Peak normalized steering: {summary['peak_abs_steer']:.3f}")
    print(f"Metrics saved to:         {path}")


def run():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--speed", type=float, default=12.0,
                        help="Constant speed target in km/h (default: 12)")
    parser.add_argument("--duration", type=float, default=12.0,
                        help="Simulated seconds (default: 12)")
    parser.add_argument("--spawn", default="auto",
                        help="'auto' for a usable route, or a CARLA spawn index")
    parser.add_argument("--lookahead", type=float, default=None,
                        help="Fixed Pure Pursuit lookahead in meters, e.g. 5, 6 or 7; "
                             "omit to keep the original speed-dependent setting")
    parser.add_argument("--route-length", type=float, default=MAX_ROUTE_M,
                        help="Requested reference-route sampling length in meters")
    parser.add_argument("--allow-junctions", action="store_true",
                        help="Extend path through junctions by choosing the straightest connected lane; "
                             "does NOT obey traffic lights or avoid obstacles")
    parser.add_argument("--tag", default="",
                        help="File suffix such as L5_r1; separate each experiment")
    parser.add_argument("--no-realtime", action="store_true",
                        help="Skip optional wall-clock sleep")
    args = parser.parse_args()
    if args.speed <= 0 or args.duration <= 0:
        parser.error("--speed and --duration must be positive")
    if args.lookahead is not None and not 2 <= args.lookahead <= 15:
        parser.error("--lookahead must be between 2 and 15 meters")
    if not 30 <= args.route_length <= 1000:
        parser.error("--route-length must be between 30 and 1000 meters")
    if args.tag and not re.fullmatch(r"[A-Za-z0-9_-]+", args.tag):
        parser.error("--tag must contain only letters, digits, _ or -")

    # Import here so we can test the pure Python control math without CARLA.
    try:
        import carla
    except ImportError as exc:
        raise SystemExit("CARLA Python API not found. Activate your carla-env.") from exc

    client = carla.Client("localhost", 2000)
    client.set_timeout(10.0)
    world = client.get_world()
    original_settings = world.get_settings()
    road_map = world.get_map()
    output_dir = Path(__file__).resolve().parent / "results"
    output_dir.mkdir(exist_ok=True)
    prefix = f"pure_pursuit_{args.tag}_" if args.tag else "pure_pursuit_"
    log_path = output_dir / f"{prefix}log.csv"
    metrics_path = output_dir / f"{prefix}metrics.csv"
    route_path = output_dir / f"{prefix}reference_route.csv"
    if any(path.exists() for path in (log_path, metrics_path, route_path)):
        parser.error(f"results for tag {args.tag or 'default'} already exist; choose another tag")

    vehicle = None
    sensor = None
    file_handle = None
    collision_event = threading.Event()
    collision_info = {}
    rows = []
    reason = "Completed requested duration"

    try:
        settings = world.get_settings()
        settings.synchronous_mode = True
        settings.fixed_delta_seconds = DT
        world.apply_settings(settings)

        required_length = (args.speed / 3.6) * args.duration + 15.0
        spawn_index, spawn, path = choose_spawn_and_route(
            road_map, carla, args.spawn, required_length,
            max_route_m=args.route_length, allow_junctions=args.allow_junctions,
        )
        if len(path) < 2 or path[-1].s_m < 12.0:
            raise RuntimeError("Selected spawn point has no usable lane reference path.")
        print(f"Reference route: {path[-1].s_m:.1f} m; route ID {route_fingerprint(path)}")
        if path[-1].s_m < required_length:
            print("Warning: Route is shorter than estimated distance needed. "
                  "Experiment may stop before the requested duration.")
        if args.allow_junctions:
            print("CAUTION: Junction route is map-only. There is no traffic-light "
                  "handling or obstacle avoidance. Use an empty CARLA scene.")

        with route_path.open("w", newline="", encoding="utf-8") as handle:
            route_writer = csv.writer(handle)
            route_writer.writerow(["s_m", "x", "y", "yaw_deg", "lane_width_m"])
            for point in path:
                route_writer.writerow([
                    point.s_m, point.x, point.y,
                    math.degrees(point.yaw_rad), point.lane_width_m,
                ])

        bp = world.get_blueprint_library().find("vehicle.tesla.model3")
        vehicle = world.try_spawn_actor(bp, spawn)
        if vehicle is None:
            raise RuntimeError(f"Spawn point {spawn_index} is occupied. Try --spawn N.")
        vehicle.set_autopilot(False)
        wheelbase, rear_offset, max_wheel_angle = wheel_geometry(vehicle)
        print(f"Vehicle geometry: wheelbase ≈ {wheelbase:.2f} m; "
              f"front-wheel limit ≈ {math.degrees(max_wheel_angle):.1f} deg")
        print(f"Target speed: {args.speed:g} km/h | Duration: {args.duration:g} s")
        print("Pure Pursuit lookahead: " +
              (f"fixed {args.lookahead:g} m" if args.lookahead is not None
               else "original speed-dependent lookahead"))

        vehicle.apply_control(carla.VehicleControl(throttle=0.0, brake=1.0))
        for _ in range(round(WARMUP_SECONDS / DT)):
            world.tick()

        sensor_bp = world.get_blueprint_library().find("sensor.other.collision")
        sensor = world.spawn_actor(sensor_bp, carla.Transform(), attach_to=vehicle)

        def on_collision(event):
            if not collision_event.is_set():
                collision_info["other_type"] = event.other_actor.type_id
                collision_event.set()

        sensor.listen(on_collision)
        pid = SpeedPID()
        spectator = world.get_spectator()
        previous_nearest = 0
        chosen_spawn = spawn_index
        file_handle = log_path.open("w", newline="", encoding="utf-8")
        writer = csv.DictWriter(file_handle, fieldnames=CSV_COLUMNS)
        writer.writeheader()

        for step in range(round(args.duration / DT)):
            start = time.perf_counter()
            t = round(step * DT, 6)
            pose = vehicle.get_transform()
            center = pose.location
            yaw = math.radians(pose.rotation.yaw)
            speed = horizontal_speed_kmh(vehicle)
            speed_error = args.speed - speed

            # Geometric Pure Pursuit uses an approximate rear-axle reference.
            rear_x = center.x - rear_offset * math.cos(yaw)
            rear_y = center.y - rear_offset * math.sin(yaw)
            rear_nearest = nearest_index(path, rear_x, rear_y, previous_nearest)
            previous_nearest = rear_nearest

            center_nearest = nearest_index(path, center.x, center.y, rear_nearest)
            cte, heading_error = tracking_errors(
                path[center_nearest], center.x, center.y, yaw,
            )

            route_end_buffer = max(ROUTE_END_BUFFER_M, (args.lookahead or 0.0) + 2.0)
            if path[-1].s_m - path[rear_nearest].s_m < route_end_buffer:
                reason = "Approaching reference-route end / junction"
                break
            if abs(cte) > MAX_CTE_M:
                reason = f"Cross-track error exceeded {MAX_CTE_M:g} m"
                break
            if collision_event.is_set():
                reason = f"Collision with {collision_info.get('other_type', 'unknown')}"
                break

            steer, lookahead, bearing, wheel_angle = pure_pursuit_steering(
                path, rear_nearest, rear_x, rear_y, yaw,
                speed / 3.6, wheelbase, max_wheel_angle,
                fixed_lookahead_m=args.lookahead,
            )
            longitudinal_output = pid.calculate(args.speed, speed)
            throttle = clip(longitudinal_output, 0.0, 1.0)
            brake = clip(-longitudinal_output, 0.0, 1.0)

            record = {
                "time_s": t, "spawn_index": chosen_spawn,
                "target_speed_kmh": args.speed, "speed_kmh": speed,
                "speed_error_kmh": speed_error,
                "cte_m": cte, "heading_error_deg": math.degrees(heading_error),
                "lookahead_m": lookahead, "target_bearing_deg": math.degrees(bearing),
                "front_wheel_angle_deg": math.degrees(wheel_angle),
                "steer": steer, "throttle": throttle, "brake": brake,
                "p_term": pid.p_term, "i_term": pid.i_term, "d_term": pid.d_term,
                "vehicle_x": center.x, "vehicle_y": center.y,
                "vehicle_yaw_deg": pose.rotation.yaw,
                "path_s_m": path[rear_nearest].s_m,
                "collision_detected": 0,
            }

            vehicle.apply_control(carla.VehicleControl(
                throttle=throttle, brake=brake, steer=steer,
            ))
            world.tick()
            if collision_event.is_set():
                reason = f"Collision with {collision_info.get('other_type', 'unknown')}"
                record["collision_detected"] = 1
            rows.append(record)
            writer.writerow(record)
            if step % 10 == 0:
                file_handle.flush()
                print(f"t={t:5.1f}s | speed={speed:5.2f}/{args.speed:g} km/h "
                      f"| CTE={cte:+.3f} m | heading={math.degrees(heading_error):+.1f}° "
                      f"| steer={steer:+.3f} | throttle={throttle:.2f} | brake={brake:.2f}")

            spectator_pose = vehicle.get_transform()
            chase_position = spectator_pose.transform(carla.Location(x=-8.0, z=4.0))
            spectator.set_transform(carla.Transform(
                chase_position, carla.Rotation(
                    pitch=-15.0, yaw=spectator_pose.rotation.yaw,
                ),
            ))

            if collision_event.is_set():
                break
            if not args.no_realtime:
                elapsed = time.perf_counter() - start
                time.sleep(max(0.0, DT - elapsed))

    except KeyboardInterrupt:
        reason = "Stopped by user"
    finally:
        if file_handle is not None:
            file_handle.flush()
            file_handle.close()
        if vehicle is not None:
            try:
                vehicle.apply_control(carla.VehicleControl(throttle=0.0, brake=1.0))
                world.tick()
            except RuntimeError:
                pass
        if sensor is not None:
            sensor.stop()
            sensor.destroy()
        if vehicle is not None:
            vehicle.destroy()
        world.apply_settings(original_settings)
        if rows:
            save_metrics(rows, metrics_path, reason, chosen_spawn, args.duration,
                         args.speed, args.lookahead, path, args.allow_junctions)
            print(f"Raw log saved to: {log_path}")
            print(f"Reference route saved to: {route_path}")


if __name__ == "__main__":
    run()
