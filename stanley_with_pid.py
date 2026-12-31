"""CARLA 0.9.16 | Longitudinal PID + Stanley steering.


  python stanley_with_pid.py --speed 20 --spawn 4 --duration 18 --route-length 200 --allow-junctions --gain 1.0 --tag K1_20_r1
                         
"""
from __future__ import annotations

import argparse
import csv
import math
import re
import threading
import time
from pathlib import Path

import common as base

SOFTENING_MPS = 1.0  # stops the CTE term blowing up near zero speed


def stanley_steering(front_cte_m, heading_error_rad, speed_mps, gain,
                     max_wheel_steer_rad, softening=SOFTENING_MPS):
    """CARLA signs: positive CTE = right of path, positive steer = turn right."""
    wheel_angle = base.wrap_angle(
        heading_error_rad - math.atan2(gain * front_cte_m, speed_mps + softening))
    steer = base.clip(wheel_angle / max_wheel_steer_rad,
                      -base.MAX_STEER_COMMAND, base.MAX_STEER_COMMAND)
    return steer, wheel_angle


def summarize(rows, args, route, stop_reason):
    n = len(rows)
    speed = [abs(r["speed_error_kmh"]) for r in rows]
    cte = [abs(r["cte_m"]) for r in rows]
    front = [abs(r["front_cte_m"]) for r in rows]
    heading = [abs(r["heading_error_deg"]) for r in rows]
    rms = lambda v: math.sqrt(sum(x * x for x in v) / n)
    return {
        "controller": "stanley", "speed_controller": "PID",
        "spawn_index": int(args.spawn), "target_speed_kmh": args.speed,
        "start_offset_m":args.start_offset_m,
        "heading_offset_deg":args.heading_offset_deg,
        "stanley_gain": args.gain, "softening_mps": SOFTENING_MPS,
        "junctions_allowed": int(args.allow_junctions),
        "route_id": base.route_fingerprint(route),
        "reference_route_length_m": round(route[-1].s_m, 3),
        "route_progress_m": round(max(r["path_s_m"] for r in rows), 3),
        "cte_mae_first_35m_m": base.lane_mae_until(rows, 35.0),
        "cte_mae_first_50m_m": base.lane_mae_until(rows, 50.0),
        "requested_duration_s": args.duration, "recorded_samples": n,
        "recorded_duration_s": round(n * base.DT, 3), "stop_reason": stop_reason,
        "collision": int(any(r["collision_detected"] for r in rows)),
        "speed_mae_kmh": sum(speed) / n, "speed_rmse_kmh": rms(speed),
        "speed_iae_kmh_s": base.DT * sum(speed),
        "cte_mae_m": sum(cte) / n, "cte_rmse_m": rms(cte),
        "cte_iae_m_s": base.DT * sum(cte), "max_abs_cte_m": max(cte),
        "front_cte_mae_m": sum(front) / n,
        "heading_mae_deg": sum(heading) / n, "max_abs_heading_deg": max(heading),
        "peak_abs_steer": max(abs(r["steer"]) for r in rows),
        "steering_total_variation": sum(
            abs(rows[i]["steer"] - rows[i - 1]["steer"]) for i in range(1, n)),
    }


def write_csv(path, rows):
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)


def run():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--speed", type=float, default=20.0, help="km/h")
    p.add_argument("--duration", type=float, default=18.0, help="simulated seconds")
    p.add_argument("--spawn", type=int, default=4)
    p.add_argument("--route-length", type=float, default=200.0, help="metres")
    p.add_argument("--allow-junctions", action="store_true")
    p.add_argument("--gain", type=float, default=1.0, help="Stanley CTE gain k")
    p.add_argument("--tag", required=True, help="unique run name, e.g. K1_20_r1")
    p.add_argument("--no-realtime", action="store_true")
    p.add_argument("--start-offset-m",type=float,default=0.0,help="initial lateral offset from the path; positive is right; negative is left")
    p.add_argument("--heading-offset-deg",type=float,default=0.0)
    args = p.parse_args()
    if args.speed <= 0 or args.duration <= 0 or args.gain <= 0:
        p.error("--speed, --duration and --gain must be positive")
    if not re.fullmatch(r"[A-Za-z0-9_-]+", args.tag):
        p.error("--tag must contain only letters, digits, _ or -")

    out = Path(__file__).resolve().parent / "results"
    out.mkdir(exist_ok=True)
    paths = {k: out / f"stanley_{args.tag}_{k}.csv"
             for k in ("log", "metrics", "reference_route")}
    if paths["log"].exists():
        p.error(f"results for tag {args.tag} already exist; choose a new tag")

    import carla

    client = carla.Client("localhost", 2000)
    client.set_timeout(10.0)
    world = client.get_world()
    original = world.get_settings()
    vehicle = sensor = None
    collision = threading.Event()
    rows, route = [], []
    reason = "Completed requested duration"

    try:
        settings = world.get_settings()
        settings.synchronous_mode = True
        settings.fixed_delta_seconds = base.DT
        world.apply_settings(settings)

        _, spawn, route = base.choose_spawn_and_route(
            world.get_map(), carla, str(args.spawn), 0.0,
            max_route_m=args.route_length, allow_junctions=args.allow_junctions)
        if len(route) < 2 or route[-1].s_m < 12.0:
            raise RuntimeError("Selected spawn point has no usable reference path.")
        print(f"Reference route: {route[-1].s_m:.1f} m; "
              f"route ID {base.route_fingerprint(route)}")
        write_csv(paths["reference_route"], [{
            "s_m": q.s_m, "x": q.x, "y": q.y,
            "yaw_deg": math.degrees(q.yaw_rad), "lane_width_m": q.lane_width_m,
        } for q in route])

        bp = world.get_blueprint_library().find("vehicle.tesla.model3")
        psi = route[0].yaw_rad
        offset = args.start_offset_m 

        offset_spawn = carla.Transform(
            carla.Location(x=spawn.location.x - offset * math.sin(psi),
                           y=spawn.location.y + offset * math.cos(psi),
                           z=spawn.location.z,),carla.Rotation(pitch=spawn.rotation.pitch,
                                                               yaw=math.degrees(psi) + args.heading_offset_deg,
                                                               roll=spawn.rotation.roll,)
        )
        vehicle = world.try_spawn_actor(bp, offset_spawn)
        if vehicle is None:
            raise RuntimeError(f"Spawn point {args.spawn} is occupied.")
        vehicle.set_autopilot(False)
        wheelbase, rear_offset, max_angle = base.wheel_geometry(vehicle)
        front_offset = wheelbase - rear_offset

        vehicle.apply_control(carla.VehicleControl(throttle=0.0, brake=1.0))
        for _ in range(round(base.WARMUP_SECONDS / base.DT)):
            world.tick()

        sensor = world.spawn_actor(
            world.get_blueprint_library().find("sensor.other.collision"),
            carla.Transform(), attach_to=vehicle)
        sensor.listen(lambda event: collision.set())
        pid = base.SpeedPID()
        spectator = world.get_spectator()
        previous = 0

        for step in range(round(args.duration / base.DT)):
            started = time.perf_counter()
            pose = vehicle.get_transform()
            x, y = pose.location.x, pose.location.y
            yaw = math.radians(pose.rotation.yaw)
            cos, sin = math.cos(yaw), math.sin(yaw)
            speed = base.horizontal_speed_kmh(vehicle)

            # Rear axle: route progress and end-of-route check, as in Pure Pursuit.
            rear = base.nearest_index(
                route, x - rear_offset * cos, y - rear_offset * sin, previous)
            previous = rear
            # Vehicle centre: the CTE and heading error used for comparison.
            centre = base.nearest_index(route, x, y, rear)
            cte, heading = base.tracking_errors(route[centre], x, y, yaw)
            # Front axle: what Stanley actually steers with.
            fx, fy = x + front_offset * cos, y + front_offset * sin
            front = base.nearest_index(route, fx, fy, rear)
            front_cte, front_heading = base.tracking_errors(route[front], fx, fy, yaw)

            if route[-1].s_m - route[rear].s_m < base.ROUTE_END_BUFFER_M:
                reason = "Approaching reference-route end / junction"
                break
            if abs(cte) > base.MAX_CTE_M:
                reason = f"Cross-track error exceeded {base.MAX_CTE_M:g} m"
                break
            if collision.is_set():
                reason = "Collision"
                break

            steer, wheel_angle = stanley_steering(
                front_cte, front_heading, speed / 3.6, args.gain, max_angle)
            u = pid.calculate(args.speed, speed)
            throttle, brake = base.clip(u, 0.0, 1.0), base.clip(-u, 0.0, 1.0)
            vehicle.apply_control(carla.VehicleControl(
                throttle=throttle, brake=brake, steer=steer))
            world.tick()

            rows.append({
                "time_s": round(step * base.DT, 6), "spawn_index": args.spawn,
                "target_speed_kmh": args.speed, "speed_kmh": speed,
                "speed_error_kmh": args.speed - speed,
                "cte_m": cte, "heading_error_deg": math.degrees(heading),
                "front_cte_m": front_cte,
                "front_heading_error_deg": math.degrees(front_heading),
                "front_wheel_angle_deg": math.degrees(wheel_angle),
                "steer": steer, "throttle": throttle, "brake": brake,
                "p_term": pid.p_term, "i_term": pid.i_term, "d_term": pid.d_term,
                "vehicle_x": x, "vehicle_y": y,
                "vehicle_yaw_deg": pose.rotation.yaw,
                "path_s_m": route[rear].s_m,
                "collision_detected": int(collision.is_set()),
            })
            if step % 10 == 0:
                print(f"t={step * base.DT:5.1f}s | speed={speed:5.2f} km/h | "
                      f"CTE={cte:+.3f} m | front CTE={front_cte:+.3f} m | "
                      f"steer={steer:+.3f}")

            now = vehicle.get_transform()
            spectator.set_transform(carla.Transform(
                now.transform(carla.Location(x=-8.0, z=4.0)),
                carla.Rotation(pitch=-15.0, yaw=now.rotation.yaw)))
            if collision.is_set():
                reason = "Collision"
                break
            if not args.no_realtime:
                time.sleep(max(0.0, base.DT - (time.perf_counter() - started)))

    except KeyboardInterrupt:
        reason = "Stopped by user"
    finally:
        if sensor is not None:
            sensor.stop()
            sensor.destroy()
        if vehicle is not None:
            vehicle.destroy()
        world.apply_settings(original)
        if rows:
            write_csv(paths["log"], rows)
            summary = summarize(rows, args, route, reason)
            write_csv(paths["metrics"], [summary])
            for key, value in summary.items():
                print(f"{key:26s} {value}")
            print(f"Saved to {out}")


if __name__ == "__main__":
    run()
