"""Create charts from the checked-in experiment summary tables."""
from pathlib import Path
import csv

import matplotlib.pyplot as plt


ROOT = Path(__file__).resolve().parents[1]
RESULTS = ROOT / "results"
CHARTS = RESULTS / "charts"
CHARTS.mkdir(parents=True, exist_ok=True)


def read_rows(name):
    with (RESULTS / name).open(newline="", encoding="utf-8") as handle:
        return list(csv.DictReader(handle))


def read_log(name):
    with (RESULTS / "raw" / "stanley" / name).open(
        newline="", encoding="utf-8-sig"
    ) as handle:
        return list(csv.DictReader(handle))


def read_pure_pursuit_log(name):
    with (RESULTS / name).open(newline="", encoding="utf-8-sig") as handle:
        return list(csv.DictReader(handle))


def save(fig, filename):
    fig.tight_layout()
    fig.savefig(CHARTS / filename, dpi=180, bbox_inches="tight")
    plt.close(fig)


def pure_pursuit():
    rows = read_rows("pure_pursuit_sweep.csv")
    fig, ax = plt.subplots(figsize=(7, 4.5))
    for speed in sorted({int(row["speed_kmh"]) for row in rows}):
        selected = sorted(
            (row for row in rows if int(row["speed_kmh"]) == speed),
            key=lambda row: float(row["lookahead_m"]),
        )
        ax.plot(
            [float(row["lookahead_m"]) for row in selected],
            [float(row["cte_mae_cm"]) for row in selected],
            marker="o", label=f"{speed} km/h",
        )
    ax.set(title="Pure Pursuit centre-CTE MAE by lookahead",
           xlabel="Lookahead distance (m)", ylabel="CTE MAE (cm)")
    ax.grid(True, alpha=0.3)
    ax.legend()
    save(fig, "pure_pursuit_cte_mae.png")


def stanley():
    rows = read_rows("stanley_gain_sweep.csv")
    fig, ax = plt.subplots(figsize=(7, 4.5))
    for speed in sorted({int(row["speed_kmh"]) for row in rows}):
        selected = sorted(
            (row for row in rows if int(row["speed_kmh"]) == speed),
            key=lambda row: float(row["gain"]),
        )
        ax.plot(
            [float(row["gain"]) for row in selected],
            [float(row["cte_mae_first50_cm"]) for row in selected],
            marker="o", label=f"{speed} km/h",
        )
    ax.set(title="Stanley first-50-metre centre-CTE MAE by gain",
           xlabel="Stanley gain k", ylabel="First-50-metre CTE MAE (cm)")
    ax.grid(True, alpha=0.3)
    ax.legend()
    save(fig, "stanley_gain_cte_mae.png")


def comparison():
    rows = read_rows("controller_comparison_first50m.csv")
    fig, ax = plt.subplots(figsize=(7, 4.5))
    for controller in ("Pure Pursuit", "Stanley"):
        selected = sorted(
            (row for row in rows if row["controller"] == controller),
            key=lambda row: int(row["speed_kmh"]),
        )
        ax.plot(
            [int(row["speed_kmh"]) for row in selected],
            [float(row["cte_mae_first50_cm"]) for row in selected],
            marker="o", label=controller,
        )
    ax.set(title="Selected controller configurations: first-50-metre CTE",
           xlabel="Target speed (km/h)", ylabel="CTE MAE (cm)")
    ax.grid(True, alpha=0.3)
    ax.legend()
    save(fig, "controller_comparison_first50m.png")


def offsets():
    rows = read_rows("stanley_offset_recovery.csv")
    fig, ax = plt.subplots(figsize=(7, 4.5))
    for direction in ("negative", "positive"):
        selected = sorted(
            (row for row in rows if row["direction"] == direction),
            key=lambda row: abs(float(row["requested_offset_m"])),
        )
        ax.plot(
            [abs(float(row["requested_offset_m"])) for row in selected],
            [float(row["cte_mae_cm"]) for row in selected],
            marker="o", label=direction.capitalize(),
        )
    ax.set(title="Stanley CTE error across requested spawn offsets",
           xlabel="Requested offset magnitude (m)", ylabel="Full-run CTE MAE (cm)")
    ax.grid(True, alpha=0.3)
    ax.legend()
    save(fig, "stanley_offset_cte_mae.png")


def headings():
    rows = read_rows("stanley_heading_recovery.csv")
    completed = [row for row in rows if row["completed_18s"].lower() == "true"]
    fig, ax = plt.subplots(figsize=(7, 4.5))
    for cap in sorted({float(row["steer_cap"]) for row in completed}):
        selected = sorted(
            (row for row in completed if float(row["steer_cap"]) == cap),
            key=lambda row: abs(float(row["requested_heading_deg"])),
        )
        if selected:
            ax.plot(
                [abs(float(row["requested_heading_deg"])) for row in selected],
                [float(row["max_abs_cte_m"]) for row in selected],
                marker="o", label=f"steer cap {cap:g}",
            )
    ax.set(title="Completed heading-disturbance runs",
           xlabel="Requested heading disturbance (degrees)",
           ylabel="Maximum centre |CTE| (m)")
    ax.grid(True, alpha=0.3)
    ax.legend()
    save(fig, "stanley_heading_max_cte.png")


def softening():
    rows = read_rows("stanley_softening_low_speed.csv")
    fig, ax = plt.subplots(figsize=(7, 4.5))
    for softening in sorted({float(row["softening_mps"]) for row in rows}):
        selected = sorted(
            (row for row in rows if float(row["softening_mps"]) == softening),
            key=lambda row: int(row["speed_kmh"]),
        )
        ax.plot(
            [int(row["speed_kmh"]) for row in selected],
            [float(row["cte_mae_cm"]) for row in selected],
            marker="o", label=f"v0 = {softening:g} m/s",
        )
    ax.set(title="Low-speed Stanley CTE MAE by softening speed",
           xlabel="Target speed (km/h)", ylabel="CTE MAE (cm)")
    ax.grid(True, alpha=0.3)
    ax.legend()
    save(fig, "stanley_low_speed_softening.png")


def stanley_gain_trace():
    configs = [
        ("stanley_K3_30_r3_log.csv", "k = 0.5"),
        ("stanley_K1_30_r1_log.csv", "k = 1.0"),
        ("stanley_K2_30_r2_log.csv", "k = 2.0"),
    ]
    fig, ax = plt.subplots(figsize=(8, 4.5))
    for filename, label in configs:
        rows = read_log(filename)
        ax.plot(
            [float(row["path_s_m"]) for row in rows],
            [100.0 * float(row["cte_m"]) for row in rows],
            label=label,
        )
    ax.set(title="Stanley centre CTE along route at 30 km/h",
           xlabel="Reference-route progress (m)", ylabel="Centre CTE (cm)")
    ax.axhline(0.0, color="black", linewidth=0.8)
    ax.grid(True, alpha=0.3)
    ax.legend()
    save(fig, "stanley_gain_cte_vs_route.png")


def heading_trace():
    configs = [
        ("stanley_K1_30_h30_positive_log.csv", "+30°, cap 0.35"),
        ("stanley_K1_30_h45_positive_log.csv", "+45°, cap 0.35"),
        ("stanley_K1_30_h50_positive_log.csv", "+50°, cap 0.35"),
        ("stanley_K1_30_h55_positive_log.csv", "+55°, cap 0.35"),
        ("stanley_K1_30_cap7_55deg_log.csv", "+55°, cap 0.70"),
    ]
    fig, ax = plt.subplots(figsize=(8, 4.5))
    for filename, label in configs:
        rows = read_log(filename)
        ax.plot(
            [float(row["time_s"]) for row in rows],
            [100.0 * float(row["cte_m"]) for row in rows],
            label=label,
        )
    ax.set(title="Stanley centre CTE after positive heading disturbance",
           xlabel="Simulation time (s)", ylabel="Centre CTE (cm)")
    ax.axhline(0.0, color="black", linewidth=0.8)
    ax.axhline(250.0, color="red", linewidth=0.8, linestyle="--",
               label="2.5 m stop threshold")
    ax.axhline(-250.0, color="red", linewidth=0.8, linestyle="--")
    ax.grid(True, alpha=0.3)
    ax.legend()
    save(fig, "stanley_heading_cte_vs_time.png")


def pure_pursuit_trace():
    fig, ax = plt.subplots(figsize=(8, 4.5))
    for lookahead in (5, 6, 7):
        rows = read_pure_pursuit_log(
            f"pure_pursuit_L{lookahead}_r1_log.csv"
        )
        ax.plot(
            [float(row["path_s_m"]) for row in rows],
            [100.0 * float(row["cte_m"]) for row in rows],
            label=f"Ld = {lookahead} m",
        )
    ax.set(title="Pure Pursuit centre CTE at 25 km/h",
           xlabel="Reference-route progress (m)", ylabel="Centre CTE (cm)")
    ax.axhline(0.0, color="black", linewidth=0.8)
    ax.grid(True, alpha=0.3)
    ax.legend()
    save(fig, "pure_pursuit_cte_vs_route_25kmh.png")


def main():
    pure_pursuit()
    stanley()
    comparison()
    offsets()
    headings()
    softening()
    stanley_gain_trace()
    heading_trace()
    pure_pursuit_trace()
    print(f"Wrote charts to {CHARTS}")


if __name__ == "__main__":
    main()
