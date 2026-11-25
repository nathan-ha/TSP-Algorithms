import os
import random
import time
from datetime import timedelta
import libsumo as traci
import warnings
import xml.etree.ElementTree as ET
import matplotlib.pyplot as plt
import pandas as pd
import numpy as np
import shutil
import gzip
import math
from logic_no_tsp import BaselineLogic
from logic_communication_tsp import CommunicationTSP
from logic_queue_tsp import QueueTSP
from logic_cloud_tsp import CloudTSP

# Use a previous simulation run to re-generate plots
# This does not regenerate trajectories, so save those before setting this to true.
LOAD_FROM_PREV_DATA = False

NUM_MONTE_CARLO = 10
CONGESTION_LEVELS = [0.5, 1.0, 1.5, 2.0, 3.0, 4.0]  # Traffic demand scaling factors
BASE_SUMO_CFG = "sumo/osm.sumocfg"
TARGET_TLS = "GS_cluster_5910933593_9013582988"
TARGET_TLS_NAME = "University Ave. & Iowa Ave."

# Distance that we consider a bus as "approaching" a light
BUS_APPROACH_DISTANCE = 300.0

AVG_BUS_PASSENGERS = 7.5
AVG_CAR_PASSENGERS = 1.5

STRATEGIES = {
    "No_TSP": {
        "label": "Baseline (No TSP)",
        "factory": lambda: BaselineLogic(target_tls=TARGET_TLS),
    },
    "Comm_TSP": {
        "label": "Communication-Based TSP",
        "factory": lambda: CommunicationTSP(target_tls=TARGET_TLS),
    },
    "Queue_TSP": {
        "label": "Queue-Based TSP",
        "factory": lambda: QueueTSP(target_tls=TARGET_TLS),
    },
    "Cloud_TSP": {
        "label": "Cloud-Based TSP",
        "factory": lambda: CloudTSP(target_tls=TARGET_TLS),
    },
}

STRATEGY_COLORS = {
    "No_TSP": "#e74c3c",  # Red
    "Comm_TSP": "#3498db",  # Blue
    "Queue_TSP": "#2ecc71",  # Green
    "Cloud_TSP": "#9b59b6",  # Purple
}


def create_bus_invariant_sumocfg(base_cfg, scale):
    """Creates a temporary .sumocfg where bus vTypes have scale=1/scale so bus count stays 1.0x.
        We need this because the scale parameter affects bus traffic as well.
    """
    if scale == 1.0:
        return base_cfg, []

    cfg_dir = os.path.dirname(os.path.abspath(base_cfg))
    cfg_tree = ET.parse(base_cfg)
    cfg_root = cfg_tree.getroot()
    input_elem = cfg_root.find("input")

    temp_files = []
    bus_scale_str = repr(1.0 / scale)

    for tag_name in ("route-files", "additional-files"):
        tag = input_elem.find(tag_name) if input_elem is not None else None
        if tag is None or not tag.get("value"):
            continue

        updated_entries = []
        for entry in [f.strip() for f in tag.get("value").split(",")]:
            full_path = os.path.join(cfg_dir, entry)
            if not os.path.exists(full_path):
                updated_entries.append(entry)
                continue

            # Support both .xml and .xml.gz files
            open_fn = gzip.open if entry.endswith(".gz") else open
            with open_fn(full_path, "rb") as f:
                xml_tree = ET.parse(f)
            xml_root = xml_tree.getroot()

            modified = False
            for vtype in xml_root.findall(".//vType"):
                vid = vtype.get("id", "").lower()
                vclass = vtype.get("vClass", "").lower()
                if "bus" in vid or vclass == "bus":
                    vtype.set("scale", bus_scale_str)
                    modified = True

            if modified:
                clean_stem = entry.replace(".gz", "").replace(".xml", "")
                tmp_xml_name = f"_tmp_{clean_stem}_s{scale}.xml"
                tmp_xml_path = os.path.join(cfg_dir, tmp_xml_name)
                xml_tree.write(tmp_xml_path, encoding="utf-8", xml_declaration=True)
                temp_files.append(tmp_xml_path)
                updated_entries.append(tmp_xml_name)
            else:
                updated_entries.append(entry)

        tag.set("value", ",".join(updated_entries))

    tmp_cfg_path = os.path.join(cfg_dir, f"_tmp_osm_s{scale}.sumocfg")
    cfg_tree.write(tmp_cfg_path, encoding="utf-8", xml_declaration=True)
    temp_files.append(tmp_cfg_path)

    return tmp_cfg_path, temp_files


def get_tls_incoming_edges(traci_inst, tls_id):
    """Find all incoming edge IDs controlled by the target traffic light."""
    controlled_lanes = traci_inst.trafficlight.getControlledLanes(tls_id)
    incoming_edges = set()
    for lane in controlled_lanes:
        if not lane.startswith(":"):
            # Lanes have format "edgeID_X", so cut out X
            edge_id = lane.rsplit("_", 1)[0] if "_" in lane else lane
            incoming_edges.add(edge_id)
    return incoming_edges


def load_results_from_csv(
    csv_path=os.path.join("results", "tsp_monte_carlo_results.csv"),
):
    """Loads Monte Carlo results from CSV"""
    if not os.path.exists(csv_path):
        raise FileNotFoundError(f"Results CSV not found: {csv_path}")

    df = pd.read_csv(csv_path)

    return df


def _step_emission_mg(traci_inst, vid, getter_name, step_length):
    """Converts mg/s to mg."""
    val = getattr(traci_inst.vehicle, getter_name)(vid)
    if val is None or val < -1e9:
        return 0.0
    return float(val) * step_length


def run_monte_carlo_experiments():
    results = []
    trajectories = []
    random.seed(42)
    runs = 1

    for scale in CONGESTION_LEVELS:
        cfg_to_use, temp_cfg_files = create_bus_invariant_sumocfg(BASE_SUMO_CFG, scale)
        for seed_idx in range(NUM_MONTE_CARLO):
            random_seed = random.randint(0, 999999)

            for key, strat in STRATEGIES.items():
                print("*" * 20)
                print(
                    f"Traffic Load {scale}x | Seed {random_seed} | Executing Strategy: {strat['label']}({seed_idx+1}/{NUM_MONTE_CARLO})..."
                )
                print(
                    f"Round #{runs} out of {len(CONGESTION_LEVELS) * NUM_MONTE_CARLO * len(STRATEGIES)}"
                )
                print("*" * 20)

                sumo_cmd = [
                    "sumo",
                    "-c",
                    cfg_to_use,
                    "--seed",
                    str(random_seed),
                    "--scale",
                    str(scale),
                    "--device.emissions.probability",
                    "1.0",
                    "--no-step-log",
                    "true",
                    "--no-warnings",
                    "true",
                    "--duration-log.disable",
                    "true",
                    "--xml-validation",
                    "never",
                ]

                traci.start(sumo_cmd)

                step_length = traci.simulation.getDeltaT()
                tls_incoming_edges = get_tls_incoming_edges(traci, TARGET_TLS)
                tls_edge_directions = get_tls_edge_directions(traci, TARGET_TLS)
                cross_street_veh_delays = {}
                target_tls_bus_delays = {}

                overall_fuel_mg = 0.0
                overall_co2_mg = 0.0
                bus_fuel_mg = {}
                bus_co2_mg = {}
                bus_nox_mg = {}
                bus_pmx_mg = {}

                tsp_instance = strat["factory"]()
                step = 0

                # Run SUMO simulation
                try:
                    while traci.simulation.getMinExpectedNumber() > 0:
                        traci.simulationStep()
                        tsp_instance.apply_tsp_logic(traci, step)
                        print("Step", step, end='\r')

                        approaching_buses = []
                        all_vids = traci.vehicle.getIDList()

                        for vid in all_vids:
                            vtype = traci.vehicle.getTypeID(vid)
                            is_bus = "bus" in vtype.lower() or "bus" in vid.lower()

                            if is_bus:
                                speed = traci.vehicle.getSpeed(vid)
                                dist_to_target_tls = None
                                approaching_edge = None
                                is_approaching = False

                                # Check if a bus is approaching intersection
                                for tls_id, _, dist, state in traci.vehicle.getNextTLS(vid):
                                    if tls_id == TARGET_TLS:
                                        dist_to_target_tls = dist
                                        route = traci.vehicle.getRoute(vid)
                                        route_idx = traci.vehicle.getRouteIndex(vid)
                                        for edge in route[route_idx:]:
                                            if edge in tls_incoming_edges:
                                                approaching_edge = edge
                                                if dist <= BUS_APPROACH_DISTANCE:
                                                    is_approaching = True
                                                    approaching_buses.append((dist, state, edge))

                                                    allowed_speed = traci.vehicle.getAllowedSpeed(vid)
                                                    if allowed_speed > 0:
                                                        step_delay = step_length * max(
                                                            0.0, 1.0 - (speed / allowed_speed)
                                                        )
                                                        target_tls_bus_delays[vid] = (
                                                            target_tls_bus_delays.get(vid, 0.0)
                                                            + step_delay
                                                        )
                                                break
                                        break

                                if is_approaching:
                                    b_fuel_mg = _step_emission_mg(
                                        traci, vid, "getFuelConsumption", step_length
                                    )
                                    b_co2_mg = _step_emission_mg(
                                        traci, vid, "getCO2Emission", step_length
                                    )
                                    bus_fuel_mg[vid] = bus_fuel_mg.get(vid, 0.0) + b_fuel_mg
                                    bus_co2_mg[vid] = bus_co2_mg.get(vid, 0.0) + b_co2_mg
                                    bus_nox_mg[vid] = bus_nox_mg.get(vid, 0.0) + _step_emission_mg(
                                        traci, vid, "getNOxEmission", step_length
                                    )
                                    bus_pmx_mg[vid] = bus_pmx_mg.get(vid, 0.0) + _step_emission_mg(
                                        traci, vid, "getPMxEmission", step_length
                                    )

                                trajectories.append(
                                    {
                                        "logic": key,
                                        "scale": scale,
                                        "seed_idx": seed_idx,
                                        "bus_id": f"{key}_s{scale}_r{seed_idx}_{vid}",
                                        "step": step,
                                        "distance": traci.vehicle.getDistance(vid),
                                        "speed": speed,
                                        "dist_to_tls": dist_to_target_tls,
                                        "approach_edge": approaching_edge,
                                        "approach_direction": tls_edge_directions.get(approaching_edge),
                                    }
                                )

                        if approaching_buses:
                            for vid in all_vids:
                                overall_fuel_mg += _step_emission_mg(
                                    traci, vid, "getFuelConsumption", step_length
                                )
                                overall_co2_mg += _step_emission_mg(
                                    traci, vid, "getCO2Emission", step_length
                                )

                            # If a bus is at a green light, then it is not cross street traffic
                            bus_corridor_edges = {
                                edge for _, state, edge in approaching_buses if state in ("G", "g")
                            }
                            # If all buses are stopped, nothing is cross traffic
                            if not bus_corridor_edges:
                                step += 1
                                continue

                            cross_street_edges = tls_incoming_edges - bus_corridor_edges
                            for edge_id in cross_street_edges:
                                for cvid in traci.edge.getLastStepVehicleIDs(edge_id):
                                    speed = traci.vehicle.getSpeed(cvid)
                                    allowed_speed = traci.vehicle.getAllowedSpeed(cvid)
                                    if allowed_speed > 0:
                                        # Calculate timeloss by comparing how fast the car was actually moving vs
                                        # how fast it moves at full (allowed) speed
                                        step_delay = step_length * max(
                                            0.0, 1.0 - (speed / allowed_speed)
                                        )
                                        cross_street_veh_delays[cvid] = (
                                            cross_street_veh_delays.get(cvid, 0.0) + step_delay
                                        )

                        step += 1
                finally:
                    traci.close()

                    delay_values = list(cross_street_veh_delays.values())
                    bus_delay_values = list(target_tls_bus_delays.values())
                    fuel_vals = list(bus_fuel_mg.values())
                    co2_vals = list(bus_co2_mg.values())
                    nox_vals = list(bus_nox_mg.values())
                    pmx_vals = list(bus_pmx_mg.values())

                    data = {
                        "avg_bus_delay": (
                            float(np.mean(bus_delay_values)) if bus_delay_values else 0.0
                        ),
                        "total_bus_delay": (
                            float(np.sum(bus_delay_values)) if bus_delay_values else 0.0
                        ),
                        "avg_bus_fuel": (float(np.mean(fuel_vals)) / 1e6) if fuel_vals else 0.0,
                        "avg_bus_co2": (float(np.mean(co2_vals)) / 1e6) if co2_vals else 0.0,
                        "total_fuel": overall_fuel_mg / 1e6,
                        "total_co2": overall_co2_mg / 1e6,
                        "avg_bus_NOx": (float(np.mean(nox_vals)) / 1e6) if nox_vals else 0.0,
                        "avg_bus_PMx": (float(np.mean(pmx_vals)) / 1e6) if pmx_vals else 0.0,
                        "total_cross_street_delay": (
                            float(np.sum(delay_values)) if delay_values else 0.0
                        ),
                        "avg_cross_street_delay": (
                            float(np.mean(delay_values)) if delay_values else 0.0
                        ),
                        "logic": key,
                        "label": strat["label"],
                        "scale": scale,
                        "seed_idx": seed_idx,
                    }
                results.append(data)
                runs += 1

        for tmp_file in temp_cfg_files:
            if os.path.exists(tmp_file):
                os.remove(tmp_file)

    return pd.DataFrame(results), pd.DataFrame(trajectories)


def aggregate_results_across_seeds(df_results):
    """Averages all simulation metrics across Monte Carlo seeds for each congestion level and strategy."""
    group_cols = ["scale", "logic", "label"]
    excluded_cols = set(group_cols) | {"seed_idx"}

    metric_cols = [
        col
        for col in df_results.select_dtypes(include=[np.number]).columns
        if col not in excluded_cols
    ]

    averaged_df = (
        df_results.groupby(group_cols, as_index=False, sort=False)[metric_cols]
        .mean()
    )

    return averaged_df


def get_tls_edge_directions(traci_inst, tls_id):
    """Map each incoming edge ID at tls_id to the compass direction vehicles approach from."""
    controlled_lanes = traci_inst.trafficlight.getControlledLanes(tls_id)
    edge_directions = {}

    for lane in controlled_lanes:
        if lane.startswith(":"):
            continue
        edge_id = lane.rsplit("_", 1)[0] if "_" in lane else lane
        if edge_id in edge_directions:
            continue

        shape = traci_inst.lane.getShape(lane)
        if len(shape) < 2:
            edge_directions[edge_id] = "Unknown"
            continue

        # Use the final segment approaching the stop line (handles curved roads)
        (x1, y1), (x2, y2) = shape[-2], shape[-1]
        angle = math.degrees(math.atan2(y2 - y1, x2 - x1)) % 360

        # Heading -> direction the bus is coming FROM (SUMO: +x is East, +y is North)
        if angle >= 315 or angle < 45:
            direction = "West (Eastbound)"
        elif 45 <= angle < 135:
            direction = "South (Northbound)"
        elif 135 <= angle < 225:
            direction = "East (Westbound)"
        else:
            direction = "North (Southbound)"

        edge_directions[edge_id] = direction

    return edge_directions


def plot_trajectory(df_traj, output_dir="results", seed_idx=None):
    plt.style.use(
        "seaborn-v0_8-whitegrid" if "seaborn-v0_8-whitegrid" in plt.style.available else "default"
    )

    # Keep ONLY buses that actually approach TARGET_TLS
    valid_buses = df_traj.dropna(subset=["dist_to_tls"])["bus_id"].unique()
    sub = df_traj[df_traj["bus_id"].isin(valid_buses)].copy()
    if seed_idx is not None:
        sub = sub[sub["seed_idx"] == seed_idx]

    if sub.empty:
        print("No matching trajectories found for TARGET_TLS.")
        return

    # Align x-axis so 0 m = stop line of University Ave. & Iowa Ave.
    approaching = sub.dropna(subset=["dist_to_tls"])
    closest_rows = approaching.loc[approaching.groupby("bus_id")["dist_to_tls"].idxmin()]
    int_dist_map = dict(
        zip(closest_rows["bus_id"], closest_rows["distance"] + closest_rows["dist_to_tls"])
    )
    sub["rel_dist"] = sub["distance"] - sub["bus_id"].map(int_dist_map)

    # Propagate approach_edge and approach_direction across all trajectory steps of each bus
    edge_rows = sub.dropna(subset=["approach_edge"]).drop_duplicates("bus_id")
    bus_edge_map = dict(zip(edge_rows["bus_id"], edge_rows["approach_edge"]))
    sub["approach_edge"] = sub["bus_id"].map(bus_edge_map).fillna("unknown_edge")

    if "approach_direction" in sub.columns:
        dir_rows = sub.dropna(subset=["approach_direction"]).drop_duplicates("bus_id")
        bus_dir_map = dict(zip(dir_rows["bus_id"], dir_rows["approach_direction"]))
        sub["approach_direction"] = sub["bus_id"].map(bus_dir_map).fillna("Unknown")
    else:
        sub["approach_direction"] = "Unknown"

    # Zoom into [-350 m, +350 m] around the target signal
    window = sub[(sub["rel_dist"] >= -350) & (sub["rel_dist"] <= 350)].copy()
    line_alpha = 0.75 if seed_idx is not None else 0.22

    # 2x2 grid per congestion level and approaching direction
    for scale in sorted(window["scale"].unique()):
        scale_df = window[window["scale"] == scale]

        for edge_id in sorted(scale_df["approach_edge"].unique()):
            dir_df = scale_df[scale_df["approach_edge"] == edge_id]
            fig, axes = plt.subplots(2, 2, figsize=(14, 8), sharex=True, sharey=True)

            for ax, (key, strat) in zip(axes.flat, STRATEGIES.items()):
                strat_df = dir_df[dir_df["logic"] == key]
                color = STRATEGY_COLORS.get(key, "#333333")

                for bus_id, bus_data in strat_df.groupby("bus_id", sort=False):
                    bus_data = bus_data.sort_values("step")
                    ax.plot(
                        bus_data["rel_dist"],
                        bus_data["speed"],
                        color=color,
                        alpha=line_alpha,
                        linewidth=1.3,
                    )

                ax.axvline(0, color="#2c3e50", linestyle="--", linewidth=1.2, zorder=5)
                ax.set_title(strat["label"], fontsize=11, fontweight="bold")
                ax.set_ylabel("Speed (m/s)")
                ax.set_xlim(-350, 250)

            for ax in axes[1]:
                ax.set_xlabel("Distance Relative to Intersection Stop Line (m)")

            direction = dir_df["approach_direction"].iloc[0]
            seed_tag = f"Seed {seed_idx}" if seed_idx is not None else "All Seeds"
            fig.suptitle(
                f"Bus Speed Trajectories at {TARGET_TLS_NAME} — Approaching from {direction} ({scale}x Load, {seed_tag})",
                fontsize=13,
                fontweight="bold",
            )

            plt.tight_layout()
            safe_edge = str(edge_id).replace("/", "_").replace("#", "_")
            filename = f"bus_trajectories_scale_{scale}_edge_{safe_edge}.png"
            plt.savefig(os.path.join(output_dir, filename), dpi=300)
            plt.close(fig)


def plot_bus_vs_cross_street_delay_scatter(df, output_dir="results"):
    """Plots Total Bus Delay vs. Total Cross Street Delay for each TSP algorithm & Congestion Level."""
    os.makedirs(output_dir, exist_ok=True)
    plt.style.use(
        "seaborn-v0_8-whitegrid" if "seaborn-v0_8-whitegrid" in plt.style.available else "default"
    )
    fig, ax = plt.subplots(figsize=(9, 6))

    plotted_df = df[df["logic"].isin(STRATEGIES.keys())]
    x_vals = plotted_df["total_bus_delay"]
    y_vals = plotted_df["total_cross_street_delay"]

    available_markers = ["o", "s", "^", "D", "v", "<", ">", "p", "*", "X", "P", "h"]
    unique_scales = sorted(df["scale"].unique())
    marker_map = {
        scale: available_markers[i % len(available_markers)]
        for i, scale in enumerate(unique_scales)
    }

    for key, strat in STRATEGIES.items():
        color = STRATEGY_COLORS.get(key, "#333333")
        sub_df = df[df["logic"] == key]

        for scale in sorted(sub_df["scale"].unique()):
            scale_df = sub_df[sub_df["scale"] == scale]
            marker = marker_map[scale]

            ax.scatter(
                scale_df["total_bus_delay"],
                scale_df["total_cross_street_delay"],
                color=color,
                marker=marker,
                s=140,
                alpha=0.85,
                edgecolors="black",
                linewidths=1.2,
                label=f"{strat['label']} ({scale}x Load)",
            )

    ax.set_title(
        "Bus Delay vs. Total Cross Street Delay Trade-off",
        fontsize=12,
        fontweight="bold",
    )
    ax.set_xlabel("Total Bus Delay (seconds)", fontsize=11)
    ax.set_ylabel("Total Cross Street Delay (seconds)", fontsize=11)
    ax.legend(bbox_to_anchor=(1.04, 1), loc="upper left", frameon=True, fontsize=9)
    plt.tight_layout()
    plt.savefig(os.path.join(output_dir, "bus_vs_cross_street_delay_scatter.png"), dpi=300)
    plt.close(fig)


def plot_bus_vs_cross_street_passenger_delay_scatter(
    df,
    avg_bus_passengers=AVG_BUS_PASSENGERS,
    avg_car_passengers=AVG_CAR_PASSENGERS,
    output_dir="results",
):
    """Plots Total Bus Delay vs. Total Cross Street Delay for each TSP algorithm & Congestion Level."""
    os.makedirs(output_dir, exist_ok=True)
    plt.style.use(
        "seaborn-v0_8-whitegrid" if "seaborn-v0_8-whitegrid" in plt.style.available else "default"
    )
    fig, ax = plt.subplots(figsize=(9, 6))

    plotted_df = df[df["logic"].isin(STRATEGIES.keys())]
    x_vals = plotted_df["total_bus_delay"] * avg_bus_passengers
    y_vals = plotted_df["total_cross_street_delay"] * avg_car_passengers

    available_markers = ["o", "s", "^", "D", "v", "<", ">", "p", "*", "X", "P", "h"]
    unique_scales = sorted(df["scale"].unique())
    marker_map = {
        scale: available_markers[i % len(available_markers)]
        for i, scale in enumerate(unique_scales)
    }

    for key, strat in STRATEGIES.items():
        color = STRATEGY_COLORS.get(key, "#333333")
        sub_df = df[df["logic"] == key]

        for scale in sorted(sub_df["scale"].unique()):
            scale_df = sub_df[sub_df["scale"] == scale]
            marker = marker_map[scale]

            ax.scatter(
                scale_df["total_bus_delay"] * avg_bus_passengers,
                scale_df["total_cross_street_delay"] * avg_car_passengers,
                color=color,
                marker=marker,
                s=140,
                alpha=0.85,
                edgecolors="black",
                linewidths=1.2,
                label=f"{strat['label']} ({scale}x Load)",
            )

    ax.set_title(
        "Bus Passenger Delay vs. Total Cross Street Passenger Delay Trade-off",
        fontsize=12,
        fontweight="bold",
    )
    ax.set_xlabel("Total Bus Passenger Delay (Passenger-seconds)", fontsize=11)
    ax.set_ylabel("Total Cross Street Passenger Delay (Passenger-seconds)", fontsize=11)
    ax.legend(bbox_to_anchor=(1.04, 1), loc="upper left", frameon=True, fontsize=9)
    plt.tight_layout()
    plt.savefig(os.path.join(output_dir, "bus_vs_cross_street_passenger_delay_scatter.png"), dpi=300)
    plt.close(fig)


def plot_bus_vs_cross_street_delay_square_scatter(df, output_dir="results"):
    """Plots Total Bus Delay vs. Total Cross Street Delay for each TSP algorithm & Congestion Level."""
    os.makedirs(output_dir, exist_ok=True)
    plt.style.use(
        "seaborn-v0_8-whitegrid" if "seaborn-v0_8-whitegrid" in plt.style.available else "default"
    )
    fig, ax = plt.subplots(figsize=(9, 6))

    plotted_df = df[df["logic"].isin(STRATEGIES.keys())]
    x_vals = plotted_df["total_bus_delay"]
    y_vals = plotted_df["total_cross_street_delay"]

    min_val = min(x_vals.min(), y_vals.min())
    max_val = max(x_vals.max(), y_vals.max())
    pad = 0.05 * (max_val - min_val) if max_val > min_val else 0.05 * max(abs(min_val), 1.0)
    lower = min_val - pad if min_val < 0 else max(0.0, min_val - pad)
    upper = max_val + pad

    available_markers = ["o", "s", "^", "D", "v", "<", ">", "p", "*", "X", "P", "h"]
    unique_scales = sorted(df["scale"].unique())
    marker_map = {
        scale: available_markers[i % len(available_markers)]
        for i, scale in enumerate(unique_scales)
    }

    for key, strat in STRATEGIES.items():
        color = STRATEGY_COLORS.get(key, "#333333")
        sub_df = df[df["logic"] == key]

        for scale in sorted(sub_df["scale"].unique()):
            scale_df = sub_df[sub_df["scale"] == scale]
            marker = marker_map[scale]

            ax.scatter(
                scale_df["total_bus_delay"],
                scale_df["total_cross_street_delay"],
                color=color,
                marker=marker,
                s=140,
                alpha=0.85,
                edgecolors="black",
                linewidths=1.2,
                label=f"{strat['label']} ({scale}x Load)",
            )

    ax.set_xlim(lower, upper)
    ax.set_ylim(lower, upper)

    ax.set_title(
        "Bus Delay vs. Total Cross Street Delay Trade-off",
        fontsize=12,
        fontweight="bold",
    )
    ax.set_xlabel("Total Bus Delay (seconds)", fontsize=11)
    ax.set_ylabel("Total Cross Street Delay (seconds)", fontsize=11)
    ax.legend(bbox_to_anchor=(1.04, 1), loc="upper left", frameon=True, fontsize=9)
    plt.tight_layout()
    plt.savefig(os.path.join(output_dir, "bus_vs_cross_street_delay_square_scatter.png"), dpi=300)
    plt.close(fig)


def plot_bus_vs_cross_street_passenger_delay_square_scatter(
    df,
    avg_bus_passengers=AVG_BUS_PASSENGERS,
    avg_car_passengers=AVG_CAR_PASSENGERS,
    output_dir="results",
):
    """Plots Total Bus Delay vs. Total Cross Street Delay for each TSP algorithm & Congestion Level."""
    os.makedirs(output_dir, exist_ok=True)
    plt.style.use(
        "seaborn-v0_8-whitegrid" if "seaborn-v0_8-whitegrid" in plt.style.available else "default"
    )
    fig, ax = plt.subplots(figsize=(9, 6))

    plotted_df = df[df["logic"].isin(STRATEGIES.keys())]
    x_vals = plotted_df["total_bus_delay"] * avg_bus_passengers
    y_vals = plotted_df["total_cross_street_delay"] * avg_car_passengers

    min_val = min(x_vals.min(), y_vals.min())
    max_val = max(x_vals.max(), y_vals.max())
    pad = 0.05 * (max_val - min_val) if max_val > min_val else 0.05 * max(abs(min_val), 1.0)
    lower = min_val - pad if min_val < 0 else max(0.0, min_val - pad)
    upper = max_val + pad

    available_markers = ["o", "s", "^", "D", "v", "<", ">", "p", "*", "X", "P", "h"]
    unique_scales = sorted(df["scale"].unique())
    marker_map = {
        scale: available_markers[i % len(available_markers)]
        for i, scale in enumerate(unique_scales)
    }

    for key, strat in STRATEGIES.items():
        color = STRATEGY_COLORS.get(key, "#333333")
        sub_df = df[df["logic"] == key]

        for scale in sorted(sub_df["scale"].unique()):
            scale_df = sub_df[sub_df["scale"] == scale]
            marker = marker_map[scale]

            ax.scatter(
                scale_df["total_bus_delay"] * avg_bus_passengers,
                scale_df["total_cross_street_delay"] * avg_car_passengers,
                color=color,
                marker=marker,
                s=140,
                alpha=0.85,
                edgecolors="black",
                linewidths=1.2,
                label=f"{strat['label']} ({scale}x Load)",
            )

    ax.set_xlim(lower, upper)
    ax.set_ylim(lower, upper)

    ax.set_title(
        "Bus Passenger Delay vs. Total Cross Street Passenger Delay Trade-off",
        fontsize=12,
        fontweight="bold",
    )
    ax.set_xlabel("Total Bus Passenger Delay (Passenger-seconds)", fontsize=11)
    ax.set_ylabel("Total Cross Street Passenger Delay (Passenger-seconds)", fontsize=11)
    ax.legend(bbox_to_anchor=(1.04, 1), loc="upper left", frameon=True, fontsize=9)
    plt.tight_layout()
    plt.savefig(
        os.path.join(output_dir, "bus_vs_cross_street_passenger_delay_square_scatter.png"),
        dpi=300,
    )
    plt.close(fig)


def plot_monte_carlo_results(df, output_dir="results"):
    os.makedirs(output_dir, exist_ok=True)
    plt.style.use(
        "seaborn-v0_8-whitegrid" if "seaborn-v0_8-whitegrid" in plt.style.available else "default"
    )
    scales = CONGESTION_LEVELS
    markers = ["o", "s", "^", "D"]

    # HBEFA Fuel Consumption (Bus only)
    fig, ax1 = plt.subplots(figsize=(8, 6))
    for idx, (key, strat) in enumerate(STRATEGIES.items()):
        sub_df = (
            df[df["logic"] == key].groupby("scale").agg({"avg_bus_fuel": ["mean", "std"]}).fillna(0)
        )
        ax1.errorbar(
            scales,
            sub_df["avg_bus_fuel"]["mean"],
            yerr=sub_df["avg_bus_fuel"]["std"],
            marker=markers[idx % len(markers)],
            linewidth=2,
            capsize=4,
            label=strat["label"],
        )
    ax1.set_title("Total Bus Fuel Consumption (HBEFA)", fontsize=11, fontweight="bold")
    ax1.set_xlabel("Congestion Scale Factor")
    ax1.set_ylabel("Total Fuel (kg)")
    ax1.legend()
    plt.tight_layout()
    plt.savefig(os.path.join(output_dir, "tsp_bus_fuel_consumption.png"), dpi=300)
    plt.close(fig)

    # Bus Time Loss
    fig, ax2 = plt.subplots(figsize=(8, 6))
    x = np.arange(len(scales))
    width = 0.20

    for idx, (key, strat) in enumerate(STRATEGIES.items()):
        sub_df = (
            df[df["logic"] == key]
            .groupby("scale")
            .agg({"total_bus_delay": ["mean", "std"]})
            .fillna(0)
        )
        means = sub_df["total_bus_delay"]["mean"]
        stds = sub_df["total_bus_delay"]["std"]
        offset = x + (idx - 1.5) * width
        ax2.bar(offset, means, width, yerr=stds, capsize=3, label=strat["label"])

    ax2.set_title(
        "Total Bus Time Loss / Delay Across Congestion Levels (Mean ± Std)",
        fontsize=11,
        fontweight="bold",
    )
    ax2.set_xticks(x)
    ax2.set_xticklabels([f"{s}x Load" for s in scales])
    ax2.set_ylabel("Total Bus Time Loss / Delay (s)")
    ax2.legend()
    plt.tight_layout()
    plt.savefig(os.path.join(output_dir, "tsp_bus_time_loss.png"), dpi=300)
    plt.close(fig)

    # HBEFA Fuel Consumption (Total System)
    fig, ax3 = plt.subplots(figsize=(8, 6))
    for idx, (key, strat) in enumerate(STRATEGIES.items()):
        sub_df = (
            df[df["logic"] == key].groupby("scale").agg({"total_fuel": ["mean", "std"]}).fillna(0)
        )
        ax3.errorbar(
            scales,
            sub_df["total_fuel"]["mean"],
            yerr=sub_df["total_fuel"]["std"],
            marker=markers[idx % len(markers)],
            linewidth=2,
            capsize=4,
            label=strat["label"],
        )
    ax3.set_title("Total Network Fuel Consumption (HBEFA)", fontsize=11, fontweight="bold")
    ax3.set_xlabel("Congestion Scale Factor")
    ax3.set_ylabel("Total System Fuel (kg)")
    ax3.legend()
    plt.tight_layout()
    plt.savefig(os.path.join(output_dir, "tsp_network_fuel_consumption.png"), dpi=300)
    plt.close(fig)

    # HBEFA CO2 Emissions (Total System)
    fig, ax4 = plt.subplots(figsize=(8, 6))
    for idx, (key, strat) in enumerate(STRATEGIES.items()):
        sub_df = (
            df[df["logic"] == key].groupby("scale").agg({"total_co2": ["mean", "std"]}).fillna(0)
        )
        ax4.errorbar(
            scales,
            sub_df["total_co2"]["mean"],
            yerr=sub_df["total_co2"]["std"],
            marker=markers[idx % len(markers)],
            linestyle="--",
            linewidth=2,
            capsize=4,
            label=strat["label"],
        )
    ax4.set_title("Total Network CO2 Emissions (HBEFA)", fontsize=11, fontweight="bold")
    ax4.set_xlabel("Congestion Scale Factor")
    ax4.set_ylabel("Total System CO2 (kg)")
    ax4.legend()
    plt.tight_layout()
    plt.savefig(os.path.join(output_dir, "tsp_network_co2_emissions.png"), dpi=300)
    plt.close(fig)

    # Bus NOx Emissions
    fig, ax5 = plt.subplots(figsize=(8, 6))
    for idx, (key, strat) in enumerate(STRATEGIES.items()):
        sub_df = (
            df[df["logic"] == key].groupby("scale").agg({"avg_bus_NOx": ["mean", "std"]}).fillna(0)
        )
        ax5.errorbar(
            scales,
            sub_df["avg_bus_NOx"]["mean"],
            yerr=sub_df["avg_bus_NOx"]["std"],
            marker=markers[idx % len(markers)],
            linestyle="--",
            linewidth=2,
            capsize=4,
            label=strat["label"],
        )
    ax5.set_title("Bus NOx Emissions (HBEFA)", fontsize=11, fontweight="bold")
    ax5.set_xlabel("Congestion Scale Factor")
    ax5.set_ylabel("Total NOx (kg)")
    ax5.legend()
    plt.tight_layout()
    plt.savefig(os.path.join(output_dir, "bus_nox_emissions.png"), dpi=300)
    plt.close(fig)

    # Bus PMx Emissions
    fig, ax6 = plt.subplots(figsize=(8, 6))
    for idx, (key, strat) in enumerate(STRATEGIES.items()):
        sub_df = (
            df[df["logic"] == key].groupby("scale").agg({"avg_bus_PMx": ["mean", "std"]}).fillna(0)
        )
        ax6.errorbar(
            scales,
            sub_df["avg_bus_PMx"]["mean"],
            yerr=sub_df["avg_bus_PMx"]["std"],
            marker=markers[idx % len(markers)],
            linestyle="--",
            linewidth=2,
            capsize=4,
            label=strat["label"],
        )
    ax6.set_title("Bus PMx Emissions (HBEFA)", fontsize=11, fontweight="bold")
    ax6.set_xlabel("Congestion Scale Factor")
    ax6.set_ylabel("Total PMx (kg)")
    ax6.legend()
    plt.tight_layout()
    plt.savefig(os.path.join(output_dir, "bus_pmx_emissions.png"), dpi=300)
    plt.close(fig)


if __name__ == "__main__":
    start_time = time.perf_counter()
    warnings.filterwarnings("ignore", category=UserWarning, module="traci")

    if LOAD_FROM_PREV_DATA:
        df_results = load_results_from_csv()
        df_trajectories = None
    else:
        df_results, df_trajectories = run_monte_carlo_experiments()

    output_dir = "results"
    scatterplot_dir = os.path.join(output_dir, "scatterplots")
    csv_dir = os.path.join(output_dir, "csv")
    traj_dir = os.path.join(output_dir, "trajectory")

    if os.path.exists(output_dir):
        shutil.rmtree(output_dir)

    os.makedirs(output_dir, exist_ok=True)
    os.makedirs(scatterplot_dir, exist_ok=True)
    os.makedirs(traj_dir, exist_ok=True)
    os.makedirs(csv_dir, exist_ok=True)

    df_results.to_csv(os.path.join(csv_dir, "results.csv"), index=False)

    # file is huge, skip saving it
    # df_trajectories.to_csv(os.path.join(output_dir, "tsp_bus_trajectories.csv"), index=False)

    df_avg_results = aggregate_results_across_seeds(df_results)
    df_avg_results.to_csv(os.path.join(csv_dir, "tirpinfo_seed_averaged_results.csv"), index=False)

    plot_monte_carlo_results(df_results, output_dir=output_dir)

    if df_trajectories is not None:
        plot_trajectory(df_trajectories, output_dir=traj_dir)

    plot_bus_vs_cross_street_delay_scatter(df_results, output_dir=scatterplot_dir)
    plot_bus_vs_cross_street_passenger_delay_scatter(df_results, output_dir=scatterplot_dir)
    plot_bus_vs_cross_street_delay_square_scatter(df_results, output_dir=scatterplot_dir)
    plot_bus_vs_cross_street_passenger_delay_square_scatter(df_results, output_dir=scatterplot_dir)

    elapsed_seconds = round(time.perf_counter() - start_time)
    formatted_time = str(timedelta(seconds=elapsed_seconds))
    print(f"Elapsed time: {formatted_time} (HH:MM:SS)")