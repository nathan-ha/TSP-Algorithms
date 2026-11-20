import os
import random
import time
from datetime import timedelta
import traci
import warnings
import xml.etree.ElementTree as ET
import matplotlib.pyplot as plt
import pandas as pd
import numpy as np
import shutil
import gzip

from logic_no_tsp import BaselineLogic
from logic_communication_tsp import CommunicationTSP
from logic_queue_tsp import QueueTSP
from logic_cloud_tsp import CloudTSP

NUM_MONTE_CARLO = 10
CONGESTION_LEVELS = [0.5, 1.0, 2.0, 4.0]  # Traffic demand scaling factors
BASE_SUMO_CFG = "sumo/osm.sumocfg"
TARGET_TLS = "GS_cluster_5910933593_9013582988"
TARGET_TLS_NAME = "University & Iowa"

# Distance that we consider a bus as "approaching" a light
BUS_APPROACH_DISTANCE = 300.0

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


def parse_tripinfo_data(tripinfo_file):
    """Parses tripinfo XML for bus travel delay (timeLoss) and HBEFA fuel & emissions."""
    tree = ET.parse(tripinfo_file)
    root = tree.getroot()

    bus_delays, bus_fuels, bus_co2s, bus_pmx, bus_nox = [], [], [], [], []
    overall_fuel, overall_co2 = 0.0, 0.0

    for trip in root.findall("tripinfo"):
        vid = trip.get("id", "")
        vtype = trip.get("vType", "")

        raw_time_loss = trip.get("timeLoss")
        time_loss = float(raw_time_loss) if raw_time_loss is not None else 0.0
        emissions = trip.find("emissions")
        fuel_abs = float(emissions.get("fuel_abs")) if emissions is not None else 0.0
        co2_abs = float(emissions.get("CO2_abs")) if emissions is not None else 0.0
        nox_abs = float(emissions.get("NOx_abs")) if emissions is not None else 0.0
        pmx_abs = float(emissions.get("PMx_abs")) if emissions is not None else 0.0

        overall_fuel += fuel_abs
        overall_co2 += co2_abs

        if "bus" in vtype.lower() or "bus" in vid.lower():
            bus_delays.append(time_loss)
            bus_fuels.append(fuel_abs)
            bus_co2s.append(co2_abs)
            bus_pmx.append(pmx_abs)
            bus_nox.append(nox_abs)

    avg_bus_delay = np.mean(bus_delays) if bus_delays else 0.0
    avg_bus_fuel = np.mean(bus_fuels) if bus_fuels else 0.0
    avg_bus_co2 = np.mean(bus_co2s) if bus_co2s else 0.0
    avg_bus_NOx = np.mean(bus_nox) if bus_nox else 0.0
    avg_bus_PMx = np.mean(bus_pmx) if bus_pmx else 0.0
    total_bus_delay = float(np.sum(bus_delays)) if bus_delays else 0.0

    return {
        "avg_bus_delay": avg_bus_delay,
        "total_bus_delay": total_bus_delay,
        "avg_bus_fuel": avg_bus_fuel / 1e6,
        "avg_bus_co2": avg_bus_co2 / 1e6,
        "total_fuel": overall_fuel / 1e6,
        "total_co2": overall_co2 / 1e6,
        "avg_bus_NOx": avg_bus_NOx / 1e6,
        "avg_bus_PMx": avg_bus_PMx / 1e6,
    }


def run_monte_carlo_experiments():
    results = []
    trajectories = []
    random.seed(42)
    runs = 1

    for scale in CONGESTION_LEVELS:
        cfg_to_use, temp_cfg_files = create_bus_invariant_sumocfg(BASE_SUMO_CFG, scale)
        for seed_idx in range(NUM_MONTE_CARLO):
            random_seed = random.randint(0, 1000)

            for key, strat in STRATEGIES.items():
                print("*" * 20)
                print(
                    f"Traffic Load {scale}x | Seed {random_seed} | Executing Strategy: {strat['label']}({seed_idx+1}/{NUM_MONTE_CARLO})..."
                )
                print(
                    f"Round #{runs} out of {len(CONGESTION_LEVELS) * NUM_MONTE_CARLO * len(STRATEGIES)}"
                )
                print("*" * 20)

                trip_out = f"trip_{key}_s{scale}_r{seed_idx}.xml"

                sumo_cmd = [
                    "sumo",
                    "-c",
                    cfg_to_use,
                    "--tripinfo-output",
                    trip_out,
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
                cross_street_veh_delays = {}

                tsp_instance = strat["factory"]()
                step = 0

                # Run SUMO simulation
                try:
                    while traci.simulation.getMinExpectedNumber() > 0:
                        traci.simulationStep()
                        tsp_instance.apply_tsp_logic(traci, step)

                        approaching_buses = []

                        for vid in traci.vehicle.getIDList():
                            vtype = traci.vehicle.getTypeID(vid)

                            if "bus" in vtype.lower() or "bus" in vid.lower():
                                speed = traci.vehicle.getSpeed(vid)
                                acceleration = traci.vehicle.getAcceleration(vid)
                                dist_to_target_tls = None
                                # Check if a bus is approaching intersection
                                for tls_id, _, dist, state in traci.vehicle.getNextTLS(vid):
                                    if tls_id == TARGET_TLS:
                                        dist_to_target_tls = dist
                                        if dist <= BUS_APPROACH_DISTANCE:
                                            route = traci.vehicle.getRoute(vid)
                                            route_idx = traci.vehicle.getRouteIndex(vid)
                                            # Mark the edges that have buses on them
                                            for edge in route[route_idx:]:
                                                if edge in tls_incoming_edges:
                                                    approaching_buses.append((dist, state, edge))
                                                    break
                                        break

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
                                    }
                                )

                        # Determine what is cross street traffic
                        if approaching_buses:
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

                    data = parse_tripinfo_data(trip_out)
                    delay_values = list(cross_street_veh_delays.values())
                    data.update(
                        {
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
                    )
                    if os.path.exists(trip_out):
                        os.remove(trip_out)
                results.append(data)
                runs += 1

        for tmp_file in temp_cfg_files:
            if os.path.exists(tmp_file):
                os.remove(tmp_file)

    return pd.DataFrame(results), pd.DataFrame(trajectories)


def generate_delay_summary_table(df_results):
    """Creates a table with Bus Delay in one column, Cross Street Delay in another, per congestion level & TSP strategy."""
    summary = (
        df_results.groupby(["scale", "label"])
        .agg(
            {
                "avg_bus_delay": "mean",
                "total_cross_street_delay": "mean",
                "avg_cross_street_delay": "mean",
            }
        )
        .reset_index()
    )

    summary.rename(
        columns={
            "scale": "Congestion Level",
            "label": "TSP Algorithm",
            "avg_bus_delay": "Avg Bus Delay (s)",
            "total_cross_street_delay": "Total Cross Street Delay (s)",
            "avg_cross_street_delay": "Avg Cross Street Delay per Veh (s)",
        },
        inplace=True,
    )

    return summary
    


def plot_trajectory(df_traj, output_dir="results"):
    """Plots distance vs. speed trajectories in separate figures per congestion level."""
    traj_dir = os.path.join(output_dir, "trajectory")
    os.makedirs(traj_dir, exist_ok=True)

    plt.style.use(
        "seaborn-v0_8-whitegrid" if "seaborn-v0_8-whitegrid" in plt.style.available else "default"
    )

    for scale in sorted(df_traj["scale"].unique()):
        scale_df = df_traj[df_traj["scale"] == scale]
        fig, ax = plt.subplots(figsize=(20, 7))

        for key, strat in STRATEGIES.items():
            sub_df = scale_df[scale_df["logic"] == key]
            unique_buses = sub_df["bus_id"].unique()
            color = STRATEGY_COLORS.get(key, "#333333")

            for idx, bus_id in enumerate(unique_buses):
                bus_data = sub_df[sub_df["bus_id"] == bus_id].sort_values("distance")
                label = strat["label"] if idx == 0 else ""
                ax.plot(
                    bus_data["distance"],
                    bus_data["speed"],
                    color=color,
                    alpha=0.4,
                    linewidth=1.2,
                    label=label,
                )

        # Find where the target intersection occurs and label it with its name
        if "dist_to_tls" in scale_df.columns:
            approaching_df = scale_df.dropna(subset=["dist_to_tls"])
            if not approaching_df.empty:
                # get row idx label for smallest dist to tls for each bus
                closest_idx = approaching_df.groupby("bus_id")["dist_to_tls"].idxmin()
                # get row idx data  for smallest dist to tls
                closest_rows = approaching_df.loc[closest_idx]
                # get distances that are considered at the TLS
                raw_int_dists = sorted(
                    (closest_rows["distance"] + closest_rows["dist_to_tls"]).tolist()
                )

                # To prevent drawing many lines for the same intersection, cluster the similar distances to intersection together
                clusters = []
                for d in raw_int_dists:
                    if not clusters or d - clusters[-1][-1] > 25.0:
                        clusters.append([d])
                    else:
                        clusters[-1].append(d)

                xlim = ax.get_xlim()
                ylim = ax.get_ylim()

                for cluster in clusters:
                    int_dist = float(np.mean(cluster))
                    ax.axvline(
                        x=int_dist,
                        color="#2c3e50",
                        linestyle="--",
                        linewidth=1,
                        alpha=0.5,
                        zorder=5,
                    )

                    near_right_edge = int_dist > xlim[0] + 0.85 * (xlim[1] - xlim[0])
                    x_offset = -8 if near_right_edge else 8
                    h_align = "right" if near_right_edge else "left"

                    ax.annotate(
                        TARGET_TLS_NAME,
                        xy=(int_dist, ylim[1] * 0.96),
                        xytext=(x_offset, -4),
                        textcoords="offset points",
                        ha=h_align,
                        va="top",
                        fontsize=9.5,
                        fontweight="bold",
                        color="#2c3e50",
                        bbox=dict(
                            boxstyle="round,pad=0.3",
                            facecolor="white",
                            edgecolor="#2c3e50",
                            alpha=0.9,
                        ),
                        zorder=6,
                    )

        ax.set_title(
            f"Bus Trajectory: Speed vs. Distance Traveled ({scale}x Load)",
            fontsize=13,
            fontweight="bold",
        )
        ax.set_xlabel("Distance Traveled (m)", fontsize=11)
        ax.set_ylabel("Speed (m/s)", fontsize=11)

        legend = ax.legend(loc="upper right", frameon=True, fontsize=10)
        for leg_line in legend.get_lines():
            leg_line.set_alpha(1.0)
            leg_line.set_linewidth(2.0)

        plt.tight_layout()
        filename = f"bus_speed_vs_distance_scale_{scale}.png"
        plt.savefig(os.path.join(traj_dir, filename), dpi=300)
        plt.close(fig)


def plot_bus_vs_cross_street_delay_scatter(df, output_dir="results"):
    """Plots Average Bus Delay vs. Total Cross Street Delay for each TSP algorithm & Congestion Level."""
    os.makedirs(output_dir, exist_ok=True)
    plt.style.use(
        "seaborn-v0_8-whitegrid" if "seaborn-v0_8-whitegrid" in plt.style.available else "default"
    )
    fig, ax = plt.subplots(figsize=(9, 6))

    plotted_df = df[df["logic"].isin(STRATEGIES.keys())]
    x_vals = plotted_df["avg_bus_delay"]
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
                scale_df["avg_bus_delay"],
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
    ax.set_xlabel("Average Bus Delay (seconds)", fontsize=11)
    ax.set_ylabel("Total Cross Street Delay (seconds)", fontsize=11)
    ax.legend(bbox_to_anchor=(1.04, 1), loc="upper left", frameon=True, fontsize=9)
    plt.tight_layout()
    plt.savefig(os.path.join(output_dir, "bus_vs_cross_street_delay_scatter.png"), dpi=300)
    plt.close(fig)



def plot_bus_vs_cross_street_passenger_delay_scatter(df, avg_bus_passengers=30, avg_car_passengers=1.5, output_dir="results"):
    """Plots Average Bus Delay vs. Total Cross Street Delay for each TSP algorithm & Congestion Level."""
    os.makedirs(output_dir, exist_ok=True)
    plt.style.use(
        "seaborn-v0_8-whitegrid" if "seaborn-v0_8-whitegrid" in plt.style.available else "default"
    )
    fig, ax = plt.subplots(figsize=(9, 6))

    plotted_df = df[df["logic"].isin(STRATEGIES.keys())]
    x_vals = plotted_df["avg_bus_delay"] * avg_bus_passengers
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
                scale_df["avg_bus_delay"] * avg_bus_passengers,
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
    ax.set_xlabel("Average Bus Passenger Delay (Passenger-seconds)", fontsize=11)
    ax.set_ylabel("Total Cross Street Passenger Delay (Passenger-seconds)", fontsize=11)
    ax.legend(bbox_to_anchor=(1.04, 1), loc="upper left", frameon=True, fontsize=9)
    plt.tight_layout()
    plt.savefig(os.path.join(output_dir, "bus_vs_cross_street_passenger_delay_scatter.png"), dpi=300)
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
            .agg({"avg_bus_delay": ["mean", "std"]})
            .fillna(0)
        )
        means = sub_df["avg_bus_delay"]["mean"]
        stds = sub_df["avg_bus_delay"]["std"]
        offset = x + (idx - 1.5) * width
        ax2.bar(offset, means, width, yerr=stds, capsize=3, label=strat["label"])

    ax2.set_title(
        "Bus Time Loss / Delay Across Congestion Levels (Mean ± Std)",
        fontsize=11,
        fontweight="bold",
    )
    ax2.set_xticks(x)
    ax2.set_xticklabels([f"{s}x Load" for s in scales])
    ax2.set_ylabel("Bus Time Loss / Delay (s)")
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

    df_results, df_trajectories = run_monte_carlo_experiments()

    output_dir = "results"
    if os.path.exists(output_dir):
        shutil.rmtree(output_dir)
    os.makedirs(output_dir, exist_ok=True)

    df_results.to_csv(os.path.join(output_dir, "tsp_monte_carlo_results.csv"), index=False)
    # df_trajectories.to_csv(os.path.join(output_dir, "tsp_bus_trajectories.csv"), index=False)

    delay_table = generate_delay_summary_table(df_results)
    delay_table.to_csv(os.path.join(output_dir, "delay_summary_table.csv"), index=False)

    plot_monte_carlo_results(df_results, output_dir=output_dir)
    plot_trajectory(df_trajectories, output_dir=output_dir)
    plot_bus_vs_cross_street_delay_scatter(df_results, output_dir=output_dir)
    plot_bus_vs_cross_street_passenger_delay_scatter(df_results, output_dir=output_dir)

    elapsed_seconds = round(time.perf_counter() - start_time)
    formatted_time = str(timedelta(seconds=elapsed_seconds))
    print(f"Elapsed time: {formatted_time} (HH:MM:SS)")