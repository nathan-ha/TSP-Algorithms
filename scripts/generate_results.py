import os
import time
from datetime import timedelta
import warnings
import matplotlib.pyplot as plt
import pandas as pd
import numpy as np
import shutil
from simulations import *

# Use a previous simulation run to re-generate plots
# This does not regenerate trajectories, so save those before setting this to true.
LOAD_FROM_PREV_DATA = False

AVG_BUS_PASSENGERS = 7.5
AVG_CAR_PASSENGERS = 1.5


STRATEGY_COLORS = {
    "No_TSP": "#e74c3c",  # Red
    "Comm_TSP": "#3498db",  # Blue
    "Queue_TSP": "#2ecc71",  # Green
    "Cloud_TSP": "#9b59b6",  # Purple
}


def load_results_from_csv(
    csv_path=os.path.join("results", "csv", "results.csv"),
):
    """Loads results from CSV"""
    if not os.path.exists(csv_path):
        raise FileNotFoundError(f"Results CSV not found: {csv_path}")

    df = pd.read_csv(csv_path)

    return df


def aggregate_results_across_seeds(df_results):
    """Averages all simulation metrics across Monte Carlo seeds for each congestion level and strategy."""
    group_cols = ["scale", "logic", "label"]
    excluded_cols = set(group_cols) | {"seed_idx"}

    metric_cols = [
        col
        for col in df_results.select_dtypes(include=[np.number]).columns
        if col not in excluded_cols
    ]

    averaged_df = df_results.groupby(group_cols, as_index=False, sort=False)[metric_cols].mean()

    return averaged_df


def plot_trajectory(df_traj, output_dir="results", seed_idx=None):
    plt.style.use(
        "seaborn-v0_8-whitegrid" if "seaborn-v0_8-whitegrid" in plt.style.available else "default"
    )

    # Keep only buses that actually approach TARGET_TLS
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
    plt.savefig(
        os.path.join(output_dir, "bus_vs_cross_street_passenger_delay_scatter.png"), dpi=300
    )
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
    ax1.set_ylabel("Total Fuel (mg)")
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
    ax3.set_ylabel("Total System Fuel (mg)")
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
    ax4.set_ylabel("Total System CO2 (mg)")
    ax4.legend()
    plt.tight_layout()
    plt.savefig(os.path.join(output_dir, "tsp_network_co2_emissions.png"), dpi=300)
    plt.close(fig)

    # Bus NOx Emissions (Total)
    fig, ax5 = plt.subplots(figsize=(8, 6))
    for idx, (key, strat) in enumerate(STRATEGIES.items()):
        sub_df = (
            df[df["logic"] == key]
            .groupby("scale")
            .agg({"total_bus_NOx": ["mean", "std"]})
            .fillna(0)
        )
        ax5.errorbar(
            scales,
            sub_df["total_bus_NOx"]["mean"],
            yerr=sub_df["total_bus_NOx"]["std"],
            marker=markers[idx % len(markers)],
            linestyle="--",
            linewidth=2,
            capsize=4,
            label=strat["label"],
        )
    ax5.set_title("Total Bus NOx Emissions (HBEFA)", fontsize=11, fontweight="bold")
    ax5.set_xlabel("Congestion Scale Factor")
    ax5.set_ylabel("Total NOx (mg)")
    ax5.legend()
    plt.tight_layout()
    plt.savefig(os.path.join(output_dir, "bus_nox_emissions.png"), dpi=300)
    plt.close(fig)

    # Bus PMx Emissions (Total)
    fig, ax6 = plt.subplots(figsize=(8, 6))
    for idx, (key, strat) in enumerate(STRATEGIES.items()):
        sub_df = (
            df[df["logic"] == key]
            .groupby("scale")
            .agg({"total_bus_PMx": ["mean", "std"]})
            .fillna(0)
        )
        ax6.errorbar(
            scales,
            sub_df["total_bus_PMx"]["mean"],
            yerr=sub_df["total_bus_PMx"]["std"],
            marker=markers[idx % len(markers)],
            linestyle="--",
            linewidth=2,
            capsize=4,
            label=strat["label"],
        )
    ax6.set_title("Total Bus PMx Emissions (HBEFA)", fontsize=11, fontweight="bold")
    ax6.set_xlabel("Congestion Scale Factor")
    ax6.set_ylabel("Total PMx (mg)")
    ax6.legend()
    plt.tight_layout()
    plt.savefig(os.path.join(output_dir, "bus_pmx_emissions.png"), dpi=300)
    plt.close(fig)


def build_net_passenger_accounting(
    df_results: pd.DataFrame,
    strategies: dict,
    baseline_logic: str = "No_TSP",
    avg_bus_passengers: float = 7.5,
    avg_car_passengers: float = 1.5,
    output_dir: str = "results",
):
    """Computes paired per-(scale, seed_idx) net passenger-delay changes vs. baseline and plots it    """
    os.makedirs(output_dir, exist_ok=True)

    work = df_results[df_results["logic"].isin(strategies.keys())].copy()
    work["bus_pax_delay"] = work["total_bus_delay"] * avg_bus_passengers
    work["cross_pax_delay"] = work["total_cross_street_delay"] * avg_car_passengers
    work["total_pax_delay"] = work["bus_pax_delay"] + work["cross_pax_delay"]

    join_keys = ["scale", "seed_idx"] if "seed_idx" in work.columns else ["scale"]

    base = work[work["logic"] == baseline_logic][
        join_keys + ["bus_pax_delay", "cross_pax_delay", "total_pax_delay"]
    ].rename(
        columns={
            "bus_pax_delay": "base_bus_pax",
            "cross_pax_delay": "base_cross_pax",
            "total_pax_delay": "base_total_pax",
        }
    )

    merged = work.merge(base, on=join_keys, how="left")
    merged["d_bus_pax"] = merged["bus_pax_delay"] - merged["base_bus_pax"]
    merged["d_cross_pax"] = merged["cross_pax_delay"] - merged["base_cross_pax"]
    merged["d_net_pax"] = merged["total_pax_delay"] - merged["base_total_pax"]
    merged["pct_net_pax"] = np.where(
        merged["base_total_pax"] != 0,
        100.0 * merged["d_net_pax"] / merged["base_total_pax"],
        0.0,
    )

    summary = merged.groupby(["scale", "logic"], as_index=False, sort=False)[
        [
            "base_bus_pax",
            "base_cross_pax",
            "base_total_pax",
            "bus_pax_delay",
            "cross_pax_delay",
            "total_pax_delay",
            "d_bus_pax",
            "d_cross_pax",
            "d_net_pax",
            "pct_net_pax",
        ]
    ].mean()
    summary["label"] = summary["logic"].map(lambda k: strategies[k]["label"])

    csv_path = os.path.join(output_dir, "net_passenger_delay_table.csv")
    summary.to_csv(csv_path, index=False)

    plt.style.use(
        "seaborn-v0_8-whitegrid" if "seaborn-v0_8-whitegrid" in plt.style.available else "default"
    )
    scales = sorted(summary["scale"].unique())
    compare_keys = [k for k in strategies if k != baseline_logic]

    fig, axes = plt.subplots(1, len(scales), figsize=(4.8 * len(scales), 4.8), sharey=True)
    if len(scales) == 1:
        axes = [axes]

    for ax, scale in zip(axes, scales):
        sub = (
            summary[(summary["scale"] == scale) & (summary["logic"].isin(compare_keys))]
            .set_index("logic")
            .reindex(compare_keys)
            .reset_index()
        )
        x = np.arange(len(sub))

        ax.bar(x, sub["d_bus_pax"], width=0.55, label="Δ Bus (person-s)", color="#2980b9")
        ax.bar(
            x,
            sub["d_cross_pax"],
            width=0.55,
            bottom=sub["d_bus_pax"],
            label="Δ Cross-Street (person-s)",
            color="#e67e22",
        )
        ax.plot(
            x,
            sub["d_net_pax"],
            color="#111111",
            marker="o",
            linewidth=1.5,
            zorder=6,
            label="Net ΔP",
        )
        ax.axhline(0, color="#333333", linewidth=1.0)

        ax.set_title(f"{scale}x Load vs. {baseline_logic}", fontweight="bold")
        ax.set_xticks(x)
        ax.set_xticklabels([strategies[k]["label"] for k in compare_keys], rotation=25, ha="right")
        ax.set_ylabel("Δ Passenger Delay (person-s)")

    handles, labels = axes[0].get_legend_handles_labels()
    fig.legend(handles, labels, loc="upper center", ncol=3, frameon=True)
    fig.suptitle(
        f"Direct Net Passenger-Delay Change ({avg_bus_passengers} pax/bus, {avg_car_passengers} pax/car)",
        fontsize=12,
        fontweight="bold",
        y=1.03,
    )
    plt.tight_layout()
    plot_path = os.path.join(output_dir, "net_passenger_delay_change.png")
    plt.savefig(plot_path, dpi=300, bbox_inches="tight")
    plt.close(fig)

    return summary, plot_path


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

    summary, plot_path = build_net_passenger_accounting(
        df_results=df_results,
        strategies=STRATEGIES,
        baseline_logic="No_TSP",
        avg_bus_passengers=AVG_BUS_PASSENGERS,
        avg_car_passengers=AVG_CAR_PASSENGERS,
        output_dir=output_dir,
    )

    plot_bus_vs_cross_street_delay_scatter(df_results, output_dir=scatterplot_dir)
    plot_bus_vs_cross_street_passenger_delay_scatter(df_results, output_dir=scatterplot_dir)
    plot_bus_vs_cross_street_delay_square_scatter(df_results, output_dir=scatterplot_dir)
    plot_bus_vs_cross_street_passenger_delay_square_scatter(df_results, output_dir=scatterplot_dir)

    elapsed_seconds = round(time.perf_counter() - start_time)
    formatted_time = str(timedelta(seconds=elapsed_seconds))
    print(f"Elapsed time: {formatted_time} (HH:MM:SS)")
