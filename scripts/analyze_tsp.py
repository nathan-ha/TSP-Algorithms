import os
import random
import time
from datetime import timedelta
import traci
import xml.etree.ElementTree as ET
import matplotlib.pyplot as plt
import pandas as pd
import numpy as np

from logic_no_tsp import BaselineLogic
from logic_communication_tsp import CommunicationTSP
from logic_queue_tsp import QueueTSP
from logic_cloud_tsp import CloudTSP

# -----------------------------------------------------------------------------
# MONTE CARLO & SIMULATION CONFIGURATION
# -----------------------------------------------------------------------------
NUM_MONTE_CARLO = 5
CONGESTION_LEVELS = [1.0, 5.0, 10.0, 20.0]  # Traffic demand scaling factors
BASE_SUMO_CFG = "sumo/osm.sumocfg"
TARGET_TLS = "GS_cluster_5910933593_9013582988"

# Map strategies to their instantiator classes
STRATEGIES = {
    "No_TSP": {
        "label": "Baseline (No TSP)",
        "factory": lambda: BaselineLogic(target_tls=TARGET_TLS)
    },
    "Comm_TSP": {
        "label": "Communication-Based TSP",
        "factory": lambda: CommunicationTSP(target_tls=TARGET_TLS)
    },
    "Queue_TSP": {
        "label": "Queue-Based TSP",
        "factory": lambda: QueueTSP(target_tls=TARGET_TLS)
    },
    "Cloud_TSP": {
        "label": "Cloud-Based TSP",
        "factory": lambda: CloudTSP(target_tls=TARGET_TLS)
    }
}

# -----------------------------------------------------------------------------
# XML DATA EXTRACTION PIPELINE
# -----------------------------------------------------------------------------

def parse_tripinfo_data(tripinfo_file):
    """Parses tripinfo XML for travel times, delay (timeLoss), HBEFA fuel & emissions."""
    tree = ET.parse(tripinfo_file)
    root = tree.getroot()

    bus_delays, bus_fuels, bus_co2s = [], [], []
    non_bus_delays = []
    overall_fuel, overall_co2 = 0.0, 0.0

    for trip in root.findall('tripinfo'):
        vid = trip.get('id', '')
        vtype = trip.get('vType', '')

        raw_time_loss = trip.get('timeLoss')
        time_loss = float(raw_time_loss) if raw_time_loss is not None else 0.0
        emissions = trip.find('emissions')
        fuel_abs = float(emissions.get('fuel_abs')) if emissions is not None else 0.0
        co2_abs = float(emissions.get('CO2_abs')) if emissions is not None else 0.0

        overall_fuel += fuel_abs
        overall_co2 += co2_abs

        if 'bus' in vtype.lower() or 'bus' in vid.lower():
            bus_delays.append(time_loss)
            bus_fuels.append(fuel_abs)
            bus_co2s.append(co2_abs)
        else:
            non_bus_delays.append(time_loss)

    avg_bus_delay = np.mean(bus_delays) if bus_delays else 0.0
    avg_bus_fuel = np.mean(bus_fuels) if bus_fuels else 0.0
    avg_bus_co2 = np.mean(bus_co2s) if bus_co2s else 0.0
    avg_non_bus_delay = np.mean(non_bus_delays) if non_bus_delays else 0.0

    return {
        "avg_bus_delay": avg_bus_delay,
        "avg_bus_fuel": avg_bus_fuel / 1e6,       # mg -> kg
        "avg_bus_co2": avg_bus_co2 / 1e6,         # mg -> kg
        "avg_non_bus_delay": avg_non_bus_delay,
        "total_fuel": overall_fuel / 1e6,     # mg -> kg
        "total_co2": overall_co2 / 1e6        # mg -> kg
    }

# -----------------------------------------------------------------------------
# EXPERIMENTAL RUNNER
# -----------------------------------------------------------------------------
def run_monte_carlo_experiments():
    results = []
    random.seed(42)
    runs = 1

    for scale in CONGESTION_LEVELS:
        for seed_idx in range(NUM_MONTE_CARLO):
            random_seed = random.randint(0, 1000)
            
            for key, strat in STRATEGIES.items():
                print("*"*20)
                print(f"Traffic Load {scale}x | Seed {random_seed} | Executing Strategy: {strat['label']}({seed_idx+1}/{NUM_MONTE_CARLO})...")
                print(f"Round #{runs} out of {len(CONGESTION_LEVELS) * NUM_MONTE_CARLO * len(STRATEGIES)}")
                print("*"*20)

                trip_out = f"trip_{key}_s{scale}_r{seed_idx}.xml"

                # Command line invocation enabling SUMO HBEFA emissions
                sumo_cmd = [
                    "sumo", "-c", BASE_SUMO_CFG,
                    "--tripinfo-output", trip_out,
                    "--seed", str(random_seed),
                    "--scale", str(scale),
                    
                    # Enable emissions data for all vehicles
                    "--device.emissions.probability", "1.0",
                    
                    # Suppress output logs and skip XML validation for faster execution
                    "--no-step-log", "true",
                    "--no-warnings", "true",
                    "--duration-log.disable", "true",
                    "--xml-validation", "never",
                ]

                traci.start(sumo_cmd)
                
                # Instantiate logic object per simulation run
                tsp_instance = strat["factory"]()
                step = 0

                try:
                    while traci.simulation.getMinExpectedNumber() > 0:
                        traci.simulationStep()
                        tsp_instance.apply_tsp_logic(traci, step)
                        step += 1
                finally:
                    traci.close()

                # Collect metrics
                data = parse_tripinfo_data(trip_out)
                data.update({
                    "logic": key,
                    "label": strat["label"],
                    "scale": scale,
                    "seed_idx": seed_idx
                })
                results.append(data)


                # Cleanup XML outputs to save disk space
                if os.path.exists(trip_out): os.remove(trip_out)
                runs += 1

    return pd.DataFrame(results)

# -----------------------------------------------------------------------------
# STATISTICAL VISUALIZATION
# -----------------------------------------------------------------------------
def plot_monte_carlo_results(df):
    fig, axes = plt.subplots(2, 2, figsize=(16, 12))
    plt.style.use('seaborn-v0_8-whitegrid' if 'seaborn-v0_8-whitegrid' in plt.style.available else 'default')
    scales = CONGESTION_LEVELS

    # HBEFA Fuel Consumption (Bus only)
    ax1 = axes[0, 0]
    markers = ['o', 's', '^', 'D']
    for idx, (key, strat) in enumerate(STRATEGIES.items()):
        sub_df = df[df['logic'] == key].groupby('scale').agg({'avg_bus_fuel': ['mean', 'std']}).fillna(0)
        ax1.errorbar(scales, sub_df['avg_bus_fuel']['mean'], yerr=sub_df['avg_bus_fuel']['std'], 
                     marker=markers[idx % len(markers)], linewidth=2, capsize=4, label=strat['label'])
    ax1.set_title("Total Bus Fuel Consumption (HBEFA)", fontsize=11, fontweight='bold')
    ax1.set_xlabel("Congestion Scale Factor")
    ax1.set_ylabel("Total Fuel (kg)")
    ax1.legend()

    # Bus Time Loss
    ax2 = axes[0, 1]
    x = np.arange(len(scales))
    width = 0.20

    for idx, (key, strat) in enumerate(STRATEGIES.items()):
        sub_df = df[df['logic'] == key].groupby('scale').agg({'avg_bus_delay': ['mean', 'std']}).fillna(0)
        means = sub_df['avg_bus_delay']['mean']
        stds = sub_df['avg_bus_delay']['std']
        offset = x + (idx - 1.5) * width
        ax2.bar(offset, means, width, yerr=stds, capsize=3, label=strat['label'])

    ax2.set_title("Bus Time Loss / Delay Across Congestion Levels (Mean ± Std)", fontsize=11, fontweight='bold')
    ax2.set_xticks(x)
    ax2.set_xticklabels([f"{s}x Load" for s in scales])
    ax2.set_ylabel("Bus Time Loss / Delay (s)")
    ax2.legend()

    # HBEFA Fuel Consumption (Total System)
    ax3 = axes[1, 0]
    markers = ['o', 's', '^', 'D']
    for idx, (key, strat) in enumerate(STRATEGIES.items()):
        sub_df = df[df['logic'] == key].groupby('scale').agg({'total_fuel': ['mean', 'std']}).fillna(0)
        ax3.errorbar(scales, sub_df['total_fuel']['mean'], yerr=sub_df['total_fuel']['std'], 
                     marker=markers[idx % len(markers)], linewidth=2, capsize=4, label=strat['label'])
    ax3.set_title("Total Network Fuel Consumption (HBEFA)", fontsize=11, fontweight='bold')
    ax3.set_xlabel("Congestion Scale Factor")
    ax3.set_ylabel("Total System Fuel (kg)")
    ax3.legend()

    # HBEFA CO2 Emissions (Total System)
    ax4 = axes[1, 1]
    for idx, (key, strat) in enumerate(STRATEGIES.items()):
        sub_df = df[df['logic'] == key].groupby('scale').agg({'total_co2': ['mean', 'std']}).fillna(0)
        ax4.errorbar(scales, sub_df['total_co2']['mean'], yerr=sub_df['total_co2']['std'], 
                     marker=markers[idx % len(markers)], linestyle='--', linewidth=2, capsize=4, label=strat['label'])
    ax4.set_title("Total Network CO2 Emissions (HBEFA)", fontsize=11, fontweight='bold')
    ax4.set_xlabel("Congestion Scale Factor")
    ax4.set_ylabel("Total System CO2 (kg)")
    ax4.legend()

    plt.tight_layout()
    plt.savefig("tsp_monte_carlo_performance.png", dpi=300)
    plt.show()


if __name__ == "__main__":
    start_time = time.perf_counter()

    df_results = run_monte_carlo_experiments()
    df_results.to_csv("tsp_monte_carlo_results.csv", index=False)
    plot_monte_carlo_results(df_results)

    elapsed_seconds = round(time.perf_counter() - start_time)
    formatted_time = str(timedelta(seconds=elapsed_seconds))
    print(f"Elapsed time: {formatted_time} (HH:MM:SS)")