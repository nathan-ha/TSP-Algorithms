import os
import sys
import xml.etree.ElementTree as ET
import matplotlib.pyplot as plt
import pandas as pd
import numpy as np

# Verify SUMO Environment Setup
if 'SUMO_HOME' in os.environ:
    sys.path.append(os.path.join(os.environ['SUMO_HOME'], 'tools'))
    import traci
else:
    sys.exit("Please declare environment variable 'SUMO_HOME'")

# Import Custom TSP Handlers
from logic_no_tsp import BaselineLogic
from logic_communication_tsp import CommunicationTSP
# Ensure these script files are present in the run directory
try:
    from logic_queue_tsp import QueueTSP
except ImportError:
    QueueTSP = BaselineLogic
try:
    from logic_cloud_tsp import CloudTSP
except ImportError:
    CloudTSP = BaselineLogic

# -----------------------------------------------------------------------------
# MONTE CARLO & SIMULATION CONFIGURATION
# -----------------------------------------------------------------------------
NUM_MONTE_CARLO = 5
CONGESTION_LEVELS = [0.5, 1.0, 1.5]  # Traffic demand scaling factors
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
        "factory": lambda: CommunicationTSP(target_tls=TARGET_TLS, detection_distance=50.0)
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
def parse_fcd_trajectories(fcd_file):
    """Extracts (time, position, speed) trajectory for the bus from FCD output."""
    if not os.path.exists(fcd_file):
        return np.array([]), np.array([]), np.array([])
    
    tree = ET.parse(fcd_file)
    root = tree.getroot()
    times, positions, speeds = [], [], []

    for timestep in root.findall('timestep'):
        t = float(timestep.get('time'))
        for vehicle in timestep.findall('vehicle'):
            vtype = vehicle.get('type', '')
            vid = vehicle.get('id', '')
            # Match bus vehicle type or specific ID prefix
            if 'bus' in vtype.lower() or 'bus' in vid.lower():
                times.append(t)
                positions.append(float(vehicle.get('pos')))
                speeds.append(float(vehicle.get('speed')))

    return np.array(times), np.array(positions), np.array(speeds)


def parse_tripinfo_data(tripinfo_file):
    """Parses tripinfo XML for travel times, delay (timeLoss), HBEFA fuel & emissions."""
    tree = ET.parse(tripinfo_file)
    root = tree.getroot()

    bus_delays, bus_fuels, bus_co2s = [], [], []
    cross_street_delays = []
    overall_fuel, overall_co2 = 0.0, 0.0

    for trip in root.findall('tripinfo'):
        vid = trip.get('id', '')
        vtype = trip.get('vType', '')
        time_loss = float(trip.get('timeLoss'))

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
            cross_street_delays.append(time_loss)

    avg_bus_delay = np.mean(bus_delays) if bus_delays else 0.0
    avg_bus_fuel = np.mean(bus_fuels) if bus_fuels else 0.0
    avg_bus_co2 = np.mean(bus_co2s) if bus_co2s else 0.0
    avg_cross_delay = np.mean(cross_street_delays) if cross_street_delays else 0.0

    return {
        "bus_delay": avg_bus_delay,
        "bus_fuel": avg_bus_fuel / 1e3,       # mg -> g (or mL -> L)
        "bus_co2": avg_bus_co2 / 1e3,         # mg -> g
        "avg_cross_delay": avg_cross_delay,
        "total_fuel": overall_fuel / 1e6,     # mg -> kg (or L)
        "total_co2": overall_co2 / 1e6        # mg -> kg
    }

# -----------------------------------------------------------------------------
# EXPERIMENTAL RUNNER
# -----------------------------------------------------------------------------
def run_monte_carlo_experiments():
    results = []
    sample_trajectories = {}

    for scale in CONGESTION_LEVELS:
        for seed in range(NUM_MONTE_CARLO):
            random_seed = 42 + seed * 10
            
            for key, strat in STRATEGIES.items():
                print(f"[Traffic Load {scale}x | Seed {random_seed}] Executing Strategy: {strat['label']}...")

                fcd_out = f"fcd_{key}_s{scale}_r{seed}.xml"
                trip_out = f"trip_{key}_s{scale}_r{seed}.xml"

                # Command line invocation enabling SUMO HBEFA emissions
                sumo_cmd = [
                    "sumo", "-c", BASE_SUMO_CFG,
                    "--fcd-output", fcd_out,
                    "--tripinfo-output", trip_out,
                    "--seed", str(random_seed),
                    "--scale", str(scale),
                    "--device.emissions.probability", "1.0",
                    "--emissions.volumetric-fuel", "true"
                ]

                traci.start(sumo_cmd)
                
                # Instantiate logic object per simulation run
                tsp_instance = strat["factory"]()
                step = 0

                while traci.simulation.getMinExpectedNumber() > 0:
                    tsp_instance.apply_tsp_logic(traci, step)
                    traci.simulationStep()
                    step += 1

                traci.close()

                # Collect metrics
                data = parse_tripinfo_data(trip_out)
                data.update({
                    "logic": key,
                    "label": strat["label"],
                    "scale": scale,
                    "seed": seed
                })
                results.append(data)

                # Store trajectory sample for 1.0x demand baseline seed 0
                if scale == 1.0 and seed == 0:
                    t, pos, spd = parse_fcd_trajectories(fcd_out)
                    sample_trajectories[key] = (t, pos, spd)

                # Cleanup XML outputs to save disk space
                if os.path.exists(fcd_out): os.remove(fcd_out)
                if os.path.exists(trip_out): os.remove(trip_out)

    return pd.DataFrame(results), sample_trajectories

# -----------------------------------------------------------------------------
# STATISTICAL VISUALIZATION
# -----------------------------------------------------------------------------
def plot_monte_carlo_results(df, trajectories):
    fig, axes = plt.subplots(2, 2, figsize=(16, 12))
    plt.style.use('seaborn-v0_8-whitegrid' if 'seaborn-v0_8-whitegrid' in plt.style.available else 'default')

    # 1. Bus Distance-Time Trajectories (Base 1.0x Load)
    ax1 = axes[0, 0]
    for key, (t, pos, _) in trajectories.items():
        if len(t) > 0:
            ax1.plot(t, pos, label=STRATEGIES[key]["label"], linewidth=2)
    ax1.set_title("Bus Corridor Trajectories (1.0x Congestion)", fontsize=11, fontweight='bold')
    ax1.set_xlabel("Time (s)")
    ax1.set_ylabel("Position along Corridor (m)")
    ax1.legend()

    # 2. Bus Delay Savings vs Cross-Street Delay Penalties
    ax2 = axes[0, 1]
    scales = CONGESTION_LEVELS
    x = np.arange(len(scales))
    width = 0.20

    for idx, (key, strat) in enumerate(STRATEGIES.items()):
        sub_df = df[df['logic'] == key].groupby('scale').agg({'bus_delay': ['mean', 'std']})
        means = sub_df['bus_delay']['mean']
        stds = sub_df['bus_delay']['std']
        offset = x + (idx - 1.5) * width
        ax2.bar(offset, means, width, yerr=stds, capsize=3, label=strat['label'])

    ax2.set_title("Bus Time Loss / Delay Across Congestion Levels (Mean ± Std)", fontsize=11, fontweight='bold')
    ax2.set_xticks(x)
    ax2.set_xticklabels([f"{s}x Load" for s in scales])
    ax2.set_ylabel("Bus Time Loss / Delay (s)")
    ax2.legend()

    # 3. HBEFA Fuel Consumption (Total System)
    ax3 = axes[1, 0]
    markers = ['o', 's', '^', 'D']
    for idx, (key, strat) in enumerate(STRATEGIES.items()):
        sub_df = df[df['logic'] == key].groupby('scale').agg({'total_fuel': ['mean', 'std']})
        ax3.errorbar(scales, sub_df['total_fuel']['mean'], yerr=sub_df['total_fuel']['std'], 
                     marker=markers[idx % len(markers)], linewidth=2, capsize=4, label=strat['label'])
    ax3.set_title("Total Network Fuel Consumption (HBEFA)", fontsize=11, fontweight='bold')
    ax3.set_xlabel("Congestion Scale Factor")
    ax3.set_ylabel("Total System Fuel (kg / L)")
    ax3.legend()

    # 4. HBEFA CO2 Emissions (Total System)
    ax4 = axes[1, 1]
    for idx, (key, strat) in enumerate(STRATEGIES.items()):
        sub_df = df[df['logic'] == key].groupby('scale').agg({'total_co2': ['mean', 'std']})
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
    df_results, trajectories = run_monte_carlo_experiments()
    df_results.to_csv("tsp_monte_carlo_results.csv", index=False)
    plot_monte_carlo_results(df_results, trajectories)