import random
import math
import gzip
import libsumo as traci
import os
import xml.etree.ElementTree as ET
import pandas as pd
import numpy as np


from logic_no_tsp import BaselineLogic
from logic_communication_tsp import CommunicationTSP
from logic_queue_tsp import QueueTSP
from logic_cloud_tsp import CloudTSP


NUM_MONTE_CARLO = 5 # Number of runs done for each algorithm at each congestion level
CONGESTION_LEVELS = [0.5, 1.0, 2.0, 4.0]  # Traffic demand scaling factors
BASE_SUMO_CFG = "sumo/osm.sumocfg"
TARGET_TLS = "GS_cluster_5910933593_9013582988"
TARGET_TLS_NAME = "University Ave. & Iowa Ave."
BUS_APPROACH_DISTANCE = 500.0 # Distance that we consider a bus as "approaching" a light.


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


def _create_bus_invariant_sumocfg(base_cfg, scale):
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


def _get_tls_edge_directions(traci_inst, tls_id):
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


def _get_tls_incoming_edges(traci_inst, tls_id):
    """Find all incoming edge IDs controlled by the target traffic light."""
    controlled_lanes = traci_inst.trafficlight.getControlledLanes(tls_id)
    incoming_edges = set()
    for lane in controlled_lanes:
        if not lane.startswith(":"):
            # Lanes have format "edgeID_X", so cut out X
            edge_id = lane.rsplit("_", 1)[0] if "_" in lane else lane
            incoming_edges.add(edge_id)
    return incoming_edges


def _step_emission_mg(traci_inst, vid, getter_name, step_length):
    """Converts mg/s to mg."""
    val = getattr(traci_inst.vehicle, getter_name)(vid)
    if val is None or val < -1e9:
        return 0.0
    return float(val) * step_length


def run_monte_carlo_experiments():
    """Runs TSP simulations and collects data."""
    results = []
    trajectories = []
    random.seed(42)
    runs = 1

    for scale in CONGESTION_LEVELS:
        cfg_to_use, temp_cfg_files = _create_bus_invariant_sumocfg(BASE_SUMO_CFG, scale)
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
                tls_incoming_edges = _get_tls_incoming_edges(traci, TARGET_TLS)
                tls_edge_directions = _get_tls_edge_directions(traci, TARGET_TLS)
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
                        print("Step", step, end="\r")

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

                                                    allowed_speed = traci.vehicle.getAllowedSpeed(
                                                        vid
                                                    )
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
                                        "approach_direction": tls_edge_directions.get(
                                            approaching_edge
                                        ),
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
                        "avg_bus_fuel": float(np.mean(fuel_vals)) if fuel_vals else 0.0,
                        "avg_bus_co2": float(np.mean(co2_vals)) if co2_vals else 0.0,
                        "total_fuel": float(overall_fuel_mg),
                        "total_co2": float(overall_co2_mg),
                        "avg_bus_NOx": float(np.mean(nox_vals)) if nox_vals else 0.0,
                        "avg_bus_PMx": float(np.mean(pmx_vals)) if pmx_vals else 0.0,
                        "total_bus_NOx": float(np.sum(nox_vals)) if nox_vals else 0.0,
                        "total_bus_PMx": float(np.sum(pmx_vals)) if pmx_vals else 0.0,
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
