import os
import sys
import traci
from collections import defaultdict

if 'SUMO_HOME' in os.environ:
    tools = os.path.join(os.environ['SUMO_HOME'], 'tools')
    sys.path.append(tools)
else:
    sys.exit("Please declare environment variable 'SUMO_HOME'")


TLS_NAME = "GS_cluster_5910933593_9013582988"

Sumo_config = [
    'sumo-gui',
    '-c', 'sumo/osm.sumocfg',
    '--step-length', '0.05',
    '--delay', '100',
    '--lateral-resolution', '0.1'
]

traci.start(Sumo_config)

DETECTION_DISTANCE = 200.0
adjusted_tls = defaultdict(int)  # keep track of adjusted traffic lights to avoid repeated short-cycling
step = 0



def find_green_phase_for_lane(tlsID, laneIndex):
    """
    Dynamically finds the correct green phase for a specific bus's lane.
    """
    logic = traci.trafficlight.getCompleteRedYellowGreenDefinition(tlsID)[0]
    
    # 1. Look for a protected green ('G') for this specific lane
    for phase_idx, phase in enumerate(logic.phases):
        if phase.state[laneIndex] == 'G':
            return phase_idx
            
    # 2. If no protected green exists, look for a yielding green ('g')
    for phase_idx, phase in enumerate(logic.phases):
        if phase.state[laneIndex] == 'g':
            return phase_idx
            
    return None

def get_vehicle_direction(vehicle_id):
    """Determine N-S or E-W direction using vehicle heading angle."""
    angle = traci.vehicle.getAngle(vehicle_id)  # Returns 0-360 degrees
    
    # 315° to 45° (North) or 135° to 225° (South)
    if (315 <= angle <= 360 or 0 <= angle <= 45) or (135 <= angle <= 225):
        direction = 'NS'
    # 45° to 135° (East) or 225° to 315° (West)
    elif (45 < angle < 135) or (225 < angle < 315):
        direction = 'EW'
    else:
        direction = None

    print(f"Vehicle {vehicle_id} heading: {angle:.1f}° -> Direction: {direction}")
    return direction

def process_bus(adjusted_tls, step):
    """
    Identifies buses, applies Early Green or Green Extension,
    and clears tracking when they pass the signal.
    """
    buses = [
        veh for veh in traci.vehicle.getIDList()
        if traci.vehicle.getTypeID(veh) == "bus" or ".0" in veh
    ]

    active_tls = set()
    current_time = traci.simulation.getTime()

    for veh in buses:
        next_tls = traci.vehicle.getNextTLS(veh)
        is_at_stop = traci.vehicle.isStopped(veh)

        if next_tls:
            tlsID, laneIndex, distance, state = next_tls[0]

            if distance <= DETECTION_DISTANCE and not is_at_stop:
                desired_phase = find_green_phase_for_lane(tlsID, laneIndex)

                if desired_phase is not None:
                    active_tls.add(tlsID)
                    current_phase_idx = traci.trafficlight.getPhase(tlsID)
                    logic = traci.trafficlight.getCompleteRedYellowGreenDefinition(tlsID)[0]
                    current_phase_state = logic.phases[current_phase_idx].state

                    # Calculate ETA to intersection (avoid division by zero)
                    speed = max(traci.vehicle.getSpeed(veh), 1.0) 
                    eta = distance / speed
                    
                    # Ensure we aren't repeatedly modifying the same light every single step
                    # unless necessary, to allow natural phase progression.

                    # 1. GREEN EXTENSION
                    if tlsID in adjusted_tls:
                        continue
                    if current_phase_idx == desired_phase:
                        next_switch = traci.trafficlight.getNextSwitch(tlsID)
                        remaining_green = next_switch - current_time
                        
                        # If the light will turn red before the bus gets there (+ a 2s safety buffer)
                        if remaining_green < (eta + 2.0):
                            # Extend the green phase to match ETA
                            new_duration = eta + 2.0
                            traci.trafficlight.setPhaseDuration(tlsID, new_duration)
                            adjusted_tls[tlsID] += 1
                            print(f"[TSP] Green Extension on {tlsID} for bus {veh}. Extended by {new_duration:.1f}s")

                    # 2. EARLY GREEN
                    elif current_phase_idx != desired_phase:
                        # Only truncate if the current phase is a green phase for other traffic
                        # Do NOT truncate yellow ('y', 'Y') or all-red phases to prevent crashes
                        if 'G' in current_phase_state or 'g' in current_phase_state:
                            
                            # Truncating the current green phase forces it to transition to yellow immediately
                            traci.trafficlight.setPhaseDuration(tlsID, 0)
                            adjusted_tls[tlsID] += 1
                            print(f"[TSP] Early Green triggered on {tlsID} for bus {veh}. Conflicting green truncated.")

    # Reset traffic lights when bus has passed
    for tlsID in list(adjusted_tls.keys()):
        if tlsID not in active_tls:
            # Revert back to the default program to resume normal timing
            traci.trafficlight.setProgram(tlsID, traci.trafficlight.getProgram(tlsID))
            adjusted_tls[tlsID] -= 1
            if adjusted_tls[tlsID] <= 0:
                del adjusted_tls[tlsID]
            print(f"[TSP] Bus cleared. Released {tlsID} back to normal operation.")

    return step + 1

# Step 8: Simulation Loop
while traci.simulation.getMinExpectedNumber() > 0:
    traci.simulationStep()
    step = process_bus(adjusted_tls, step)

# Step 9: Close Connection
traci.close()