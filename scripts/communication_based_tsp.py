import os
import sys
import traci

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

DETECTION_DISTANCE = 50.0
adjusted_tls = {}  # keep track of adjusted traffic lights to avoid repeated short-cycling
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
    Identifies buses, forces/holds green phase for approaching buses,
    and clears tracking when they pass the signal.
    """
    # Filter active buses in network
    buses = [
        veh for veh in traci.vehicle.getIDList()
        if traci.vehicle.getTypeID(veh) == "bus" or ".0" in veh
    ]

    active_tls = set()

    for veh in buses:
        next_tls = traci.vehicle.getNextTLS(veh)
        is_at_stop = traci.vehicle.isStopped(veh)

        if next_tls:
            # Extract tlsID and laneIndex directly from the bus's route
            tlsID, laneIndex, distance, state = next_tls[0]

            # Check if bus is within detection distance and if it's not at a bus stop
            if distance <= DETECTION_DISTANCE and not is_at_stop:
                # find the exact phase needed for this bus's lane
                desired_phase = find_green_phase_for_lane(tlsID, laneIndex)
                if desired_phase is not None:
                    current_phase = traci.trafficlight.getPhase(tlsID)
                    active_tls.add(tlsID)

                    # Only intervene if the light is NOT currently green for the bus
                    # and we haven't already adjusted the light
                    if tlsID in adjusted_tls:
                        continue
                    if current_phase != desired_phase:
                        logic = traci.trafficlight.getCompleteRedYellowGreenDefinition(tlsID)[0]
                        current_phase_state = logic.phases[current_phase].state
                        # If the current phase is Green for cross-traffic, cut it to 0
                        # This safely and immediately forces SUMO into the yellow clearance phase
                        if 'G' in current_phase_state or 'g' in current_phase_state:
                            traci.trafficlight.setPhaseDuration(tlsID, 0)
                            adjusted_tls[tlsID] = True
                            print(f"[TSP] Bus {veh} detected. Forcing {tlsID} to yellow clearance.")

    # Reset traffic lights when bus has passed
    for tlsID in list(adjusted_tls.keys()):
        if tlsID not in active_tls:
            del adjusted_tls[tlsID]
            print(f"[TSP] Bus cleared. Released traffic light {tlsID} back to normal operation.")

    step += 1
    return step

# Step 8: Simulation Loop
while traci.simulation.getMinExpectedNumber() > 0:
    traci.simulationStep()
    step = process_bus(adjusted_tls, step)

# Step 9: Close Connection
traci.close()