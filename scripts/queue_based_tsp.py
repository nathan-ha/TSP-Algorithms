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

# Dictionary to keep track of adjusted traffic lights to avoid repeated short-cycling
adjusted_tls = {} 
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

def process_bus(adjusted_tls, step):
    """
    Identifies buses, evaluates queues ahead of them, forces green 
    proactively to flush traffic, and clears tracking when they pass.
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

        if next_tls and not is_at_stop:
            # Extract tlsID and laneIndex directly from the bus's route
            tlsID, laneIndex, distance_to_stopline, state = next_tls[0]
            
            # Get the ID of the lane the bus is currently driving on
            current_lane = traci.vehicle.getLaneID(veh)
            
            # Ignore if the bus is currently inside an intersection (internal lanes start with ':')
            if not current_lane or current_lane.startswith(":"):
                continue

            # --- QUEUE-AWARE LOGIC ---
            # 1. Check how many vehicles are currently stopped on this lane
            queued_vehicles = traci.lane.getLastStepHaltingNumber(current_lane)
            
            # 2. Estimate queue metrics
            # Assume each queued vehicle takes up ~7.5 meters of physical space
            queue_physical_length = queued_vehicles * 7.5
            
            # Assume each queued vehicle needs ~2.5 seconds to start moving and clear the intersection
            estimated_clearance_time = queued_vehicles * 2.5 
            
            # 3. Calculate bus ETA to the BACK of the queue (not the stop line)
            # Avoid division by zero by setting a minimum speed of 0.1 m/s
            current_speed = max(traci.vehicle.getSpeed(veh), 0.1)
            distance_to_queue_back = max(0, distance_to_stopline - queue_physical_length)
            eta_to_queue_back = distance_to_queue_back / current_speed

            # 4. Trigger Priority if the bus is going to hit the queue before it clears
            # (Adding a 5-second buffer to ensure the light is green before they arrive)
            if eta_to_queue_back <= (estimated_clearance_time + 5.0):
                
                desired_phase = find_green_phase_for_lane(tlsID, laneIndex)
                
                if desired_phase is not None:
                    current_phase = traci.trafficlight.getPhase(tlsID)
                    active_tls.add(tlsID)

                    # Only intervene if we haven't already adjusted this light
                    if tlsID in adjusted_tls:
                        continue
                        
                    if current_phase != desired_phase:
                        logic = traci.trafficlight.getCompleteRedYellowGreenDefinition(tlsID)[0]
                        current_phase_state = logic.phases[current_phase].state
                        
                        # If cross-traffic is currently green, safely truncate it to 0
                        # This immediately forces SUMO into the yellow clearance phase to start the flush
                        if 'G' in current_phase_state or 'g' in current_phase_state:
                            traci.trafficlight.setPhaseDuration(tlsID, 0)
                            adjusted_tls[tlsID] = True
                            print(f"\n[TSP] Bus {veh} incoming.")
                            print(f"      Queue size: {queued_vehicles} vehicles ({queue_physical_length}m).")
                            print(f"      ETA to queue: {eta_to_queue_back:.1f}s. Clearance needs: {estimated_clearance_time:.1f}s.")
                            print(f"      Action: Flushing intersection {tlsID} now.")

    # Reset traffic lights when bus has passed
    for tlsID in list(adjusted_tls.keys()):
        if tlsID not in active_tls:
            del adjusted_tls[tlsID]
            print(f"[TSP] Bus cleared. Released traffic light {tlsID} back to normal operation.")

    step += 1
    return step

# Simulation Loop
while traci.simulation.getMinExpectedNumber() > 0:
    traci.simulationStep()
    step = process_bus(adjusted_tls, step)

# Close Connection
traci.close()