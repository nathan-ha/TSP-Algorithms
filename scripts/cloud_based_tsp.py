import traci

TLS_NAME = "GS_cluster_5910933593_9013582988"

Sumo_config = [
    'sumo-gui',
    '-c', 'sumo/osm.sumocfg',
    '--step-length', '0.1',
    '--delay', '0',
    '--lateral-resolution', '0.1'
]

traci.start(Sumo_config)

DETECTION_DISTANCE = 200.0
TIME_BUFFER = 2.0
adjusted_tls = {}  
step = 0


def find_green_phase_for_lane(tlsID, laneIndex):
    """Dynamically finds the correct green phase for a specific bus's lane."""
    logic = traci.trafficlight.getCompleteRedYellowGreenDefinition(tlsID)[0]
    
    # 1. Look for priority green ('G') for this specific lane
    for phase_idx, phase in enumerate(logic.phases):
        if phase.state[laneIndex] == 'G':
            return phase_idx
            
    # 2. Look for yielding green ('g')
    for phase_idx, phase in enumerate(logic.phases):
        if phase.state[laneIndex] == 'g':
            return phase_idx
            
    return None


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
                    
                    # GREEN EXTENSION
                    if current_phase_idx == desired_phase:
                        # If we already preempted or extended, don't continually reset duration
                        if adjusted_tls.get(tlsID) != 'ACTIVE':
                            next_switch = traci.trafficlight.getNextSwitch(tlsID)
                            remaining_green = next_switch - current_time
                            
                            if remaining_green < (eta + TIME_BUFFER):
                                new_duration = eta + TIME_BUFFER
                                traci.trafficlight.setPhaseDuration(tlsID, new_duration)
                                adjusted_tls[tlsID] = 'ACTIVE'
                                print(f"[TSP] Green Extension on {tlsID} for bus {veh}. Extended by {new_duration:.1f}s")

                    # EARLY GREEN
                    else:
                        # If we previously truncated cross-traffic green, check if yellow ended to force bus green
                        if adjusted_tls.get(tlsID) == 'TRUNCATED':
                            # Cross-traffic is no longer Green (it is now Yellow/Red); force desired green phase
                            if 'G' not in current_phase_state and 'g' not in current_phase_state:
                                traci.trafficlight.setPhase(tlsID, desired_phase)
                                new_duration = eta + TIME_BUFFER
                                traci.trafficlight.setPhaseDuration(tlsID, new_duration)
                                adjusted_tls[tlsID] = 'ACTIVE'
                                print(f"[TSP] Switch to desired phase {desired_phase} for bus {veh}.")
                        
                        # If preemption hasn't started yet and cross-traffic is Green, force Yellow step
                        elif tlsID not in adjusted_tls:
                            if 'G' in current_phase_state or 'g' in current_phase_state:
                                traci.trafficlight.setPhaseDuration(tlsID, 0)
                                adjusted_tls[tlsID] = 'TRUNCATED'
                                print(f"[TSP] Early Green triggered on {tlsID} for bus {veh}. Conflicting green truncated.")

    # Reset tracking state when bus clears the detection area / intersection
    for tlsID in list(adjusted_tls.keys()):
        if tlsID not in active_tls:
            del adjusted_tls[tlsID]
            print(f"[TSP] Bus cleared. Released {tlsID} back to normal operation.")

    return step + 1


# Simulation Loop
while traci.simulation.getMinExpectedNumber() > 0:
    traci.simulationStep()
    step = process_bus(adjusted_tls, step)

# Close Connection
traci.close()