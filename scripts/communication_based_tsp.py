import os
import sys
import traci

TLS_NAME = "GS_cluster_5910933593_9013582988"

Sumo_config = [
    'sumo-gui',
    '-c', 'sumo/osm.sumocfg',
    '--step-length', '0.5',
    '--delay', '0',
    '--lateral-resolution', '0.1'
]

traci.start(Sumo_config)

DETECTION_DISTANCE = 50.0
adjusted_tls = {}    # Tracks active intervention per TLS
previous_phases = {} # Stores pre-intervention phase for restoration
step = 0


def find_green_phase_for_lane(tlsID, laneIndex):
    """Dynamically finds the correct green phase for a specific bus's lane."""
    logic = traci.trafficlight.getCompleteRedYellowGreenDefinition(tlsID)[0]
    
    # priority green ('G')
    for phase_idx, phase in enumerate(logic.phases):
        if phase.state[laneIndex] == 'G':
            return phase_idx
            
    # other green ('g')
    for phase_idx, phase in enumerate(logic.phases):
        if phase.state[laneIndex] == 'g':
            return phase_idx
            
    return None


def apply_tsp_phase_change(tlsID, current_phase, desired_phase, adjusted_tls, previous_phases):
    """
    Handles traffic signal preemption.
    Forces cross-street green into yellow clearance, then jumps to target phase.
    """
    if current_phase != desired_phase:
        logic = traci.trafficlight.getCompleteRedYellowGreenDefinition(tlsID)[0]
        current_phase_state = logic.phases[current_phase].state
        
        # If cross-traffic is green and we haven't initiated preemption yet
        if ('G' in current_phase_state or 'g' in current_phase_state) and not adjusted_tls.get(tlsID, False):
            previous_phases[tlsID] = current_phase
            traci.trafficlight.setPhaseDuration(tlsID, 0)
            adjusted_tls[tlsID] = True
        # # If yellow clearance finished, jump directly to desired phase
        # elif adjusted_tls.get(tlsID, False):
        #     traci.trafficlight.setPhase(tlsID, desired_phase)


def process_bus(adjusted_tls, previous_phases, step):
    """
    Identifies buses, forces green phase for approaching buses,
    and releases control when they clear the intersection.
    """
    buses = [
        veh for veh in traci.vehicle.getIDList()
        if traci.vehicle.getTypeID(veh) == "bus"
    ]

    active_tls = set()

    for veh in buses:
        # the next light on bus route
        next_tls = traci.vehicle.getNextTLS(veh)
        is_at_stop = traci.vehicle.isStopped(veh)

        if next_tls:
            tlsID, laneIndex, distance, state = next_tls[0]

            if distance <= DETECTION_DISTANCE and not is_at_stop:
                desired_phase = find_green_phase_for_lane(tlsID, laneIndex)
                if desired_phase is None:
                    continue

                current_phase = traci.trafficlight.getPhase(tlsID)
                active_tls.add(tlsID)

                apply_tsp_phase_change(tlsID, current_phase, desired_phase, adjusted_tls, previous_phases)

    # Release traffic lights when bus passes
    for tlsID in list(adjusted_tls.keys()):
        if tlsID not in active_tls:
            # Restore previous phase if recorded safely
            if tlsID in previous_phases:
                current_phase = traci.trafficlight.getPhase(tlsID)
                apply_tsp_phase_change(tlsID, current_phase, previous_phases[tlsID], adjusted_tls, previous_phases)
                del previous_phases[tlsID]
            del adjusted_tls[tlsID]
            print(f"[TSP] Bus cleared. Released traffic light {tlsID} back to normal operation.")

    step += 1
    return step

# Simulation Loop
while traci.simulation.getMinExpectedNumber() > 0:
    traci.simulationStep()
    step = process_bus(adjusted_tls, previous_phases, step)

# Close Connection
traci.close()