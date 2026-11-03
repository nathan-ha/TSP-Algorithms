import copy
import os
import sys
import traci

TLS_NAME = "GS_cluster_5910933593_9013582988"

Sumo_config = [
    'sumo-gui',
    '-c', 'sumo/osm.sumocfg',
    '--step-length', '0.25',
    '--delay', '0',
    '--lateral-resolution', '0.1'
]

traci.start(Sumo_config)

DETECTION_DISTANCE = 50.0
adjusted_tls = {}     # Tracks active intervention per TLS
previous_phases = {}  # Stores pre-intervention phase index
logic_backup = {}     # Stores copy of original Logic definitions
step = 0


def find_green_phase_for_lane(tlsID, laneIndex):
    """Dynamically finds the correct green phase for a specific bus's lane."""
    logic = traci.trafficlight.getCompleteRedYellowGreenDefinition(tlsID)[0]
    
    # Priority green ('G')
    for phase_idx, phase in enumerate(logic.phases):
        if phase.state[laneIndex] == 'G':
            return phase_idx
            
    # Priority green ('g')
    for phase_idx, phase in enumerate(logic.phases):
        if phase.state[laneIndex] == 'g':
            return phase_idx
            
    return None


def _next_yellow(phases, start):
    """First phase after `start` that contains a yellow."""
    n = len(phases)
    for i in range(1, n + 1):
        idx = (start + i) % n
        if 'y' in phases[idx].state.lower():
            return idx
    return None

def apply_tsp_phase_change(tlsID, current_phase, desired_phase):
    if current_phase == desired_phase:
        adjusted_tls[tlsID] = False   # arrived, release
        return

    phases = traci.trafficlight.getAllProgramLogics(tlsID)[0].phases
    state = phases[current_phase].state
    is_yellow = 'y' in state.lower()
    waiting_on_yellow = adjusted_tls.get(tlsID, False)

    if not waiting_on_yellow:
        if is_yellow:
            # Already clearing, just wait for it to end
            adjusted_tls[tlsID] = True
            previous_phases[tlsID] = current_phase
        elif 'G' in state or 'g' in state:
            # Green: skip to its yellow, then wait
            yellow = _next_yellow(phases, current_phase)
            if yellow is not None:
                previous_phases[tlsID] = current_phase
                traci.trafficlight.setPhase(tlsID, yellow)
                adjusted_tls[tlsID] = True
        else:
            # All-red / already safe: jump immediately
            traci.trafficlight.setPhase(tlsID, desired_phase)
    else:
        # Jump as the yellow finishes (within one sim step)
        remaining = traci.trafficlight.getNextSwitch(tlsID) - traci.simulation.getTime()
        if not is_yellow or remaining <= traci.simulation.getDeltaT():
            traci.trafficlight.setPhase(tlsID, desired_phase)
            adjusted_tls[tlsID] = False



def process_bus(step):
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

                apply_tsp_phase_change(tlsID, current_phase, desired_phase)

    for tlsID in list(adjusted_tls.keys()):
        if tlsID not in active_tls:
            # 2. Reset tracking variables
            if tlsID in previous_phases:
                del previous_phases[tlsID]
            
            del adjusted_tls[tlsID]
            print(f"[TSP] Bus cleared. Released traffic light {tlsID} back to normal operation.")

    return step + 1


# Simulation Loop
while traci.simulation.getMinExpectedNumber() > 0:
    traci.simulationStep()
    step = process_bus(step)

traci.close()