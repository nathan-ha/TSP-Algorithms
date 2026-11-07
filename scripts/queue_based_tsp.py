import os
import sys
import traci

TLS_NAME = "GS_cluster_5910933593_9013582988"

Sumo_config = [
    'sumo-gui',
    '-c', 'sumo/osm.sumocfg',
    '--step-length', '0.1',
    '--delay', '0',
]

traci.start(Sumo_config)

DETECTION_DISTANCE = 50.0
TIME_TO_CLEAR = 3.5   # seconds per vehicle to clear
STARTUP_LOST_TIME = 2.5    # seconds start-up lost time for queue startup
MIN_GREEN_TIME = 5.0       # minimum baseline green time

adjusted_tls = {}     # Tracks active intervention per TLS
previous_phases = {}  # Stores pre-intervention phase for restoration
step = 0


def find_green_phase_for_lane(tlsID, laneIndex):
    """Dynamically finds the correct green phase for a specific bus's lane."""
    logic = traci.trafficlight.getCompleteRedYellowGreenDefinition(tlsID)[0]
    
    # Priority green ('G')
    for phase_idx, phase in enumerate(logic.phases):
        if phase.state[laneIndex] == 'G':
            return phase_idx
            
    # Standard green ('g')
    for phase_idx, phase in enumerate(logic.phases):
        if phase.state[laneIndex] == 'g':
            return phase_idx
            
    return None


def calculate_queue_clearance_interval(bus_id, lane_id):
    """
    Queue-Aware Perception: Counts vehicles queued ahead of the bus 
    and estimates dynamic green time required for clearing.
    """
    bus_pos = traci.vehicle.getLanePosition(bus_id)
    lane_vehicles = traci.lane.getLastStepVehicleIDs(lane_id)
    
    # Count stopped/queued vehicles ahead of the bus in the same lane
    queue_count = 0
    for veh_id in lane_vehicles:
        if veh_id != bus_id:
            veh_pos = traci.vehicle.getLanePosition(veh_id)
            speed = traci.vehicle.getSpeed(veh_id)
            # Vehicle is ahead of the bus and halted (speed < 0.1 m/s)
            if veh_pos > bus_pos and speed < 0.1:
                queue_count += 1
                
    # Dynamic clearance interval calculation
    clearance_interval = STARTUP_LOST_TIME + (queue_count * TIME_TO_CLEAR) + MIN_GREEN_TIME
    return queue_count, clearance_interval


def _next_yellow(phases, start):
    """First phase after `start` that contains a yellow."""
    n = len(phases)
    for i in range(1, n + 1):
        idx = (start + i) % n
        if 'y' in phases[idx].state.lower():
            return idx
    return None

def _jump_to_green(tlsID, desired_phase, green_time):
    traci.trafficlight.setPhase(tlsID, desired_phase)
    traci.trafficlight.setPhaseDuration(tlsID, green_time)

def apply_tsp_phase_change(tlsID, current_phase, desired_phase, clearance_duration):
    if current_phase == desired_phase:
        adjusted_tls[tlsID] = False
        return

    phases = traci.trafficlight.getAllProgramLogics(tlsID)[0].phases
    state = phases[current_phase].state
    is_yellow = 'y' in state.lower()
    waiting_on_yellow = adjusted_tls.get(tlsID, False)

    if not waiting_on_yellow:
        if is_yellow:
            adjusted_tls[tlsID] = True
            previous_phases[tlsID] = current_phase
        elif 'G' in state or 'g' in state:
            yellow = _next_yellow(phases, current_phase)
            if yellow is not None:
                previous_phases[tlsID] = current_phase
                traci.trafficlight.setPhase(tlsID, yellow)
                adjusted_tls[tlsID] = True
        else:
            _jump_to_green(tlsID, desired_phase, clearance_duration)
    else:
        remaining = traci.trafficlight.getNextSwitch(tlsID) - traci.simulation.getTime()
        if not is_yellow or remaining <= traci.simulation.getDeltaT():
            _jump_to_green(tlsID, desired_phase, clearance_duration)
            adjusted_tls[tlsID] = False


def process_bus(adjusted_tls, previous_phases, step):
    """
    Identifies buses, evaluates queued traffic, forces green phase with dynamic duration,
    and releases control when buses clear the intersection.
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

            if tlsID != TLS_NAME:
                continue

            lane_id = traci.vehicle.getLaneID(veh)

            if distance <= DETECTION_DISTANCE and not is_at_stop:
                desired_phase = find_green_phase_for_lane(tlsID, laneIndex)
                if desired_phase is None:
                    continue

                queue_length, clearance_duration = calculate_queue_clearance_interval(veh, lane_id)

                current_phase = traci.trafficlight.getPhase(tlsID)
                active_tls.add(tlsID)

                apply_tsp_phase_change(
                    tlsID, 
                    current_phase, 
                    desired_phase, 
                    clearance_duration
                )

    # Release traffic lights when bus passes
    for tlsID in list(adjusted_tls.keys()):
        if tlsID not in active_tls:
            if tlsID in previous_phases:
                current_phase = traci.trafficlight.getPhase(tlsID)
                apply_tsp_phase_change(tlsID, current_phase, previous_phases[tlsID], 2.0)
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