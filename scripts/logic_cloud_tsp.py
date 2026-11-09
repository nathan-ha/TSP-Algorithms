import traci

class CloudTSP:
    def __init__(self, target_tls="GS_cluster_5910933593_9013582988", detection_distance=200.0, time_buffer=2.0):
        self.target_tls = target_tls
        self.detection_distance = detection_distance
        self.time_buffer = time_buffer
        self.adjusted_tls = {}

    def find_green_phase_for_lane(self, traci_inst, tlsID, laneIndex):
        """Dynamically finds the correct green phase for a specific bus's lane."""
        logic = traci_inst.trafficlight.getCompleteRedYellowGreenDefinition(tlsID)[0]
        
        # Priority green ('G')
        for phase_idx, phase in enumerate(logic.phases):
            if phase.state[laneIndex] == 'G':
                return phase_idx
                
        # Yielding green ('g')
        for phase_idx, phase in enumerate(logic.phases):
            if phase.state[laneIndex] == 'g':
                return phase_idx
                
        return None

    def apply_tsp_logic(self, traci_inst, step):
        """
        Processes approaching buses via ETA estimation to trigger 
        Early Green or Green Extension on target traffic signals.
        """
        buses = [
            veh for veh in traci_inst.vehicle.getIDList()
            if traci_inst.vehicle.getTypeID(veh) == "bus" or ".0" in veh
        ]

        active_tls = set()
        current_time = traci_inst.simulation.getTime()

        for veh in buses:
            next_tls = traci_inst.vehicle.getNextTLS(veh)
            is_at_stop = traci_inst.vehicle.isStopped(veh)

            if next_tls:
                tlsID, laneIndex, distance, state = next_tls[0]

                if tlsID != self.target_tls:
                    continue

                if distance <= self.detection_distance and not is_at_stop:
                    desired_phase = self.find_green_phase_for_lane(traci_inst, tlsID, laneIndex)

                    if desired_phase is not None:
                        active_tls.add(tlsID)
                        current_phase = traci_inst.trafficlight.getPhase(tlsID)
                        logic = traci_inst.trafficlight.getCompleteRedYellowGreenDefinition(tlsID)[0]
                        current_phase_state = logic.phases[current_phase].state

                        # Calculate ETA to intersection (avoid division by zero)
                        speed = max(traci_inst.vehicle.getSpeed(veh), 1.0) 
                        eta = distance / speed
                        
                        # GREEN EXTENSION
                        if current_phase == desired_phase:
                            if self.adjusted_tls.get(tlsID) != 'ACTIVE':
                                next_switch = traci_inst.trafficlight.getNextSwitch(tlsID)
                                remaining_green = next_switch - current_time
                                
                                if remaining_green < (eta + self.time_buffer):
                                    new_duration = eta + self.time_buffer
                                    traci_inst.trafficlight.setPhaseDuration(tlsID, new_duration)
                                    self.adjusted_tls[tlsID] = 'ACTIVE'

                        # EARLY GREEN (Truncate conflicting green)
                        elif 'G' in current_phase_state or 'g' in current_phase_state:
                            traci_inst.trafficlight.setPhaseDuration(tlsID, 0)
                            self.adjusted_tls[tlsID] = 'TRUNCATED'

        # Release signal controls when bus clears the intersection
        for tlsID in list(self.adjusted_tls.keys()):
            if tlsID not in active_tls:
                del self.adjusted_tls[tlsID]


if __name__ == "__main__":
    CONFIG_FILE = "sumo/osm.sumocfg"
    USE_GUI = True
    sumo_binary = "sumo-gui" if USE_GUI else "sumo"
    traci.start([sumo_binary, "-c", CONFIG_FILE])

    tsp = CloudTSP()
    step = 0
    try:
        while traci.simulation.getMinExpectedNumber() > 0:
            traci.simulationStep()
            tsp.apply_tsp_logic(traci, step)
            step += 1
    finally:
        traci.close()
        print(f"Simulation finished in {step} steps.")