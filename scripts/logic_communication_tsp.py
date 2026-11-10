import traci


class CommunicationTSP:
    def __init__(
        self,
        target_tls="GS_cluster_5910933593_9013582988",
        detection_distance=150.0,
        green_duration=20.0,     
    ):
        self.target_tls = target_tls
        self.detection_distance = detection_distance
        self.green_duration = green_duration

        self.adjusted_tls = {}
        self.yellow_locks = {}
        self.previous_phases = {}

    def find_green_phase_for_lane(self, traci_inst, tlsID, lane_index):
        logics = traci_inst.trafficlight.getAllProgramLogics(tlsID)
        if not logics:
            return None
        phases = logics[0].phases

        for phase_idx, phase in enumerate(phases):
            if lane_index < len(phase.state) and phase.state[lane_index] == "G":
                return phase_idx

        for phase_idx, phase in enumerate(phases):
            if lane_index < len(phase.state) and phase.state[lane_index] == "g":
                return phase_idx

        return None

    def _next_yellow(self, phases, start, desired_phase):
        """Finds the yellow clearance phase between current phase and desired phase."""
        n = len(phases)
        idx = (start + 1) % n
        while idx != desired_phase:
            if "y" in phases[idx].state.lower():
                return idx
            idx = (idx + 1) % n
        return None

    def apply_tsp_phase_change(self, traci_inst, tlsID, current_phase, desired_phase):
        # Green Extension
        if current_phase == desired_phase:
            traci_inst.trafficlight.setPhaseDuration(tlsID, self.green_duration)
            return

        logics = traci_inst.trafficlight.getAllProgramLogics(tlsID)
        if not logics:
            return
        phases = logics[0].phases

        current_state = traci_inst.trafficlight.getRedYellowGreenState(tlsID)
        is_yellow = "y" in current_state.lower()
        waiting_on_yellow = self.yellow_locks.get(tlsID, False)

        # Basically we are doing an green if the bus gets close to the light.
        # The state machine below causes cross-traffic to come to a safe stop by 
        # changing the light to yellow instead of an abrupt red. It then skips straight
        # to whatever phase corresponds to the bus's green light

        # If we didn't force a yellow
        if not waiting_on_yellow:
            # Natural yellow
            if is_yellow:
                self.yellow_locks[tlsID] = True
            # Cross street is green
            elif "G" in current_state or "g" in current_state:
                yellow = self._next_yellow(phases, current_phase, desired_phase)
                if yellow is not None:
                    if tlsID not in self.previous_phases:
                        self.previous_phases[tlsID] = current_phase
                    traci_inst.trafficlight.setPhase(tlsID, yellow)
                    self.yellow_locks[tlsID] = True
                # Red
                else:
                    traci_inst.trafficlight.setPhase(tlsID, desired_phase)
                    traci_inst.trafficlight.setPhaseDuration(tlsID, self.green_duration)
            # Red
            else:
                traci_inst.trafficlight.setPhase(tlsID, desired_phase)
                traci_inst.trafficlight.setPhaseDuration(tlsID, self.green_duration)
        # Forced a yellow light, waiting for it to finish
        else:
            remaining = (
                traci_inst.trafficlight.getNextSwitch(tlsID)
                - traci_inst.simulation.getTime()
            )
            # Once yellow clearance finishes, force green phase and set duration
            if not is_yellow or remaining <= traci_inst.simulation.getDeltaT():
                traci_inst.trafficlight.setPhase(tlsID, desired_phase)
                traci_inst.trafficlight.setPhaseDuration(tlsID, self.green_duration)
                self.yellow_locks[tlsID] = False

    def apply_tsp_logic(self, traci_inst, step):
        buses = [
            veh
            for veh in traci_inst.vehicle.getIDList()
            if "bus" in traci_inst.vehicle.getTypeID(veh).lower()
        ]

        active_tls = set()

        for veh in buses:
            next_tls = traci_inst.vehicle.getNextTLS(veh)
            is_at_stop = traci_inst.vehicle.isStopped(veh)

            if next_tls:
                tlsID, lane_index, distance, _ = next_tls[0]

                if tlsID != self.target_tls or distance > self.detection_distance:
                    continue

                if not is_at_stop:
                    desired_phase = self.find_green_phase_for_lane(
                        traci_inst, tlsID, lane_index
                    )
                    if desired_phase is None:
                        continue

                    current_phase = traci_inst.trafficlight.getPhase(tlsID)
                    active_tls.add(tlsID)
                    self.adjusted_tls[tlsID] = True

                    self.apply_tsp_phase_change(
                        traci_inst, tlsID, current_phase, desired_phase
                    )
                    # Prevent multiple buses from modifying light
                    break

        # Clean up active state tracking when bus completes passage
        for tlsID in list(self.adjusted_tls.keys()):
            if tlsID not in active_tls and not self.yellow_locks.get(tlsID, False):
                if tlsID in self.previous_phases:
                    del self.previous_phases[tlsID]
                del self.adjusted_tls[tlsID]


if __name__ == "__main__":
    CONFIG_FILE = "sumo/osm.sumocfg"
    USE_GUI = True
    sumo_binary = "sumo-gui" if USE_GUI else "sumo"
    traci.start([sumo_binary, "-c", CONFIG_FILE])

    tsp = CommunicationTSP()
    step = 0
    try:
        while traci.simulation.getMinExpectedNumber() > 0:
            traci.simulationStep()
            tsp.apply_tsp_logic(traci, step)
            step += 1
    finally:
        traci.close()
        print(f"Simulation finished in {step} steps.")