import traci


class CloudTSP:
    def __init__(
        self,
        target_tls="GS_cluster_5910933593_9013582988",
        detection_distance=500.0,
        time_buffer=2.0,
        max_green_extension=30.0,
    ):
        self.target_tls = target_tls
        self.detection_distance = detection_distance
        self.time_buffer = time_buffer
        self.max_green_extension = max_green_extension

        self.adjusted_tls = {}
        self.yellow_locks = {}

    def find_green_phase_for_lane(self, traci_inst, tlsID, lane_index):
        """Finds the phase index with green ('G' or 'g') for the given signal link index."""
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

    def _find_yellow_phase(self, phases, current_phase, desired_phase):
        """Finds the yellow clearance phase between current_phase and desired_phase."""
        num_phases = len(phases)
        idx = (current_phase + 1) % num_phases

        while idx != desired_phase:
            if "y" in phases[idx].state.lower():
                return idx
            idx = (idx + 1) % num_phases

        return None

    def apply_tsp_phase_change(
        self, traci_inst, tlsID, current_phase, desired_phase, clearance_duration
    ):
        if current_phase == desired_phase:
            traci_inst.trafficlight.setPhaseDuration(tlsID, clearance_duration)
            return

        logics = traci_inst.trafficlight.getAllProgramLogics(tlsID)
        if not logics:
            return
        phases = logics[0].phases

        current_state = traci_inst.trafficlight.getRedYellowGreenState(tlsID)
        is_yellow = "y" in current_state.lower()
        waiting_on_yellow = self.yellow_locks.get(tlsID, False)

        # Basically we are doing an early green if the bus gets close to the light.
        # The state machine below causes cross-traffic to come to a safe stop by 
        # changing the light to yellow instead of an abrupt red. It then skips straight
        # to whatever phase corresponds to the bus's green light

        # We didn't force a yellow
        if not waiting_on_yellow:
            # Natural yellow
            if is_yellow:
                self.yellow_locks[tlsID] = True
            # Cross street is green
            elif "G" in current_state or "g" in current_state:
                yellow = self._find_yellow_phase(phases, current_phase, desired_phase)
                if yellow is not None:
                    traci_inst.trafficlight.setPhase(tlsID, yellow)
                    self.yellow_locks[tlsID] = True
                # Red
                else:
                    traci_inst.trafficlight.setPhase(tlsID, desired_phase)
                    traci_inst.trafficlight.setPhaseDuration(tlsID, clearance_duration)
            # Red
            else:
                traci_inst.trafficlight.setPhase(tlsID, desired_phase)
                traci_inst.trafficlight.setPhaseDuration(tlsID, clearance_duration)
        # Forced a yellow light, waiting for it to finish
        else:
            remaining = (
                traci_inst.trafficlight.getNextSwitch(tlsID)
                - traci_inst.simulation.getTime()
            )
            if not is_yellow or remaining <= traci_inst.simulation.getDeltaT():
                traci_inst.trafficlight.setPhase(tlsID, desired_phase)
                traci_inst.trafficlight.setPhaseDuration(tlsID, clearance_duration)
                self.yellow_locks[tlsID] = False

    def apply_tsp_logic(self, traci_inst, step):
        """Processes approaching buses via ETA estimation to trigger Early Green or Green Extension."""
        buses = [
            veh
            for veh in traci_inst.vehicle.getIDList()
            if traci_inst.vehicle.getTypeID(veh) == "bus" or ".0" in veh
        ]

        active_tls = set()
        current_time = traci_inst.simulation.getTime()

        for veh in buses:
            next_tls = traci_inst.vehicle.getNextTLS(veh)
            is_at_stop = traci_inst.vehicle.isStopped(veh)

            if next_tls:
                tlsID, tls_index, distance, _ = next_tls[0]

                if tlsID != self.target_tls:
                    continue

                if distance <= self.detection_distance and not is_at_stop:
                    desired_phase = self.find_green_phase_for_lane(
                        traci_inst, tlsID, tls_index
                    )

                    if desired_phase is not None:
                        active_tls.add(tlsID)
                        current_phase = traci_inst.trafficlight.getPhase(tlsID)
                        current_state = traci_inst.trafficlight.getRedYellowGreenState(
                            tlsID
                        )

                        speed = traci_inst.vehicle.getSpeed(veh)
                        # Assume default travel speed if bus is queued/stopped to avoid excessive ETA values
                        effective_speed = speed if speed >= 1.0 else 5.0
                        eta = distance / effective_speed

                        required_duration = min(
                            eta + self.time_buffer, self.max_green_extension
                        )

                        # Ongoing or forced yellow phase transition
                        if self.yellow_locks.get(tlsID) or "y" in current_state.lower():
                            self.apply_tsp_phase_change(
                                traci_inst,
                                tlsID,
                                current_phase,
                                desired_phase,
                                required_duration,
                            )
                            self.adjusted_tls[tlsID] = "TRANSITIONING"

                        # Green Extension
                        elif current_phase == desired_phase:
                            next_switch = traci_inst.trafficlight.getNextSwitch(tlsID)
                            remaining_green = next_switch - current_time

                            if remaining_green < required_duration:
                                traci_inst.trafficlight.setPhaseDuration(
                                    tlsID, required_duration
                                )
                            self.adjusted_tls[tlsID] = "ACTIVE"

                        # Early Green
                        elif "G" in current_state or "g" in current_state:
                            self.apply_tsp_phase_change(
                                traci_inst,
                                tlsID,
                                current_phase,
                                desired_phase,
                                required_duration,
                            )
                            self.adjusted_tls[tlsID] = "TRUNCATED"

                        # Only allow first bus to modify TLS
                        break

        # Release signal control once bus clears and yellow lock is released
        for tlsID in list(self.adjusted_tls.keys()):
            if tlsID not in active_tls and not self.yellow_locks.get(tlsID, False):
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
