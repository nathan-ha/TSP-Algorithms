import libsumo as traci


class CommunicationTSP:
    def __init__(
        self,
        target_tls="GS_cluster_5910933593_9013582988",
        detection_distance=300.0,
        time_buffer=2.0,
        max_tsp_duration=15.0,
    ):
        self.target_tls = target_tls
        self.detection_distance = detection_distance
        self.time_buffer = time_buffer
        self.max_tsp_duration = max_tsp_duration

        self.adjusted_tls = {}
        self.previous_phases = {}
        self.yellow_locks = {}

    def find_green_phase_for_lane(self, traci_inst, tlsID, tls_link_index):
        logic = traci_inst.trafficlight.getCompleteRedYellowGreenDefinition(tlsID)[0]
        for phase_idx, phase in enumerate(logic.phases):
            if tls_link_index < len(phase.state) and phase.state[tls_link_index] == "G":
                return phase_idx
        for phase_idx, phase in enumerate(logic.phases):
            if tls_link_index < len(phase.state) and phase.state[tls_link_index] == "g":
                return phase_idx
        return None

    def _next_yellow(self, phases, start):
        n = len(phases)
        for i in range(1, n + 1):
            idx = (start + i) % n
            if "y" in phases[idx].state.lower():
                return idx
        return None

    def is_approaching_stop_before_tls(self, traci_inst, veh, tls_distance):
        """Returns True if the bus has an upcoming stop between its current position and the TLS."""
        next_stops = traci_inst.vehicle.getStops(veh, 1)
        if not next_stops:
            return False

        next_stop = next_stops[0]
        stop_edge = traci_inst.lane.getEdgeID(next_stop.lane)
        stop_distance = traci_inst.vehicle.getDrivingDistance(veh, stop_edge, next_stop.endPos)

        return 0.0 <= stop_distance < tls_distance

    def apply_tsp_phase_change(
        self, traci_inst, tlsID, current_phase, desired_phase, required_duration
    ):
        if current_phase == desired_phase:
            self.yellow_locks[tlsID] = False
            return

        phases = traci_inst.trafficlight.getAllProgramLogics(tlsID)[0].phases
        state = phases[current_phase].state
        is_yellow = "y" in state.lower()
        waiting_on_yellow = self.yellow_locks.get(tlsID, False)

        # Yellow is not locked in yet
        if not waiting_on_yellow:
            if is_yellow:
                self.yellow_locks[tlsID] = True
                self.previous_phases[tlsID] = current_phase
            # Cross street is green -> force yellow transition first
            elif "G" in state or "g" in state:
                yellow = self._next_yellow(phases, current_phase)
                if yellow is not None:
                    self.previous_phases[tlsID] = current_phase
                    traci_inst.trafficlight.setPhase(tlsID, yellow)
                    self.yellow_locks[tlsID] = True
            # Already all-red -> switch directly to desired green and set duration
            else:
                traci_inst.trafficlight.setPhase(tlsID, desired_phase)
                traci_inst.trafficlight.setPhaseDuration(tlsID, required_duration)
        # Previously forced a yellow -> wait until yellow finishes, then activate desired green
        else:
            remaining = (
                traci_inst.trafficlight.getNextSwitch(tlsID) - traci_inst.simulation.getTime()
            )
            if not is_yellow or remaining <= traci_inst.simulation.getDeltaT():
                traci_inst.trafficlight.setPhase(tlsID, desired_phase)
                traci_inst.trafficlight.setPhaseDuration(tlsID, required_duration)
                self.yellow_locks[tlsID] = False

    def apply_tsp_logic(self, traci_inst, step):
        buses = [
            veh
            for veh in traci_inst.vehicle.getIDList()
            if traci_inst.vehicle.getVehicleClass(veh) == "bus"
            or "bus" in traci_inst.vehicle.getTypeID(veh).lower()
        ]

        active_tls = set()
        current_time = traci_inst.simulation.getTime()

        tsp_requests = {}  # tlsID -> (distance, tls_link_index, required_duration)

        for veh in buses:
            next_tls = traci_inst.vehicle.getNextTLS(veh)
            is_at_stop = traci_inst.vehicle.isStopped(veh)

            if next_tls:
                tlsID, tls_link_index, distance, state = next_tls[0]

                if tlsID != self.target_tls:
                    continue

                if (
                    distance <= self.detection_distance
                    and not is_at_stop
                    and not self.is_approaching_stop_before_tls(traci_inst, veh, distance)
                ):
                    effective_speed = max(traci_inst.vehicle.getSpeed(veh), 5.0)
                    eta = distance / effective_speed
                    required_duration = min(eta + self.time_buffer, self.max_tsp_duration)

                    if tlsID not in tsp_requests or distance < tsp_requests[tlsID][0]:
                        tsp_requests[tlsID] = (distance, tls_link_index, required_duration)

        for tlsID, (distance, tls_link_index, required_duration) in tsp_requests.items():
            desired_phase = self.find_green_phase_for_lane(traci_inst, tlsID, tls_link_index)
            if desired_phase is None:
                continue

            active_tls.add(tlsID)
            current_phase = traci_inst.trafficlight.getPhase(tlsID)
            logic = traci_inst.trafficlight.getCompleteRedYellowGreenDefinition(tlsID)[0]
            current_phase_state = logic.phases[current_phase].state

            # Ongoing yellow transition
            if self.yellow_locks.get(tlsID, False) or "y" in current_phase_state.lower():
                self.apply_tsp_phase_change(
                    traci_inst, tlsID, current_phase, desired_phase, required_duration
                )
                self.adjusted_tls[tlsID] = "TRANSITIONING"

            # Green Extension (extends current green if remaining time < bus ETA + buffer)
            elif current_phase == desired_phase:
                next_switch = traci_inst.trafficlight.getNextSwitch(tlsID)
                remaining_green = next_switch - current_time
                if remaining_green < required_duration:
                    traci_inst.trafficlight.setPhaseDuration(tlsID, required_duration)
                    self.adjusted_tls[tlsID] = "ACTIVE"

            # Early Green
            else:
                self.apply_tsp_phase_change(
                    traci_inst, tlsID, current_phase, desired_phase, required_duration
                )
                self.adjusted_tls[tlsID] = "TRUNCATED"

        for tlsID in list(self.adjusted_tls.keys()):
            if tlsID not in active_tls:
                if self.yellow_locks.get(tlsID, False):
                    state = traci_inst.trafficlight.getRedYellowGreenState(tlsID)
                    if "y" not in state.lower():
                        self.yellow_locks[tlsID] = False
                if not self.yellow_locks.get(tlsID, False):
                    self.previous_phases.pop(tlsID, None)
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
