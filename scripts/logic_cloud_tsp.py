import traci


class CloudTSP:
    def __init__(
        self,
        target_tls="GS_cluster_5910933593_9013582988",
        detection_distance=300.0,
        time_buffer=2.0,
    ):
        self.target_tls = target_tls
        self.detection_distance = detection_distance
        self.time_buffer = time_buffer

        self.adjusted_tls = {}
        self.yellow_locks = {}  # Tracks forced yellow phases
        self.previous_phases = {}

    def find_green_phase_for_lane(self, traci_inst, tlsID, laneIndex):
        """Dynamically finds the correct green phase for a specific bus's lane."""
        logic = traci_inst.trafficlight.getCompleteRedYellowGreenDefinition(tlsID)[0]

        for phase_idx, phase in enumerate(logic.phases):
            if phase.state[laneIndex] == "G":
                return phase_idx

        for phase_idx, phase in enumerate(logic.phases):
            if phase.state[laneIndex] == "g":
                return phase_idx

        return None

    def _next_yellow(self, phases, current_phase):
        """Finds the intermediate yellow clearance phase following current_phase."""
        num_phases = len(phases)
        next_idx = (current_phase + 1) % num_phases
        if "y" in phases[next_idx].state.lower():
            return next_idx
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
        self, traci_inst, tlsID, current_phase, desired_phase, clearance_duration
    ):
        if current_phase == desired_phase:
            self.yellow_locks[tlsID] = (
                False  # [ADDED] Ensure yellow lock clears once green is reached
            )
            traci_inst.trafficlight.setPhaseDuration(tlsID, clearance_duration)
            return

        phases = traci_inst.trafficlight.getAllProgramLogics(tlsID)[0].phases
        state = phases[current_phase].state
        is_yellow = "y" in state.lower()
        waiting_on_yellow = self.yellow_locks.get(tlsID, False)

        # Yellow was not forced
        if not waiting_on_yellow:
            # Prevent current yellow from being skipped
            if is_yellow:
                self.yellow_locks[tlsID] = True
            # Cross street is green, force it to be yellow
            elif "G" in state or "g" in state:
                yellow = self._next_yellow(phases, current_phase)
                if yellow is not None:
                    if tlsID not in self.previous_phases:
                        self.previous_phases[tlsID] = current_phase
                    traci_inst.trafficlight.setPhase(tlsID, yellow)
                    self.yellow_locks[tlsID] = True
            # Red light, no need to force a yellow
            else:
                traci_inst.trafficlight.setPhase(tlsID, desired_phase)
                traci_inst.trafficlight.setPhaseDuration(tlsID, clearance_duration)
        # We already forced a yellow
        else:
            remaining = (
                traci_inst.trafficlight.getNextSwitch(tlsID) - traci_inst.simulation.getTime()
            )
            # If Yellow finished or is about to finish, force a green light
            if not is_yellow or remaining <= traci_inst.simulation.getDeltaT():
                traci_inst.trafficlight.setPhase(tlsID, desired_phase)
                traci_inst.trafficlight.setPhaseDuration(tlsID, clearance_duration)
                self.yellow_locks[tlsID] = False

    def apply_tsp_logic(self, traci_inst, step):
        """
        Processes approaching buses via ETA estimation to trigger
        Early Green or Green Extension.
        """
        buses = [
            veh
            for veh in traci_inst.vehicle.getIDList()
            if traci_inst.vehicle.getTypeID(veh) == "bus"
            or traci_inst.vehicle.getVehicleClass(veh) == "bus"
        ]

        active_tls = set()
        current_time = traci_inst.simulation.getTime()

        # Gather the highest-priority bus request per intersection
        tsp_requests = {}  # tlsID -> (distance, tls_link_index, required_duration)

        for veh in buses:
            next_tls = traci_inst.vehicle.getNextTLS(veh)
            if not next_tls:
                continue

            tlsID, tls_link_index, distance, state = next_tls[0]

            if tlsID != self.target_tls:
                continue

            # Do not trigger TSP if the bus is stopped OR approaching a bus stop before the TLS
            if (
                distance <= self.detection_distance
                and not traci_inst.vehicle.isStopped(veh)
                and not self.is_approaching_stop_before_tls(traci_inst, veh, distance)
            ):
                effective_speed = max(traci_inst.vehicle.getSpeed(veh), 5.0)
                eta = distance / effective_speed
                required_duration = min(
                    eta + self.time_buffer, getattr(self, "max_tsp_duration", 20.0)
                )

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

            # Handle ongoing yellow/all-red transitions
            if self.yellow_locks.get(tlsID) or "y" in current_phase_state.lower():
                self.apply_tsp_phase_change(
                    traci_inst, tlsID, current_phase, desired_phase, required_duration
                )
                self.adjusted_tls[tlsID] = "TRANSITIONING"

            # Green Extension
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

        # Release signal controls only when bus clears AND yellow clearance lock is released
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
