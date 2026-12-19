import libsumo as traci


class QueueTSP:
    def __init__(
        self,
        target_tls="GS_cluster_5910933593_9013582988",
        detection_distance=300.0,
        min_cross_green=8.0,  # Minimum green time before truncating opposing phase
        max_extension=25.0,
        time_to_clear=3.5,
        min_green_time=7.0,
    ):
        self.target_tls = target_tls
        self.detection_distance = detection_distance
        self.min_cross_green = min_cross_green
        self.max_extension = max_extension
        self.time_to_clear = time_to_clear
        self.min_green_time = min_green_time

        self.last_observed_phase = {}
        self.phase_start_time = {}
        self.extension_used = {}
        self.truncated_phases = {}
        self.yellow_locks = {}
        self.adjusted_tls = {}

    def _update_phase_timers(self, traci_inst, tlsID, current_time):
        """Tracks elapsed phase duration and resets the extension budget on phase changes."""
        current_phase = traci_inst.trafficlight.getPhase(tlsID)
        if self.last_observed_phase.get(tlsID) != current_phase:
            self.last_observed_phase[tlsID] = current_phase
            self.phase_start_time[tlsID] = current_time
            self.extension_used[tlsID] = 0.0

    def find_green_phase_for_lane(self, traci_inst, tlsID, tls_link_index):
        """Looks up which signal phase index gives a specific controlled lane (link) a green light"""
        phases = traci_inst.trafficlight.getAllProgramLogics(tlsID)[0].phases
        for idx, phase in enumerate(phases):
            if tls_link_index < len(phase.state) and phase.state[tls_link_index] == "G":
                return idx
        for idx, phase in enumerate(phases):
            if tls_link_index < len(phase.state) and phase.state[tls_link_index] == "g":
                return idx
        return None

    def calculate_queue_clearance_interval(self, traci_inst, bus_id, lane_id, distance):
        """Calculates time needed for both the ahead queue and the bus to clear the stop bar."""
        bus_pos = traci_inst.vehicle.getLanePosition(bus_id)
        lane_vehicles = traci_inst.lane.getLastStepVehicleIDs(lane_id)

        # Count stopped vehicles ahead of the bus on its current lane
        queue_count = 0
        for veh_id in lane_vehicles:
            if veh_id != bus_id:
                veh_pos = traci_inst.vehicle.getLanePosition(veh_id)
                speed = traci_inst.vehicle.getSpeed(veh_id)
                if veh_pos > bus_pos and speed < 0.1:
                    queue_count += 1

        queue_clearance = (queue_count * self.time_to_clear) + self.min_green_time
        effective_speed = max(traci_inst.vehicle.getSpeed(bus_id), 5.0)
        bus_eta_clearance = (distance / effective_speed) + self.min_green_time

        needed_time = max(queue_clearance, bus_eta_clearance)
        return queue_count, needed_time

    def _next_yellow(self, phases, current_phase):
        """Finds the intermediate yellow clearance phase following current_phase."""
        next_idx = (current_phase + 1) % len(phases)
        return next_idx if "y" in phases[next_idx].state.lower() else None

    def is_approaching_stop_before_tls(self, traci_inst, veh, tls_distance):
        """Returns True if the bus has an upcoming stop between its current position and the TLS."""
        next_stops = traci_inst.vehicle.getStops(veh, 1)
        if not next_stops:
            return False
        next_stop = next_stops[0]
        stop_edge = traci_inst.lane.getEdgeID(next_stop.lane)
        stop_distance = traci_inst.vehicle.getDrivingDistance(veh, stop_edge, next_stop.endPos)
        return 0.0 <= stop_distance < tls_distance

    def _transition_to_phase(
        self, traci_inst, tlsID, current_phase, target_phase, record_truncation=True
    ):
        """Safely transitions to target_phase without skipping yellow clearance intervals."""
        if current_phase == target_phase:
            self.yellow_locks[tlsID] = False
            return True

        phases = traci_inst.trafficlight.getAllProgramLogics(tlsID)[0].phases
        state = phases[current_phase].state
        is_yellow = "y" in state.lower()
        waiting_on_yellow = self.yellow_locks.get(tlsID, False)

        if not waiting_on_yellow:
            if is_yellow:
                self.yellow_locks[tlsID] = True
            elif "G" in state or "g" in state:
                yellow = self._next_yellow(phases, current_phase)
                if yellow is not None:
                    if record_truncation and tlsID not in self.truncated_phases:
                        self.truncated_phases[tlsID] = current_phase
                    traci_inst.trafficlight.setPhase(tlsID, yellow)
                    self.yellow_locks[tlsID] = True
            else:
                traci_inst.trafficlight.setPhase(tlsID, target_phase)
                return True
        else:
            remaining = (
                traci_inst.trafficlight.getNextSwitch(tlsID) - traci_inst.simulation.getTime()
            )
            if not is_yellow or remaining <= traci_inst.simulation.getDeltaT():
                traci_inst.trafficlight.setPhase(tlsID, target_phase)
                self.yellow_locks[tlsID] = False
                return True

        return False

    def apply_tsp_logic(self, traci_inst, step):
        tlsID = self.target_tls
        current_time = traci_inst.simulation.getTime()
        dt = traci_inst.simulation.getDeltaT()

        self._update_phase_timers(traci_inst, tlsID, current_time)

        # Prioritize buses that will clear the queue the soonest
        best_request = None  # (needed_time, tls_link_index, queue_length)
        for veh in traci_inst.vehicle.getIDList():
            vtype = traci_inst.vehicle.getTypeID(veh).lower()
            vclass = traci_inst.vehicle.getVehicleClass(veh).lower()
            if "bus" not in vtype and vclass != "bus":
                continue

            next_tls = traci_inst.vehicle.getNextTLS(veh)
            if not next_tls:
                continue

            next_tls_id, tls_link_index, distance, state = next_tls[0]
            if next_tls_id != tlsID:
                continue

            if (
                distance <= self.detection_distance
                and not traci_inst.vehicle.isStopped(veh)
                and not self.is_approaching_stop_before_tls(traci_inst, veh, distance)
            ):
                lane_id = traci_inst.vehicle.getLaneID(veh)
                queue_length, needed_time = self.calculate_queue_clearance_interval(
                    traci_inst, veh, lane_id, distance
                )
                if best_request is None or needed_time < best_request[0]:
                    best_request = (needed_time, tls_link_index, queue_length)

        current_phase = traci_inst.trafficlight.getPhase(tlsID)
        phases = traci_inst.trafficlight.getAllProgramLogics(tlsID)[0].phases
        current_state = phases[current_phase].state
        elapsed_in_phase = current_time - self.phase_start_time.get(tlsID, current_time)
        remaining_in_phase = max(0.0, traci_inst.trafficlight.getNextSwitch(tlsID) - current_time)

        if best_request is not None:
            needed_time, tls_link_index, queue_length = best_request
            desired_phase = self.find_green_phase_for_lane(traci_inst, tlsID, tls_link_index)

            if desired_phase is not None:
                ext_budget_left = max(0.0, self.max_extension - self.extension_used.get(tlsID, 0.0))

                # Finish active yellow transition
                if self.yellow_locks.get(tlsID) or "y" in current_state.lower():
                    self._transition_to_phase(traci_inst, tlsID, current_phase, desired_phase)
                    self.adjusted_tls[tlsID] = "TRANSITIONING"

                elif current_phase == desired_phase:
                    if (
                        remaining_in_phase < needed_time
                        and needed_time <= remaining_in_phase + ext_budget_left
                    ):
                        step_ext = min(dt, ext_budget_left)
                        traci_inst.trafficlight.setPhaseDuration(
                            tlsID, remaining_in_phase + step_ext
                        )
                        self.extension_used[tlsID] = self.extension_used.get(tlsID, 0.0) + step_ext
                        self.adjusted_tls[tlsID] = "EXTENDING"

                else:
                    if (
                        elapsed_in_phase >= self.min_cross_green
                        and needed_time < remaining_in_phase
                    ):
                        self._transition_to_phase(traci_inst, tlsID, current_phase, desired_phase)
                        self.adjusted_tls[tlsID] = "TRUNCATED"

        # Restore previous phase
        else:
            if tlsID in self.truncated_phases and not self.yellow_locks.get(tlsID, False):
                recovery_phase = self.truncated_phases[tlsID]
                if self._transition_to_phase(
                    traci_inst, tlsID, current_phase, recovery_phase, record_truncation=False
                ):
                    del self.truncated_phases[tlsID]
                    self.adjusted_tls.pop(tlsID, None)
            elif not self.yellow_locks.get(tlsID, False):
                self.adjusted_tls.pop(tlsID, None)


if __name__ == "__main__":
    CONFIG_FILE = "sumo/osm.sumocfg"
    USE_GUI = True
    sumo_binary = "sumo-gui" if USE_GUI else "sumo"
    traci.start([sumo_binary, "-c", CONFIG_FILE])

    tsp = QueueTSP()
    step = 0
    try:
        while traci.simulation.getMinExpectedNumber() > 0:
            traci.simulationStep()
            tsp.apply_tsp_logic(traci, step)
            step += 1
    finally:
        traci.close()
        print(f"Simulation finished in {step} steps.")
