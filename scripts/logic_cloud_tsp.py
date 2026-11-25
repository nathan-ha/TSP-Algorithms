import libsumo as traci


class CloudTSP:
    def __init__(
        self,
        target_tls="GS_cluster_5910933593_9013582988",
        detection_distance=300.0,
        min_cross_green=8.0,          # Minimum green time (s) before truncating an opposing phase
        max_extension_per_cycle=15.0, # Hard cap on extra green time (s) per phase
        lead_time=8.0,            # Only truncate opposing phase when bus is <= 8s away
        time_buffer=2.0,
    ):
        self.target_tls = target_tls
        self.detection_distance = detection_distance
        self.min_cross_green = min_cross_green
        self.max_extension_per_cycle = max_extension_per_cycle
        self.lead_time = lead_time
        self.time_buffer = time_buffer

        self.last_observed_phase = {}
        self.phase_start_time = {}
        self.extension_used = {}
        self.yellow_locks = {}
        self.truncated_phases = {}
        self.adjusted_tls = {}

    def _update_phase_timers(self, traci_inst, tlsID, current_time):
        """Tracks elapsed phase duration and resets the extension budget on phase changes."""
        current_phase = traci_inst.trafficlight.getPhase(tlsID)
        if self.last_observed_phase.get(tlsID) != current_phase:
            self.last_observed_phase[tlsID] = current_phase
            self.phase_start_time[tlsID] = current_time
            self.extension_used[tlsID] = 0.0

    def find_green_phase_for_lane(self, traci_inst, tlsID, laneIndex):
        """Finds the protected ('G') or permissive ('g') green phase for the bus's link."""
        phases = traci_inst.trafficlight.getAllProgramLogics(tlsID)[0].phases
        for idx, phase in enumerate(phases):
            if phase.state[laneIndex] == "G":
                return idx
        for idx, phase in enumerate(phases):
            if phase.state[laneIndex] == "g":
                return idx
        return None

    def _next_yellow(self, phases, current_phase):
        """Finds the intermediate yellow clearance phase following current_phase."""
        next_idx = (current_phase + 1) % len(phases)
        return next_idx if "y" in phases[next_idx].state.lower() else None

    def is_approaching_stop_before_tls(self, traci_inst, veh, tls_distance):
        """Returns True if the bus has an upcoming bus stop between itself and the TLS."""
        next_stops = traci_inst.vehicle.getStops(veh, 1)
        if not next_stops:
            return False

        next_stop = next_stops[0]
        stop_edge = traci_inst.lane.getEdgeID(next_stop.lane)
        stop_distance = traci_inst.vehicle.getDrivingDistance(veh, stop_edge, next_stop.endPos)
        return 0.0 <= stop_distance < tls_distance

    def _estimate_eta(self, traci_inst, veh, distance):
        """Estimates bus arrival time factoring in lane speed and downstream queue clearance."""
        lane_id = traci_inst.vehicle.getLaneID(veh)
        speed = traci_inst.vehicle.getSpeed(veh)
        allowed_speed = max(traci_inst.lane.getMaxSpeed(lane_id), 8.0)
        blend_speed = max(0.5 * speed + 0.5 * allowed_speed, 4.0)

        # assuming ~ 2 seconds per vehicle to clear intersection 
        halting_ahead = traci_inst.lane.getLastStepHaltingNumber(lane_id)
        return (distance / blend_speed) + (halting_ahead * 2.0)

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

        # Find the closest approaching bus (by ETA) to target_tls
        best_request = None  # (eta, tls_link_index)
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
                eta = self._estimate_eta(traci_inst, veh, distance)
                if best_request is None or eta < best_request[0]:
                    best_request = (eta, tls_link_index)

        current_phase = traci_inst.trafficlight.getPhase(tlsID)
        phases = traci_inst.trafficlight.getAllProgramLogics(tlsID)[0].phases
        current_state = phases[current_phase].state
        elapsed_in_phase = current_time - self.phase_start_time.get(tlsID, current_time)
        remaining_in_phase = max(0.0, traci_inst.trafficlight.getNextSwitch(tlsID) - current_time)

        if best_request is not None:
            eta, tls_link_index = best_request
            desired_phase = self.find_green_phase_for_lane(traci_inst, tlsID, tls_link_index)

            if desired_phase is not None:
                ext_budget_left = max(
                    0.0, self.max_extension_per_cycle - self.extension_used.get(tlsID, 0.0)
                )

                # Finish active yellow transition
                if self.yellow_locks.get(tlsID) or "y" in current_state.lower():
                    self._transition_to_phase(traci_inst, tlsID, current_phase, desired_phase)
                    self.adjusted_tls[tlsID] = "TRANSITIONING"

                # Green Extension (only if bus can reach the light within budget)
                elif current_phase == desired_phase:
                    needed_time = eta + self.time_buffer
                    if (
                        remaining_in_phase < needed_time
                        and needed_time <= remaining_in_phase + ext_budget_left
                    ):
                        step_ext = min(dt, ext_budget_left)
                        traci_inst.trafficlight.setPhaseDuration(tlsID, remaining_in_phase + step_ext)
                        self.extension_used[tlsID] = self.extension_used.get(tlsID, 0.0) + step_ext
                        self.adjusted_tls[tlsID] = "EXTENDING"

                # Early Green
                else:
                    if (
                        elapsed_in_phase >= self.min_cross_green
                        and eta <= self.lead_time
                        and eta < remaining_in_phase
                    ):
                        self._transition_to_phase(traci_inst, tlsID, current_phase, desired_phase)
                        self.adjusted_tls[tlsID] = "TRUNCATED"

        # Bus has cleared: restore the truncated phase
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