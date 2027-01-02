import libsumo as traci


class CloudTSP:
    """SUMO/TraCI transit signal priority controller with a cycle-aware 30-40 s late-action horizon."""

    def __init__(
        self,
        target_tls="GS_cluster_5910933593_9013582988",  # ID of the SUMO traffic light
        detection_distance=500.0,                        # Max upstream distance (m) to consider buses for TSP
        min_cross_green=8.0,                             # Minimum green time (s) before truncating an opposing phase
        max_extension=40.0,                              # Max green-extension budget (s) per phase
        time_buffer=2.0,                                 # Extra seconds added to ETA when checking if green needs extending
        short_cycle_threshold=30.0,                      # Late-action ETA cutoff (s) for short signal cycles; Triggers/extends green when eta <= 30.0
        long_cycle_threshold=40.0,                       # Late-action ETA cutoff (s) for long signal cycles; Triggers/extends green when eta <= 40.0
        cycle_split_threshold=75.0,                      # Cycle-length cutoff (s) separating short (<75) vs. long (>=75) cycles
        late_action_timeout=45.0,                        # Safety cap (s) on how long a latched late-action hold can stay active
        conflict_preempt_margin=8.0,                     # switches to opposing bus if >= 8 s earlier
    ):
        self.target_tls = target_tls
        self.detection_distance = detection_distance
        self.min_cross_green = min_cross_green
        self.max_extension = max_extension
        self.time_buffer = time_buffer
        self.short_cycle_threshold = short_cycle_threshold     
        self.long_cycle_threshold = long_cycle_threshold       
        self.cycle_split_threshold = cycle_split_threshold     
        self.late_action_timeout = late_action_timeout         
        self.conflict_preempt_margin = conflict_preempt_margin 

        # Per-TLS tracking state (all keyed by tlsID).
        self.last_observed_phase = {}   # Last seen phase index, used to detect phase changes
        self.phase_start_time = {}      # Simulation timestamp when the current phase began
        self.extension_used = {}        # Seconds of green extension spent in the current phase
        self.yellow_locks = {}          # Whether _transition_to_phase is waiting on a yellow clearance
        self.truncated_phases = {}      # Original phase index cut short by early green, for later recovery
        self.adjusted_tls = {}          # Current action label ("TRANSITIONING", "EXTENDING", or "TRUNCATED")
        self.late_action_active = {}    # whether late-action priority is currently latched on
        self.late_action_timer = {}     # elapsed seconds since the current late-action hold started
        self.active_bus_phase = {}      # target green phase index latched when late action began
        self.active_bus_id = {}         # vehicle ID of the bus currently holding priority

    def _get_late_action_threshold(self, traci_inst, tlsID):
        """Selects 30 s or 40 s threshold based on total phase duration""" 
        phases = traci_inst.trafficlight.getAllProgramLogics(tlsID)[0].phases
        cycle_length = sum(p.duration for p in phases)
        if cycle_length >= self.cycle_split_threshold:
            return self.long_cycle_threshold
        return self.short_cycle_threshold

    def _reset_late_action(self, tlsID):
        """Clear active late-action state, elapsed timer, and latched bus phase for tlsID."""
        self.late_action_active[tlsID] = False
        self.late_action_timer[tlsID] = 0.0
        self.active_bus_phase.pop(tlsID, None)
        self.active_bus_id.pop(tlsID, None)

    def _update_phase_timers(self, traci_inst, tlsID, current_time):
        """Tracks elapsed phase duration and resets the extension budget on phase changes."""
        current_phase = traci_inst.trafficlight.getPhase(tlsID)
        if self.last_observed_phase.get(tlsID) != current_phase:
            self.last_observed_phase[tlsID] = current_phase
            self.phase_start_time[tlsID] = current_time
            self.extension_used[tlsID] = 0.0

    def find_green_phase_for_lane(self, traci_inst, tlsID, laneIndex):
        """Looks up which signal phase index gives a specific controlled lane (link) a green light"""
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
            """Estimates bus arrival time using current speed with a minimum speed floor."""
            speed = max(traci_inst.vehicle.getSpeed(veh), 1.0)
            return distance / speed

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
            # If yellow, don't overwrite the phase yet.
            if is_yellow:
                self.yellow_locks[tlsID] = True
            # If cross-street is green, trigger a yellow.
            elif "G" in state or "g" in state:
                yellow = self._next_yellow(phases, current_phase)
                if yellow is not None:
                    if record_truncation and tlsID not in self.truncated_phases:
                        self.truncated_phases[tlsID] = current_phase
                    traci_inst.trafficlight.setPhase(tlsID, yellow)
                    self.yellow_locks[tlsID] = True
            # If cross-street is red, switch to bus green
            else:
                traci_inst.trafficlight.setPhase(tlsID, target_phase)
                return True
        # If light is yellow, switch to green light if the remaining yellow is less than one time step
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
        """Controls signal priority for buses."""
        tlsID = self.target_tls
        current_time = traci_inst.simulation.getTime()
        dt = traci_inst.simulation.getDeltaT()

        self._update_phase_timers(traci_inst, tlsID, current_time)
        late_action_threshold = self._get_late_action_threshold(traci_inst, tlsID)

        # Cap late action window
        if self.late_action_active.get(tlsID, False):
            self.late_action_timer[tlsID] = self.late_action_timer.get(tlsID, 0.0) + dt
            if self.late_action_timer[tlsID] > self.late_action_timeout:
                self._reset_late_action(tlsID)

        # Choose closest approaching bus (by ETA) to target_tls
        best_request = None  # (eta, tls_link_index, veh)
        bus_etas = {}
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
                bus_etas[veh] = (eta, tls_link_index)
                if best_request is None or eta < best_request[0]:
                    best_request = (eta, tls_link_index, veh)

        current_phase = traci_inst.trafficlight.getPhase(tlsID)
        phases = traci_inst.trafficlight.getAllProgramLogics(tlsID)[0].phases
        current_state = phases[current_phase].state
        elapsed_in_phase = current_time - self.phase_start_time.get(tlsID, current_time)
        remaining_in_phase = max(0.0, traci_inst.trafficlight.getNextSwitch(tlsID) - current_time)

        if best_request is not None:
            eta, tls_link_index, veh = best_request

            # Current bus holds late action unless a challenger is >= 8 s earlier
            holder_id = self.active_bus_id.get(tlsID)
            if (
                self.late_action_active.get(tlsID, False)
                and holder_id in bus_etas
                and holder_id != veh
            ):
                holder_eta, holder_link = bus_etas[holder_id]
                if (holder_eta - eta) < self.conflict_preempt_margin:
                    eta, tls_link_index, veh = holder_eta, holder_link, holder_id

            desired_phase = self.find_green_phase_for_lane(traci_inst, tlsID, tls_link_index)

            if desired_phase is not None:
                in_late_window = eta <= late_action_threshold
                ext_budget_left = max(
                    0.0, self.max_extension - self.extension_used.get(tlsID, 0.0)
                )

                if in_late_window and not self.late_action_active.get(tlsID, False):
                    self.late_action_active[tlsID] = True
                    self.late_action_timer[tlsID] = 0.0
                    self.active_bus_phase[tlsID] = desired_phase
                    self.active_bus_id[tlsID] = veh 

                # Finish active yellow transition
                if self.late_action_active.get(tlsID, False) and (
                    self.yellow_locks.get(tlsID) or "y" in current_state.lower()
                ):
                    self._transition_to_phase(traci_inst, tlsID, current_phase, desired_phase)
                    self.adjusted_tls[tlsID] = "TRANSITIONING"

                # Green Extension (only if bus can reach the light within budget)
                elif current_phase == desired_phase and (
                    in_late_window or self.late_action_active.get(tlsID, False)
                ):
                    needed_time = min(eta + self.time_buffer, late_action_threshold)
                    if (
                        remaining_in_phase < needed_time
                        and needed_time <= remaining_in_phase + ext_budget_left
                    ):
                        step_ext = min(dt, ext_budget_left)
                        traci_inst.trafficlight.setPhaseDuration(tlsID, remaining_in_phase + step_ext)
                        self.extension_used[tlsID] = self.extension_used.get(tlsID, 0.0) + step_ext
                        self.adjusted_tls[tlsID] = "EXTENDING"

                # Early Green
                elif in_late_window:
                    if (
                        elapsed_in_phase >= self.min_cross_green
                        and eta < remaining_in_phase
                    ):
                        self._transition_to_phase(traci_inst, tlsID, current_phase, desired_phase)
                        self.adjusted_tls[tlsID] = "TRUNCATED"

        # restore the truncated phase
        else:
            self._reset_late_action(tlsID)
            if tlsID in self.truncated_phases and not self.yellow_locks.get(tlsID, False):
                recovery_phase = self.truncated_phases[tlsID]
                if self._transition_to_phase(
                    traci_inst, tlsID, current_phase, recovery_phase, record_truncation=False
                ):
                    del self.truncated_phases[tlsID]
                    self.adjusted_tls.pop(tlsID, None)
            elif not self.yellow_locks.get(tlsID, False):
                self.adjusted_tls.pop(tlsID, None)

# Used for running algorithm by itself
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