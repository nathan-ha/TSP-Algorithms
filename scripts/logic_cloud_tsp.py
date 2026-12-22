from collections import deque
import libsumo as traci


class CloudTSP:
    def __init__(
        self,
        target_tls="GS_cluster_5910933593_9013582988",
        detection_distance=500.0,
        min_green=8.0,
        max_extension=15.0, 
        time_buffer=2.0,
        latency=1.0,
    ):
        self.target_tls = target_tls                  # ID of the traffic light being controlled
        self.detection_distance = detection_distance  # Distance from light that a bus is detected
        self.min_green = min_green                    # Seconds a green must run before it can be cut short
        self.max_extension = max_extension            # Max seconds of extension per green phase
        self.time_buffer = time_buffer                # Safety margin in seconds added to the bus ETA
        self.latency = latency                        # Cloud command delay in seconds
        self.command_queue = deque()                  # (execute_time, command) pairs waiting to run

        self.last_observed_phase = {}  # {tls_id: phase index seen on the last step}
        self.phase_start_time = {}     # {tls_id: sim time when that phase was first seen}
        self.extension_used = {}       # {tls_id: seconds of extension used in the current phase}
        self.yellow_locks = {}         # {tls_id: (target_phase, yellow_end_time)} while our yellow is running
        self.truncated_phases = {}     # {tls_id: phase index that was cut short and needs restoring}
        self.adjusted_tls = {}         # {tls_id: "TRANSITIONING", "EXTENDING" or "TRUNCATED"}

    def _send_cmd(self, current_time, cmd):
        """Queue a command with added latency."""
        self.command_queue.append((current_time + max(0.0, self.latency), cmd))

    def _run_commands(self, traci_inst, current_time):
        """Runs a command if the desired time has passed."""
        while self.command_queue and self.command_queue[0][0] <= current_time:
            _, cmd = self.command_queue.popleft()
            cmd(traci_inst, current_time)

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
            if not record_truncation:
                self.truncated_phases.pop(tlsID, None)
            return

        current_time = traci_inst.simulation.getTime()
        phases = traci_inst.trafficlight.getAllProgramLogics(tlsID)[0].phases
        state = phases[current_phase].state

        # Don't switch phases if there are setPhase commands in the queue
        if self.command_queue:
            return

        # If yellow, don't overwrite the phase yet
        if "y" in state.lower():
            return

        yellow = None
        # If anything is green, find the yellow that follows
        if "G" in state or "g" in state:
            yellow = self._next_yellow(phases, current_phase)
            if yellow is None:
                return

        def start_switch(t, now):
            """Begins switching TLS to desired phase"""
            if t.trafficlight.getPhase(tlsID) != current_phase:
                return  # stale, drop it
            if not record_truncation:
                self.truncated_phases.pop(tlsID, None)
            # If everything is red, switch straight to the target phase
            if yellow is None:
                t.trafficlight.setPhase(tlsID, target_phase)
                return
            if record_truncation and tlsID not in self.truncated_phases:
                self.truncated_phases[tlsID] = current_phase
            duration = phases[yellow].duration
            t.trafficlight.setPhase(tlsID, yellow)
            t.trafficlight.setPhaseDuration(tlsID, duration + 10)  # this long phase will be overwritten in apply_tsp_logic
            self.yellow_locks[tlsID] = (target_phase, now + duration)

        self._send_cmd(current_time, start_switch)

    def apply_tsp_logic(self, traci_inst, step):
        """Controls signal priority for buses."""
        tlsID = self.target_tls
        current_time = traci_inst.simulation.getTime()
        dt = traci_inst.simulation.getDeltaT()

        # Switch to the target green once the full yellow duration has passed
        if tlsID in self.yellow_locks and current_time >= self.yellow_locks[tlsID][1]:
            target_phase, _ = self.yellow_locks.pop(tlsID)
            traci_inst.trafficlight.setPhase(tlsID, target_phase)

        self._run_commands(traci_inst, current_time)
        self._update_phase_timers(traci_inst, tlsID, current_time)

        # Wait while a yellow or a queued command is still in progress
        if tlsID in self.yellow_locks:
            self.adjusted_tls[tlsID] = "TRANSITIONING"
            return
        if self.command_queue:
            return

        # Choose closest approaching bus (by ETA) to target_tls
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
        current_state = traci_inst.trafficlight.getRedYellowGreenState(tlsID)
        elapsed_in_phase = current_time - self.phase_start_time.get(tlsID, current_time)
        remaining_in_phase = max(0.0, traci_inst.trafficlight.getNextSwitch(tlsID) - current_time)
        cmd_runs_in_time = remaining_in_phase > max(self.latency, dt)

        if best_request is not None:
            eta, tls_link_index = best_request
            desired_phase = self.find_green_phase_for_lane(traci_inst, tlsID, tls_link_index)

            if desired_phase is not None and cmd_runs_in_time and "y" not in current_state.lower():
                ext_budget_left = max(
                    0.0, self.max_extension - self.extension_used.get(tlsID, 0.0)
                )

                # Green Extension
                if current_state[tls_link_index] in "Gg":
                    extra = eta + self.time_buffer - remaining_in_phase
                    if 0 < extra <= ext_budget_left:
                        def extend_phase(t, now):
                            # since this runs later, we should check if the phase changed
                            if t.trafficlight.getPhase(tlsID) == current_phase:
                                remaining = max(0.0, t.trafficlight.getNextSwitch(tlsID) - now)
                                t.trafficlight.setPhaseDuration(tlsID, remaining + extra)
                                self.extension_used[tlsID] += extra

                        self._send_cmd(current_time, extend_phase)
                        self.adjusted_tls[tlsID] = "EXTENDING"

                # Early Green
                else:
                    if (
                        elapsed_in_phase >= self.min_green
                        and eta < remaining_in_phase
                    ):
                        self._transition_to_phase(traci_inst, tlsID, current_phase, desired_phase)
                        self.adjusted_tls[tlsID] = "TRUNCATED"

        # restore the truncated phase
        else:
            if tlsID in self.truncated_phases:
                is_green = "G" in current_state or "g" in current_state
                recovery_phase = self.truncated_phases[tlsID]
                if current_phase == recovery_phase or (
                    cmd_runs_in_time and (not is_green or elapsed_in_phase >= self.min_green)
                ):
                    self._transition_to_phase(
                        traci_inst, tlsID, current_phase, recovery_phase, record_truncation=False
                    )
            else:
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