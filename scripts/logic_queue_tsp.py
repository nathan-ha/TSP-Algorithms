import traci


class QueueTSP:
    def __init__(
        self,
        target_tls="GS_cluster_5910933593_9013582988",
        time_to_clear=2.5,
        min_green_time=7.0,
        detection_distance=150.0,  # Increased distance to allow yellow clearance window
    ):
        self.target_tls = target_tls
        self.time_to_clear = time_to_clear
        self.min_green_time = min_green_time
        self.detection_distance = detection_distance

        self.adjusted_tls = {}
        self.previous_phases = {}
        self.yellow_locks = {}
        self.latched_queues = {}  # Tracks initial queue length per vehicle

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

    def calculate_queue_clearance_interval(self, traci_inst, bus_id, lane_id):
        """Calculates queue clearance interval based on position ahead of bus."""
        bus_pos = traci_inst.vehicle.getLanePosition(bus_id)
        lane_vehicles = traci_inst.lane.getLastStepVehicleIDs(lane_id)

        # Count all vehicles positioned ahead of the bus on the same lane
        queue_count = 0
        for veh_id in lane_vehicles:
            if veh_id != bus_id:
                veh_pos = traci_inst.vehicle.getLanePosition(veh_id)
                if veh_pos > bus_pos:
                    queue_count += 1

        clearance_interval = (queue_count * self.time_to_clear) + self.min_green_time
        return queue_count, clearance_interval

    def _next_yellow(self, phases, start, desired_phase):
        """Finds yellow phase transitioning from 'start' toward 'desired_phase'."""
        n = len(phases)
        idx = (start + 1) % n
        while idx != desired_phase:
            if "y" in phases[idx].state.lower():
                return idx
            idx = (idx + 1) % n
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

        # Basically we are doing an green if the bus gets close to the light.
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
                yellow = self._next_yellow(phases, current_phase, desired_phase)
                if yellow is not None:
                    if tlsID not in self.previous_phases:
                        self.previous_phases[tlsID] = current_phase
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

                lane_id = traci_inst.vehicle.getLaneID(veh)

                if not is_at_stop:
                    desired_phase = self.find_green_phase_for_lane(
                        traci_inst, tlsID, lane_index
                    )
                    if desired_phase is None:
                        continue

                    # only calculate clearance duration once, instead of repeating every step
                    if veh not in self.latched_queues:
                        _, clearance_duration = self.calculate_queue_clearance_interval(
                            traci_inst, veh, lane_id
                        )
                        self.latched_queues[veh] = clearance_duration
                    else:
                        clearance_duration = self.latched_queues[veh]

                    current_phase = traci_inst.trafficlight.getPhase(tlsID)
                    active_tls.add(tlsID)
                    self.adjusted_tls[tlsID] = True

                    self.apply_tsp_phase_change(
                        traci_inst,
                        tlsID,
                        current_phase,
                        desired_phase,
                        clearance_duration,
                    )
                    # Prevent more than one bus from modifying light
                    break

        # pass back through yellow clearance when bus clears
        for tlsID in list(self.adjusted_tls.keys()):
            if tlsID not in active_tls:
                current_phase = traci_inst.trafficlight.getPhase(tlsID)
                target_phase = self.previous_phases.get(tlsID, 0)

                # go back to phase before bus came
                if current_phase != target_phase or self.yellow_locks.get(tlsID, False):
                    self.apply_tsp_phase_change(
                        traci_inst, tlsID, current_phase, target_phase, 5.0
                    )
                else:
                    if tlsID in self.previous_phases:
                        del self.previous_phases[tlsID]
                    del self.adjusted_tls[tlsID]
                    self.latched_queues.clear()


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