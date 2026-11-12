import traci


class QueueTSP:
    def __init__(
        self,
        target_tls="GS_cluster_5910933593_9013582988",
        time_to_clear=3.5,
        min_green_time=5.0,
        detection_distance=100.0,
    ):
        self.target_tls = target_tls
        self.time_to_clear = time_to_clear
        self.min_green_time = min_green_time
        self.detection_distance = detection_distance

        self.adjusted_tls = {}
        self.previous_phases = {}
        self.yellow_locks = {}

    def find_green_phase_for_lane(self, traci_inst, tlsID, laneIndex):
        logic = traci_inst.trafficlight.getCompleteRedYellowGreenDefinition(tlsID)[0]

        # Priority green ('G')
        for phase_idx, phase in enumerate(logic.phases):
            if phase.state[laneIndex] == "G":
                return phase_idx

        # Standard green ('g')
        for phase_idx, phase in enumerate(logic.phases):
            if phase.state[laneIndex] == "g":
                return phase_idx

        return None

    def calculate_queue_clearance_interval(self, traci_inst, bus_id, lane_id):
        bus_pos = traci_inst.vehicle.getLanePosition(bus_id)
        lane_vehicles = traci_inst.lane.getLastStepVehicleIDs(lane_id)

        queue_count = 0
        for veh_id in lane_vehicles:
            if veh_id != bus_id:
                veh_pos = traci_inst.vehicle.getLanePosition(veh_id)
                speed = traci_inst.vehicle.getSpeed(veh_id)
                if veh_pos > bus_pos and speed < 0.1:
                    queue_count += 1

        clearance_interval = (queue_count * self.time_to_clear) + self.min_green_time
        return queue_count, clearance_interval

    def _next_yellow(self, phases, start):
        n = len(phases)
        for i in range(1, n + 1):
            idx = (start + i) % n
            if "y" in phases[idx].state.lower():
                return idx
        return None

    def apply_tsp_phase_change(
        self, traci_inst, tlsID, current_phase, desired_phase, clearance_duration
    ):
        if current_phase == desired_phase:
            traci_inst.trafficlight.setPhaseDuration(tlsID, clearance_duration)
            return

        phases = traci_inst.trafficlight.getAllProgramLogics(tlsID)[0].phases
        state = phases[current_phase].state
        is_yellow = "y" in state.lower()
        waiting_on_yellow = self.yellow_locks.get(tlsID)

        if not waiting_on_yellow:
            if is_yellow:
                # Force to wait for yellow to finish
                self.yellow_locks[tlsID] = True
            # Cross street traffic is green
            elif "G" in state or "g" in state:
                yellow = self._next_yellow(phases, current_phase)
                if yellow is not None:
                    if tlsID not in self.previous_phases:
                        self.previous_phases[tlsID] = current_phase
                    traci_inst.trafficlight.setPhase(tlsID, yellow)
                    self.yellow_locks[tlsID] = True
            # Red light
            else:
                traci_inst.trafficlight.setPhase(tlsID, desired_phase)
                traci_inst.trafficlight.setPhaseDuration(tlsID, clearance_duration)
        # Yello light is locked
        else:
            remaining = (
                traci_inst.trafficlight.getNextSwitch(tlsID)
                - traci_inst.simulation.getTime()
            )
            # If yellow light is done or will be done within a step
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
                tlsID, laneIndex, distance, state = next_tls[0]

                if tlsID != self.target_tls or distance > self.detection_distance:
                    continue

                lane_id = traci_inst.vehicle.getLaneID(veh)

                if not is_at_stop:
                    desired_phase = self.find_green_phase_for_lane(
                        traci_inst, tlsID, laneIndex
                    )
                    if desired_phase is None:
                        continue

                    queue_length, clearance_duration = (
                        self.calculate_queue_clearance_interval(
                            traci_inst, veh, lane_id
                        )
                    )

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

        # Clean up and revert signal phases once bus passes
        for tlsID in list(self.adjusted_tls.keys()):
            if tlsID not in active_tls:
                if self.yellow_locks.get(tlsID, False):
                    # Continue waiting for yellow transition to complete
                    current_phase = traci_inst.trafficlight.getPhase(tlsID)
                    target_phase = self.previous_phases.get(tlsID, 0)
                    self.apply_tsp_phase_change(
                        traci_inst, tlsID, current_phase, target_phase, 5.0
                    )
                else:
                    # Revert to normal operations
                    if tlsID in self.previous_phases:
                        traci_inst.trafficlight.setPhase(
                            tlsID, self.previous_phases[tlsID]
                        )
                        del self.previous_phases[tlsID]
                    del self.adjusted_tls[tlsID]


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
