import traci


class QueueTSP:
    def __init__(
        self,
        target_tls="GS_cluster_5910933593_9013582988",
        time_to_clear=3.5,
        min_green_time=5.0,
        detection_distance=100.0,
        max_tsp_duration=25.0,
    ):
        self.target_tls = target_tls
        self.time_to_clear = time_to_clear
        self.min_green_time = min_green_time
        self.detection_distance = detection_distance
        self.max_tsp_duration = max_tsp_duration

        self.adjusted_tls = {}
        self.previous_phases = {}
        self.yellow_locks = {}

    def find_green_phase_for_lane(self, traci_inst, tlsID, tls_link_index):
        logic = traci_inst.trafficlight.getCompleteRedYellowGreenDefinition(tlsID)[0]

        # Priority green ('G')
        for phase_idx, phase in enumerate(logic.phases):
            if tls_link_index < len(phase.state) and phase.state[tls_link_index] == "G":
                return phase_idx

        # Standard green ('g')
        for phase_idx, phase in enumerate(logic.phases):
            if tls_link_index < len(phase.state) and phase.state[tls_link_index] == "g":
                return phase_idx

        return None

    def calculate_queue_clearance_interval(
        self, traci_inst, bus_id, lane_id, tlsID, tls_link_index, distance
    ):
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

        # count queued vehicles on downstream edges up to the stop line
        links = traci_inst.trafficlight.getControlledLinks(tlsID)
        target_in_lane = (
            links[tls_link_index][0][0]  # incoming lane ID ("edgeA_0")
            if tls_link_index < len(links) and links[tls_link_index]
            else None
        )
        if target_in_lane and target_in_lane != lane_id:
            target_in_edge = traci_inst.lane.getEdgeID(target_in_lane)
            route = traci_inst.vehicle.getRoute(bus_id)
            route_idx = traci_inst.vehicle.getRouteIndex(bus_id)
            lane_idx = traci_inst.vehicle.getLaneIndex(bus_id)

            for next_edge in route[route_idx + 1 :]:
                check_lane = (
                    target_in_lane if next_edge == target_in_edge else f"{next_edge}_{lane_idx}"
                )
                try:
                    for veh_id in traci_inst.lane.getLastStepVehicleIDs(check_lane):
                        if traci_inst.vehicle.getSpeed(veh_id) < 0.1:
                            queue_count += 1
                except traci.TraCIException:
                    pass

                if next_edge == target_in_edge:
                    break

        queue_clearance = (queue_count * self.time_to_clear) + self.min_green_time
        effective_speed = max(traci_inst.vehicle.getSpeed(bus_id), 5.0)
        bus_eta_clearance = (distance / effective_speed) + self.min_green_time

        clearance_interval = min(max(queue_clearance, bus_eta_clearance), self.max_tsp_duration)
        return queue_count, clearance_interval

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
        self, traci_inst, tlsID, current_phase, desired_phase, clearance_duration
    ):
        if current_phase == desired_phase:
            self.yellow_locks[tlsID] = False
            remaining_green = (
                traci_inst.trafficlight.getNextSwitch(tlsID) - traci_inst.simulation.getTime()
            )
            if remaining_green < clearance_duration:
                traci_inst.trafficlight.setPhaseDuration(tlsID, clearance_duration)
            return

        phases = traci_inst.trafficlight.getAllProgramLogics(tlsID)[0].phases
        state = phases[current_phase].state
        is_yellow = "y" in state.lower()
        waiting_on_yellow = self.yellow_locks.get(tlsID, False)

        if not waiting_on_yellow:
            if is_yellow:
                self.yellow_locks[tlsID] = True
            # Cross street traffic is green -> transition via yellow first
            elif "G" in state or "g" in state:
                yellow = self._next_yellow(phases, current_phase)
                if yellow is not None:
                    if tlsID not in self.previous_phases:
                        self.previous_phases[tlsID] = current_phase
                    traci_inst.trafficlight.setPhase(tlsID, yellow)
                    self.yellow_locks[tlsID] = True
            # All-red phase -> switch directly to desired green
            else:
                traci_inst.trafficlight.setPhase(tlsID, desired_phase)
                traci_inst.trafficlight.setPhaseDuration(tlsID, clearance_duration)
        # Yellow light is locked
        else:
            remaining = (
                traci_inst.trafficlight.getNextSwitch(tlsID) - traci_inst.simulation.getTime()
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
            if traci_inst.vehicle.getVehicleClass(veh) == "bus"
            or "bus" in traci_inst.vehicle.getTypeID(veh).lower()
        ]

        active_tls = set()

        tsp_requests = {}  # tlsID -> (distance, tls_link_index, clearance_duration)

        for veh in buses:
            next_tls = traci_inst.vehicle.getNextTLS(veh)
            is_at_stop = traci_inst.vehicle.isStopped(veh)

            if next_tls:
                tlsID, tls_link_index, distance, state = next_tls[0]

                if tlsID != self.target_tls or distance > self.detection_distance:
                    continue

                lane_id = traci_inst.vehicle.getLaneID(veh)

                if not is_at_stop and not self.is_approaching_stop_before_tls(
                    traci_inst, veh, distance
                ):
                    queue_length, clearance_duration = self.calculate_queue_clearance_interval(
                        traci_inst, veh, lane_id, tlsID, tls_link_index, distance
                    )

                    if tlsID not in tsp_requests or distance < tsp_requests[tlsID][0]:
                        tsp_requests[tlsID] = (distance, tls_link_index, clearance_duration)

        for tlsID, (distance, tls_link_index, clearance_duration) in tsp_requests.items():
            desired_phase = self.find_green_phase_for_lane(traci_inst, tlsID, tls_link_index)
            if desired_phase is None:
                continue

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
