import traci

class QueueTSP:
    def __init__(
        self,
        target_tls="GS_cluster_5910933593_9013582988",
        detection_distance=50.0,
        time_to_clear=3.5,
        startup_lost_time=2.5,
        min_green_time=5.0
    ):
        self.target_tls = target_tls
        self.detection_distance = detection_distance
        self.time_to_clear = time_to_clear
        self.startup_lost_time = startup_lost_time
        self.min_green_time = min_green_time
        
        # Instance-level state tracking (prevents leaks across Monte Carlo runs)
        self.adjusted_tls = {}
        self.previous_phases = {}

    def find_green_phase_for_lane(self, traci_inst, tlsID, laneIndex):
        """Dynamically finds the correct green phase for a specific bus's lane."""
        logic = traci_inst.trafficlight.getCompleteRedYellowGreenDefinition(tlsID)[0]
        
        # Priority green ('G')
        for phase_idx, phase in enumerate(logic.phases):
            if phase.state[laneIndex] == 'G':
                return phase_idx
                
        # Standard green ('g')
        for phase_idx, phase in enumerate(logic.phases):
            if phase.state[laneIndex] == 'g':
                return phase_idx
                
        return None

    def calculate_queue_clearance_interval(self, traci_inst, bus_id, lane_id):
        """
        Queue-Aware Perception: Counts vehicles queued ahead of the bus 
        and estimates dynamic green time required for clearance.
        """
        bus_pos = traci_inst.vehicle.getLanePosition(bus_id)
        lane_vehicles = traci_inst.lane.getLastStepVehicleIDs(lane_id)
        
        queue_count = 0
        for veh_id in lane_vehicles:
            if veh_id != bus_id:
                veh_pos = traci_inst.vehicle.getLanePosition(veh_id)
                speed = traci_inst.vehicle.getSpeed(veh_id)
                # Vehicle is ahead of the bus and halted (speed < 0.1 m/s)
                if veh_pos > bus_pos and speed < 0.1:
                    queue_count += 1
                    
        clearance_interval = (
            self.startup_lost_time 
            + (queue_count * self.time_to_clear) 
            + self.min_green_time
        )
        return queue_count, clearance_interval

    def _next_yellow(self, phases, start):
        """First phase after `start` that contains yellow lights."""
        n = len(phases)
        for i in range(1, n + 1):
            idx = (start + i) % n
            if 'y' in phases[idx].state.lower():
                return idx
        return None

    def _jump_to_green(self, traci_inst, tlsID, desired_phase, green_time):
        traci_inst.trafficlight.setPhase(tlsID, desired_phase)
        traci_inst.trafficlight.setPhaseDuration(tlsID, green_time)

    def apply_tsp_phase_change(self, traci_inst, tlsID, current_phase, desired_phase, clearance_duration):
        if current_phase == desired_phase:
            self.adjusted_tls[tlsID] = False
            return

        phases = traci_inst.trafficlight.getAllProgramLogics(tlsID)[0].phases
        state = phases[current_phase].state
        is_yellow = 'y' in state.lower()
        waiting_on_yellow = self.adjusted_tls.get(tlsID, False)

        if not waiting_on_yellow:
            if is_yellow:
                self.adjusted_tls[tlsID] = True
                self.previous_phases[tlsID] = current_phase
            elif 'G' in state or 'g' in state:
                yellow = self._next_yellow(phases, current_phase)
                if yellow is not None:
                    self.previous_phases[tlsID] = current_phase
                    traci_inst.trafficlight.setPhase(tlsID, yellow)
                    self.adjusted_tls[tlsID] = True
            else:
                self._jump_to_green(traci_inst, tlsID, desired_phase, clearance_duration)
        else:
            remaining = traci_inst.trafficlight.getNextSwitch(tlsID) - traci_inst.simulation.getTime()
            if not is_yellow or remaining <= traci_inst.simulation.getDeltaT():
                self._jump_to_green(traci_inst, tlsID, desired_phase, clearance_duration)
                self.adjusted_tls[tlsID] = False

    def apply_tsp_logic(self, traci_inst, step):
        """
        Step entrypoint called by the master orchestrator.
        """
        buses = [
            veh for veh in traci_inst.vehicle.getIDList()
            if traci_inst.vehicle.getTypeID(veh) == "bus"
        ]

        active_tls = set()

        for veh in buses:
            next_tls = traci_inst.vehicle.getNextTLS(veh)
            is_at_stop = traci_inst.vehicle.isStopped(veh)

            if next_tls:
                tlsID, laneIndex, distance, state = next_tls[0]

                if tlsID != self.target_tls:
                    continue

                lane_id = traci_inst.vehicle.getLaneID(veh)

                if distance <= self.detection_distance and not is_at_stop:
                    desired_phase = self.find_green_phase_for_lane(traci_inst, tlsID, laneIndex)
                    if desired_phase is None:
                        continue

                    queue_length, clearance_duration = self.calculate_queue_clearance_interval(
                        traci_inst, veh, lane_id
                    )

                    current_phase = traci_inst.trafficlight.getPhase(tlsID)
                    active_tls.add(tlsID)

                    self.apply_tsp_phase_change(
                        traci_inst, 
                        tlsID, 
                        current_phase, 
                        desired_phase, 
                        clearance_duration
                    )

        # Release traffic signal phase locks when bus passes the intersection
        for tlsID in list(self.adjusted_tls.keys()):
            if tlsID not in active_tls:
                if tlsID in self.previous_phases:
                    current_phase = traci_inst.trafficlight.getPhase(tlsID)
                    self.apply_tsp_phase_change(
                        traci_inst, tlsID, current_phase, self.previous_phases[tlsID], 2.0
                    )
                    del self.previous_phases[tlsID]
                del self.adjusted_tls[tlsID]