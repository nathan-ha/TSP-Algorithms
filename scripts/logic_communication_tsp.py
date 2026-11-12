import traci


class CommunicationTSP:
    def __init__(
        self, target_tls="GS_cluster_5910933593_9013582988", detection_distance=100.0
    ):
        self.target_tls = target_tls
        self.detection_distance = detection_distance
        self.adjusted_tls = {}
        self.previous_phases = {}

    def find_green_phase_for_lane(self, traci_inst, tlsID, laneIndex):
        logic = traci_inst.trafficlight.getCompleteRedYellowGreenDefinition(tlsID)[0]
        for phase_idx, phase in enumerate(logic.phases):
            if phase.state[laneIndex] == "G":
                return phase_idx
        for phase_idx, phase in enumerate(logic.phases):
            if phase.state[laneIndex] == "g":
                return phase_idx
        return None

    def _next_yellow(self, phases, start):
        n = len(phases)
        for i in range(1, n + 1):
            idx = (start + i) % n
            if "y" in phases[idx].state.lower():
                return idx
        return None

    # Triggers early green or green extension
    def apply_tsp_phase_change(self, traci_inst, tlsID, current_phase, desired_phase):
        if current_phase == desired_phase:
            self.adjusted_tls[tlsID] = False
            return

        phases = traci_inst.trafficlight.getAllProgramLogics(tlsID)[0].phases
        state = phases[current_phase].state
        is_yellow = "y" in state.lower()
        # We force a yellow light when we trigger an early green
        waiting_on_yellow = self.adjusted_tls.get(tlsID, False)

        # Yellow is not locked in
        if not waiting_on_yellow:
            if is_yellow:
                self.adjusted_tls[tlsID] = True
                self.previous_phases[tlsID] = current_phase
            # Cross street is green, skip to yellow light
            elif "G" in state or "g" in state:
                yellow = self._next_yellow(phases, current_phase)
                if yellow is not None:
                    self.previous_phases[tlsID] = current_phase
                    traci_inst.trafficlight.setPhase(tlsID, yellow)
                    self.adjusted_tls[tlsID] = True
            # Already red light, we don't need to force a yellow
            else:
                traci_inst.trafficlight.setPhase(tlsID, desired_phase)
        # We previously forced a yellow
        else:
            remaining = (
                traci_inst.trafficlight.getNextSwitch(tlsID)
                - traci_inst.simulation.getTime()
            )
            # If yellow is done or almost done, force the green light
            if not is_yellow or remaining <= traci_inst.simulation.getDeltaT():
                traci_inst.trafficlight.setPhase(tlsID, desired_phase)
                self.adjusted_tls[tlsID] = False

    def apply_tsp_logic(self, traci_inst, step):
        buses = [
            veh
            for veh in traci_inst.vehicle.getIDList()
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

                if distance <= self.detection_distance and not is_at_stop:
                    desired_phase = self.find_green_phase_for_lane(
                        traci_inst, tlsID, laneIndex
                    )
                    if desired_phase is None:
                        continue

                    current_phase = traci_inst.trafficlight.getPhase(tlsID)
                    active_tls.add(tlsID)
                    self.apply_tsp_phase_change(
                        traci_inst, tlsID, current_phase, desired_phase
                    )

        for tlsID in list(self.adjusted_tls.keys()):
            if tlsID not in active_tls:
                if tlsID in self.previous_phases:
                    del self.previous_phases[tlsID]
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
