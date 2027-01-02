import libsumo as traci
from logic_cloud_tsp import CloudTSP


class CommunicationTSP(CloudTSP):
    def __init__(
        self,
        detection_distance=120.0,
        min_cross_green=8.0,
        max_extension=7.0,
        time_buffer=2.0,
        short_cycle_threshold=30.0,
        long_cycle_threshold=40.0,
        cycle_split_threshold=75.0,
        late_action_timeout=45.0,
        conflict_preempt_margin=8.0,
        **kwargs,
    ):
        super().__init__(
            detection_distance=detection_distance,
            min_cross_green=min_cross_green,
            max_extension=max_extension,
            time_buffer=time_buffer,
            short_cycle_threshold=short_cycle_threshold,
            long_cycle_threshold=long_cycle_threshold,
            cycle_split_threshold=cycle_split_threshold,
            late_action_timeout=late_action_timeout,
            conflict_preempt_margin=conflict_preempt_margin,
            **kwargs,
        )


# Used for running algorithm by itself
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