import libsumo as traci
from logic_cloud_tsp import CloudTSP

# Communication-based TSP essentially has the same logic as cloud-based.
# The only difference is that Communication-based TSP has a shorter range.
class CommunicationTSP(CloudTSP):
    def __init__(self, detection_distance=300.0, **kwargs):
        super().__init__(detection_distance=detection_distance, **kwargs)

# Used for running algorithm by itself
if __name__ == "__main__":
    CONFIG_FILE = "sumo/osm.sumocfg"
    USE_GUI = True
    sumo_binary = "sumo-gui" if USE_GUI else "sumo"
    traci.start([sumo_binary, "-c", CONFIG_FILE])

    tsp = BaselineLogic()
    step = 0
    try:
        while traci.simulation.getMinExpectedNumber() > 0:
            traci.simulationStep()
            tsp.apply_tsp_logic(traci, step)
            step += 1
    finally:
        traci.close()
        print(f"Simulation finished in {step} steps.")