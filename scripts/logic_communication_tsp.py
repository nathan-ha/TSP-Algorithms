import libsumo as traci
from logic_cloud_tsp import CloudTSP

class CommunicationTSP(CloudTSP):
    def __init__(self, detection_distance=300.0, **kwargs):
        super().__init__(detection_distance=detection_distance, **kwargs)