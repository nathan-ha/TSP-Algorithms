# Calculates high-level routes to more detailed ones.
# Required for preserving routes when you trim the map edges.
/Library/Frameworks/EclipseSUMO.framework/Versions/1.28.0/EclipseSUMO/bin/duarouter \
  --net-file sumo/osm_cr_tl.net.xml \
  --route-files sumo/trips_turning_probe.xml \
  --additional-files sumo/vtypes.xml \
  --output-file sumo/expanded_routes.rou.xml \
  --ignore-errors

# Processes the map to fit the reduced netfile.
python3 /Library/Frameworks/EclipseSUMO.framework/Versions/1.28.0/EclipseSUMO/share/sumo/tools/route/cutRoutes.py \
  sumo/reduced.net.xml \
  sumo/expanded_routes.rou.xml \
  sumo/gtfs_pt_vehicles.add_shifted.xml \
  --orig-net sumo/osm_cr_tl.net.xml \
  --additional-input sumo/gtfs_pt_stops.add.xml \
  --routes-output sumo/cut_routes.rou.xml \
  --stops-output sumo/cut_stops.add.xml

# Filters missing TLS and detectors.
python3 -c "
import xml.etree.ElementTree as ET

net = ET.parse('sumo/reduced.net.xml').getroot()
valid_lanes = {l.get('id') for l in net.findall('.//lane')}
valid_edges = {e.get('id') for e in net.findall('.//edge')}
valid_tls = {tl.get('id') for tl in net.findall('.//tlLogic')}

add = ET.parse('sumo/detectors_v5_with_tl.add.xml')
root = add.getroot()

for elem in list(root):
    lane = elem.get('lane')
    edge = elem.get('edge')
    tl_id = elem.get('id') if elem.tag == 'tlLogic' else None
    if (lane and lane not in valid_lanes) or (edge and edge not in valid_edges) or (tl_id and tl_id not in valid_tls):
        root.remove(elem)

add.write('sumo/cut_detectors.add.xml', encoding='utf-8', xml_declaration=True)
print('Saved sumo/cut_detectors.add.xml')
"


