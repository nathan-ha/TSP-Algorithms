# Copy-paste into powershell
# Mass shifts the begin/end times by some offset
python "C:\Program Files (x86)\SUMO/tools/route/route_departOffset.py" `
    "--input-file" "sumo/gtfs_pt_vehicles.add.xml" `
    "--output-file" "sumo/gtfs_pt_vehicles.add_shifted.xml" `
    "--depart-offset" "-25240"