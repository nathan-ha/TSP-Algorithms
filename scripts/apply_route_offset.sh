# Copy-paste into powershell
python "C:\Program Files (x86)\SUMO/tools/route/route_departOffset.py" `
    "--input-file" "sumo/gtfs_pt_vehicles.add.xml" `
    "--output-file" "sumo/gtfs_pt_vehicles.add_shifted.xml" `
    "--depart-offset" "-13490"