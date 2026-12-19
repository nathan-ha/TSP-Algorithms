# Copy-paste into PowerShell
# Imports GTFS feed to SUMO
python "C:\Program Files (x86)\SUMO\tools\import\gtfs\gtfs2pt.py" `
    "--network" "C:\Users\n\repos\sumo tsp project\sumo\osm_cr_tl.net.xml" `
    "--gtfs" "rta_gtfs.zip" `
    "--date" "20261115" `
    "--modes" "bus" `
    "--begin" "25200" `
    "--end" "39600" `
    "--sort"