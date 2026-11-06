# Copy-paste into powershell
python "C:\Program Files (x86)\SUMO\tools\import\gtfs\gtfs2pt.py" `
    "--network" "C:\Users\n\repos\sumo tsp project\sumo\osm_cr_tl.net.xml" `
    "--gtfs" "rta_gtfs.zip" `
    "--date" "20261105" `
    "--modes" "bus" `
    "--sort"