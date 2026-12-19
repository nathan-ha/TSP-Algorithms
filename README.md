# TSP-Algorithms

This README is a WIP.

# Running Code
To run the code, execute `python scripts/generate_results.py`. The results will appear in the results/ folder.

# Parameters
There are several simulation variables (number of runs, sumo config location, etc.) that can be adjusted in scripts/simulations.py.

There are also TSP parameters that can be set for each TSP algorithm (min/max greeen, detection radius, etc.). These can be set in the scripts/logic_*_tsp.py files.

# SUMO
The SUMO config used in this project is sumo/osm.sumocfg. The net file, route files, and additional files are listed in sumo/osm.sumocfg.

# SUMO Setup

To get started, first download SUMO from the website and `pip install libsumo` along with whatever other packages it needs.

Clone this repository, and it should have all the necessary files for the simulation.

To edit the simulation, there are a few steps to follow.
1. Import RTA bus data by running `python scripts/other/import.gtfs`. Make you sure input the correct timeframe that you want into the begin and end parameters. Also, since the timing of the GTFS file is based on seconds past midnight, and the net file is based on seconds past 7am, you should adjust the offset of the GTFS files accordingly using `scripts/other/apply_route_offset.sh`. 
   
2. You should also adjust the timeframe of traffic that you want to examine in the actual net file. For example, the original net file simulates traffic from 7am-3pm, but we only want to see 7am-11am. This means that we can just comment out anything after 11am, which is 14400 seconds after 7am.

3. If you want to edit the boundaries of the simulation, go to sumo netedit and adjust the map how you want. Save it as a new file called `reduced.net.xml`. 

4. Now run the `scripts/other/cut_bounds.sh` script to combine everything into one coherent simulation. You will probably need to adjust the commands in the script to do what you need.