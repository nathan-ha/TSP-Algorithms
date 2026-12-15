import pandas as pd

"""
Calculate average percent change from No-TSP to algorithm across different congestion levels
"""


CSV_PATH = "results/csv/tirpinfo_seed_averaged_results.csv"

METRICS = [
    "total_bus_delay",
    "total_fuel",
    "total_co2",
    "avg_bus_NOx",
    "avg_bus_PMx",
    "total_cross_street_delay",
]

COLUMN_NAMES = {
    "total_bus_delay": "Bus Delay",
    "total_fuel": "Fuel",
    "total_co2": "CO2",
    "avg_bus_NOx": "Avg NOx",
    "avg_bus_PMx": "Avg PMx",
    "total_cross_street_delay": "Cross-Street Delay",
}

ALGO_ORDER = ["Queue_TSP", "Comm_TSP", "Cloud_TSP"]

df = pd.read_csv(CSV_PATH)
df.columns = df.columns.str.strip()

baseline = df[df["logic"] == "No_TSP"].set_index("scale")[METRICS]
algos = df[df["logic"] != "No_TSP"].copy()

for metric in METRICS:
    base_values = algos["scale"].map(baseline[metric])
    algos[metric] = (algos[metric] - base_values) / base_values * 100.0

mean_pct = algos.groupby("logic")[METRICS].mean()
ordered_index = [a for a in ALGO_ORDER if a in mean_pct.index] + [
    a for a in mean_pct.index if a not in ALGO_ORDER
]
mean_pct = mean_pct.loc[ordered_index].rename(columns=COLUMN_NAMES)
mean_pct.index.name = "Algorithm"

formatted = mean_pct.apply(lambda col: col.map(lambda v: f"{v:+.2f}%"))
print(formatted.to_markdown())