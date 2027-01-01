import os
import pandas as pd

"""
Summarize TSP performance relative to No_TSP using within-scale % change only.
Denominator for every comparison: No_TSP at the matching demand scale.
Saves the within-scale % change table (and baseline denominators) as CSVs under results/csv/.
"""

CSV_PATH = "results/csv/tirpinfo_seed_averaged_results.csv"
OUTPUT_DIR = os.path.join("results", "csv")
WITHIN_PCT_CSV_PATH = os.path.join(OUTPUT_DIR, "within_scale_pct_change.csv")
BASELINE_CSV_PATH = os.path.join(OUTPUT_DIR, "baseline_denominators_by_scale.csv")

AVG_BUS_PASSENGERS = 7.5
AVG_CAR_PASSENGERS = 1.5

METRICS = [
    "total_bus_delay",
    "total_cross_street_delay",
    "bus_passenger_delay",
    "cross_street_passenger_delay",
    "total_fuel",
    "total_co2",
    "total_bus_NOx",
    "total_bus_PMx",
    "avg_bus_fuel",
]

COLUMN_NAMES = {
    "total_bus_delay": "Bus Delay (s)",
    "total_cross_street_delay": "Cross-Street Delay (s)",
    "bus_passenger_delay": "Bus Pax Delay (pax-s)",
    "cross_street_passenger_delay": "Cross-Street Pax Delay (pax-s)",
    "total_fuel": "Total Fuel (mg)",
    "total_co2": "Total CO2 (mg)",
    "total_bus_NOx": "Bus NOx (mg)",
    "total_bus_PMx": "Bus PMx (mg)",
    "avg_bus_fuel": "Avg Bus Fuel (mg)",
}

ALGO_ORDER = ["Queue_TSP", "Comm_TSP", "Cloud_TSP"]


def pct_change(num: pd.Series | float, denom: pd.Series | float) -> pd.Series | float:
    return (num - denom) / denom * 100.0


def format_pct_table(df_pct: pd.DataFrame) -> str:
    formatted = df_pct.apply(
        lambda col: col.map(lambda v: "N/A" if pd.isna(v) else f"{v:+.2f}%")
    )
    return formatted.to_markdown()


def order_algos(algos_present: list[str]) -> list[str]:
    return [a for a in ALGO_ORDER if a in algos_present] + [
        a for a in algos_present if a not in ALGO_ORDER
    ]


df = pd.read_csv(CSV_PATH)
df.columns = df.columns.str.strip()

# Derive passenger-delay metrics used in the scatterplots if raw delay columns exist
if "bus_passenger_delay" not in df.columns and "total_bus_delay" in df.columns:
    df["bus_passenger_delay"] = df["total_bus_delay"] * AVG_BUS_PASSENGERS
if (
    "cross_street_passenger_delay" not in df.columns
    and "total_cross_street_delay" in df.columns
):
    df["cross_street_passenger_delay"] = (
        df["total_cross_street_delay"] * AVG_CAR_PASSENGERS
    )

present_metrics = [m for m in METRICS if m in df.columns]

# Ensure one row per (scale, logic) if multiple labels/seeds are present
df = df.groupby(["scale", "logic"], as_index=False)[present_metrics].mean()

baseline_by_scale = (
    df[df["logic"] == "No_TSP"].set_index("scale")[present_metrics].sort_index()
)
algos_df = df[df["logic"] != "No_TSP"].copy()
algo_order = order_algos(sorted(algos_df["logic"].unique()))

os.makedirs(OUTPUT_DIR, exist_ok=True)
baseline_export = baseline_by_scale.rename(columns=COLUMN_NAMES)
baseline_export.to_csv(BASELINE_CSV_PATH)

print("## Baseline Denominators (No_TSP at matching scale)")
print(baseline_export.to_markdown())

merged = algos_df.merge(
    baseline_by_scale.reset_index(),
    on="scale",
    suffixes=("", "_base"),
)

within_pct_rows = []
for _, row in merged.iterrows():
    rec = {"scale": row["scale"], "Algorithm": row["logic"]}
    for m in present_metrics:
        rec[m] = pct_change(row[m], row[f"{m}_base"])
    within_pct_rows.append(rec)

within_pct = pd.DataFrame(within_pct_rows)
algo_rank = {a: i for i, a in enumerate(algo_order)}
within_pct["algo_rank"] = within_pct["Algorithm"].map(algo_rank)
within_pct = (
    within_pct.sort_values(["scale", "algo_rank", "Algorithm"])
    .drop(columns=["algo_rank"])
    .set_index(["scale", "Algorithm"])[present_metrics]
    .rename(columns=COLUMN_NAMES)
)

within_pct.to_csv(WITHIN_PCT_CSV_PATH, float_format="%.4f")

print("\n## Within-Scale % Change (Denominator: No_TSP at matching scale)")
print(format_pct_table(within_pct))
print(f"\nSaved within-scale % change CSV to: {WITHIN_PCT_CSV_PATH}")
print(f"Saved baseline denominators CSV to: {BASELINE_CSV_PATH}")