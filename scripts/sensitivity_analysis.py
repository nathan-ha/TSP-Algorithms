import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
import os
import simulations

OUTPUT_DIR = "results"

def run_sensitivity_analysis(
    param_name,
    start,
    stop,
    step,
    target_strategies=("Cloud_TSP",),  # Strategies (options: "No_TSP", "Comm_TSP", "Queue_TSP", "Cloud_TSP")
    output_metric="avg_bus_delay",
    congestion_level=1.0,  # Sets simulations.CONGESTION_LEVELS for this run.
    seed=1,  # Fixed single seed for all runs
    include_baseline=False,  # Toggle whether to include "No_TSP"
):
    """
    Sweeps a parameter on `target_strategies` from `start` to `stop` (inclusive)
    by `step` using a single fixed seed and congestion level, 
    and plots the raw `output_metric`.
    """
    original_strategies = dict(simulations.STRATEGIES)
    original_num_mc = simulations.NUM_MONTE_CARLO
    original_congestion = list(simulations.CONGESTION_LEVELS)

    strategy_classes = {
        "No_TSP": simulations.BaselineLogic,
        "Comm_TSP": simulations.CommunicationTSP,
        "Queue_TSP": simulations.QueueTSP,
        "Cloud_TSP": simulations.CloudTSP,
    }

    param_values = np.arange(start, stop + step, step)
    all_runs = []

    try:
        # Simplify simulations
        simulations.NUM_MONTE_CARLO = 1
        simulations.CONGESTION_LEVELS = [congestion_level]

        total_steps = len(param_values)
        for idx, val in enumerate(param_values, start=1):
            print(
                f"\n=== {idx}/{total_steps} Sensitivity Step: "
                f"{param_name} = {val} (scale={congestion_level}x, seed={seed}) ==="
            )

            active_strategies = (
                {"No_TSP": original_strategies["No_TSP"]} if include_baseline else {}
            )

            for key in target_strategies:
                if key == "No_TSP":
                    continue
                cls = strategy_classes[key]
                active_strategies[key] = {
                    "label": original_strategies[key]["label"],
                    "factory": lambda c=cls, v=float(val): c(
                        target_tls=simulations.TARGET_TLS, **{param_name: v}
                    ),
                }

            if not active_strategies:
                raise ValueError(
                    "No strategies selected."
                )

            simulations.STRATEGIES.clear()
            simulations.STRATEGIES.update(active_strategies)

            df_res, _ = simulations.run_monte_carlo_experiments(seed=seed)
            df_res[param_name] = float(val)
            all_runs.append(df_res)
    finally:
        simulations.STRATEGIES.clear()
        simulations.STRATEGIES.update(original_strategies)
        simulations.NUM_MONTE_CARLO = original_num_mc
        simulations.CONGESTION_LEVELS = original_congestion

    summary_df = (
        pd.concat(all_runs, ignore_index=True)
        .sort_values(["logic", param_name])
        .reset_index(drop=True)
    )

    # Plot raw values
    plt.figure(figsize=(9, 5))
    for logic_key, group in summary_df.groupby("logic"):
        plt.plot(
            group[param_name],
            group[output_metric],
            marker="o",
            label=group["label"].iloc[0],
        )

    plt.title(
        f"Sensitivity Analysis: {output_metric} vs. {param_name} "
        f"(Scale {congestion_level}x, Seed {seed})"
    )
    plt.xlabel(param_name)
    plt.ylabel(output_metric)
    plt.legend()
    plt.grid(True, alpha=0.3)
    plt.tight_layout()
    strategies_str = "_".join(target_strategies)
    os.makedirs(OUTPUT_DIR, exist_ok=True)
    plt.savefig(
        os.path.join(
            OUTPUT_DIR,
            f"sensitivity_analysis_{param_name}_{strategies_str}.png",
        ),
        dpi=300,
    )
    plt.close()

    return summary_df


if __name__ == "__main__":
    run_sensitivity_analysis(
        param_name="latency",
        start=0,
        stop=10,
        step=0.5,
        output_metric="avg_bus_delay",
        congestion_level=1.0,
        seed=1,
        include_baseline=False,
    )