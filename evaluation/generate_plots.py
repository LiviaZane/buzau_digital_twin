import os
import pandas as pd
import numpy as np
import matplotlib.pyplot as plt
import matplotlib.patches as mpatches

# PLOTTING CONFIGURATION & SCENARIO STYLING
TRAFFIC_REGIME = os.getenv("TRAFFIC_REGIME", "low").strip().lower()
REPORTS_DIR = os.path.join("/app/reports", TRAFFIC_REGIME)
OUTPUT_PLOTS_DIR = os.path.join(REPORTS_DIR, "figures")

plt.rcParams.update({
    "font.size": 10,
    "axes.titlesize": 12,
    "axes.titleweight": "bold",
    "axes.grid": True,
    "grid.alpha": 0.3,
    "grid.linestyle": "--",
    "figure.dpi": 200,
})

SCENARIO_STYLES = {
    "free_traffic": ("Free Traffic (Baseline)", "#2ca02c", "--", 2.0),
    "no_vms":       ("No VMS (Uncontrolled)",   "#d62728", "-",  1.8),
    "waze":         ("Waze / User Equilibrium", "#ff7f0e", "-",  1.8),
    "always_on":    ("Always-On VMS + VSL",     "#9467bd", "-",  1.8),
    "auto_reroute": ("Auto-Reroute (No VSL)",   "#8c564b", "-",  1.8),
    "hysteresis":   ("Hysteresis VMS + VSL",    "#17becf", "-",  2.0),
    "fuzzy":        ("Fuzzy Digital Twin",      "#0052cc", "-",  2.5),
}

ACCIDENT_SCENARIOS = ["no_vms", "waze", "always_on", "auto_reroute", "hysteresis", "fuzzy"]


def load_dataframe(csv_filename: str) -> pd.DataFrame | None:
    """Loads a scenario CSV report from REPORTS_DIR and adds a `time_min` column."""
    path = os.path.join(REPORTS_DIR, csv_filename)
    if not os.path.exists(path):
        return None
    df = pd.read_csv(path)
    df["time_min"] = df["timestamp_sec"] / 60.0
    return df


def highlight_accident_window(ax, reference_df: pd.DataFrame | None) -> None:
    """Shades the physical accident duration on a time-series axis."""
    if reference_df is None or "physical_accident" not in reference_df.columns:
        return
    active_accident = reference_df[reference_df["physical_accident"] == 1]
    if not active_accident.empty:
        ax.axvspan(
            active_accident["time_min"].min(),
            active_accident["time_min"].max(),
            color="red",
            alpha=0.10,
            label="Physical Accident",
        )

def plot_time_series(
    datasets: dict[str, pd.DataFrame],
    column: str,
    title: str,
    ylabel: str,
    output_filename: str,
    scale_factor: float = 1.0,
    ignore_negative: bool = True,
    zero_when_queued: bool = False,
) -> None:
    """Generates and saves a comparative multi-scenario time-series line chart."""
    fig, ax = plt.subplots(figsize=(11, 5))
    ref_df = datasets.get("no_vms")
    if ref_df is None:
        ref_df = next((d for k, d in datasets.items() if k != "free_traffic" and d is not None), None)

    highlight_accident_window(ax, ref_df)

    for key, (label, color, linestyle, linewidth) in SCENARIO_STYLES.items():
        df = datasets.get(key)
        if df is None or column not in df.columns:
            continue
        series = df[column].copy() * scale_factor
        if ignore_negative:
            series = series.where(df[column] >= 0, np.nan)
            if zero_when_queued and "active_vehicles_network" in df.columns:
                queued = (
                    (df[column] < 0)
                    & (df["time_min"] >= 12.0)
                    & (df["time_min"] <= 135.0)
                    & (df["active_vehicles_network"] > 0)
                )
                series = series.where(~queued, 0.0)
        ax.plot(df["time_min"], series, label=label, color=color, linestyle=linestyle, linewidth=linewidth)

    ax.set_title(title)
    ax.set_xlabel("Simulation Time [min]")
    ax.set_ylabel(ylabel)
    ax.legend(loc="best", ncol=2, frameon=True)
    plt.tight_layout()
    plt.savefig(os.path.join(OUTPUT_PLOTS_DIR, output_filename))
    plt.close()

def compute_mfd_hysteresis_area(valid_df: pd.DataFrame) -> float:
    """Computes the MFD hysteresis loop area between loading and unloading branches [veh^2/h/lane]."""
    if len(valid_df) < 10:
        return 0.0
    peak_idx = valid_df["active_vehicles_network"].idxmax()
    loading = valid_df.loc[:peak_idx].groupby("active_vehicles_network")["mean_network_flow_vehh"].mean().sort_index()
    unloading = valid_df.loc[peak_idx:].groupby("active_vehicles_network")["mean_network_flow_vehh"].mean().sort_index()
    if len(loading) < 2 or len(unloading) < 2:
        return 0.0

    n_low = max(loading.index.min(), unloading.index.min())
    n_high = min(loading.index.max(), unloading.index.max())
    if n_high <= n_low:
        return 0.0

    n_grid = np.linspace(n_low, n_high, 200)
    q_load = np.interp(n_grid, loading.index.to_numpy(), loading.to_numpy())
    q_unload = np.interp(n_grid, unloading.index.to_numpy(), unloading.to_numpy())
    diff = np.maximum(0.0, q_load - q_unload)
    trapz_fn = getattr(np, "trapezoid", getattr(np, "trapz", None))
    return float(trapz_fn(diff, n_grid))


def plot_mfd(datasets: dict[str, pd.DataFrame], output_filename: str, accident_label: str) -> None:
    """Plots the Network Macroscopic Fundamental Diagram (Flow vs. Vehicle Accumulation) with hysteresis area."""
    fig, ax = plt.subplots(figsize=(10.5, 6))
    for key, (label, color, linestyle, linewidth) in SCENARIO_STYLES.items():
        df = datasets.get(key)
        if df is None or "active_vehicles_network" not in df.columns:
            continue
        valid = df[(df["active_vehicles_network"] > 20) & (df["mean_network_flow_vehh"] > 0)].copy()
        ax.scatter(valid["active_vehicles_network"], valid["mean_network_flow_vehh"], color=color, alpha=0.18, s=14)

        hyst_area = compute_mfd_hysteresis_area(valid)
        legend_label = f"{label} [Area: {hyst_area / 1e5:.2f}e5]"

        valid["bin_N"] = (valid["active_vehicles_network"] // 40) * 40 + 20
        grouped = valid.groupby("bin_N")["mean_network_flow_vehh"].agg(["mean", "count"]).reset_index()
        curve = grouped[grouped["count"] >= 2]
        ax.plot(curve["bin_N"], curve["mean"], label=legend_label, color=color, linestyle=linestyle, linewidth=linewidth)

    ax.set_title(f"Macroscopic Fundamental Diagram (MFD) — {accident_label}")
    ax.set_xlabel("Network Accumulation N [active vehicles]")
    ax.set_ylabel("Mean Network Flow Q [veh/h/lane]")
    ax.legend(loc="best", fontsize=8.5, frameon=True)
    plt.tight_layout()
    plt.savefig(os.path.join(OUTPUT_PLOTS_DIR, output_filename))
    plt.close()


def plot_fsm_timeline(accident_num: int) -> None:
    """Plots the Gantt timeline of Digital Twin FSM states and VMS1/VMS2 rerouting activations."""
    state_colors = {
        "IDLE": "#d9d9d9",
        "NORMAL": "#74c476",
        "ACCIDENT_ACTIVE": "#fb6a4a",
        "RECOVERY1": "#fdae6b",
        "RECOVERY2": "#6baed6",
    }
    strategies = [
        ("no_vms", "No VMS"),
        ("always_on", "Always-On"),
        ("auto_reroute", "Auto-Reroute"),
        ("hysteresis", "Hysteresis"),
        ("fuzzy", "Fuzzy DT"),
    ]

    fig, axes = plt.subplots(len(strategies), 1, figsize=(12, 7.5), sharex=True)
    max_time_min = 0.0

    for ax, (key, label) in zip(axes, strategies):
        df = load_dataframe(f"accident{accident_num}_{key}.csv")
        ev_path = os.path.join(REPORTS_DIR, f"accident{accident_num}_{key}_vms_events.csv")
        if df is None:
            continue
        max_time_min = max(max_time_min, df["time_min"].max())

        for i in range(len(df)):
            t0 = df["time_min"].iloc[i]
            t1 = df["time_min"].iloc[i + 1] if i + 1 < len(df) else t0 + 1.0
            state = df["fsm_state"].iloc[i]
            ax.barh(1.0, t1 - t0, left=t0, height=0.55, color=state_colors.get(state, "#cccccc"), edgecolor="none")

        if os.path.exists(ev_path):
            ev_df = pd.read_csv(ev_path)
            end_sec = df["timestamp_sec"].max()
            for idx, row in ev_df.iterrows():
                t0 = row["timestamp_sec"] / 60.0
                t1 = (ev_df["timestamp_sec"].iloc[idx + 1] if idx + 1 < len(ev_df) else end_sec) / 60.0
                if t1 <= t0:
                    continue
                if row["vms1_reroute"] == "ON":
                    ax.barh(0.35, t1 - t0, left=t0, height=0.22, color="#08519c", edgecolor="none")
                if row["vms2_reroute"] == "ON":
                    ax.barh(0.08, t1 - t0, left=t0, height=0.22, color="#3182bd", edgecolor="none")


        ax.set_yticks([0.08, 0.35, 1.0])
        ax.set_yticklabels(["VMS2", "VMS1", "FSM"], fontsize=8)
        ax.set_ylabel(label, rotation=0, labelpad=45, va="center", fontweight="bold")
        ax.set_ylim(-0.15, 1.45)

    axes[-1].set_xlabel("Simulation Time [min]")
    axes[-1].set_xlim(0, max_time_min)
    legend_handles = [mpatches.Patch(color=c, label=s) for s, c in state_colors.items()] + [
        mpatches.Patch(color="#08519c", label="VMS1 / VMS2 Rerouting ON")
    ]
    fig.legend(handles=legend_handles, loc="upper center", ncol=6, frameon=True, bbox_to_anchor=(0.5, 0.99))
    fig.suptitle(f"Digital Twin FSM States & VMS Rerouting Timeline — Accident {accident_num}", y=1.02, fontweight="bold")
    plt.tight_layout()
    plt.savefig(os.path.join(OUTPUT_PLOTS_DIR, f"acc{accident_num}_07_timeline_FSM_VMS.png"), bbox_inches="tight")
    plt.close()


def plot_summary_3x3(datasets: dict[str, pd.DataFrame], output_filename: str, accident_label: str) -> None:
    """Plots a 4x2 (8-panel) comparative dashboard of key corridor KPIs."""
    valid_keys = [k for k in SCENARIO_STYLES if datasets.get(k) is not None]
    if not valid_keys:
        return

    names = [SCENARIO_STYLES[k][0].replace(" (Baseline)", "") for k in valid_keys]
    colors = [SCENARIO_STYLES[k][1] for k in valid_keys]

    m = {
        "diverted_pct": [],
        "speed_a7": [],
        "speed_dn1b": [],
        "clear_a7": [],
        "clear_dn1b": [],
        "delay_a7": [],
        "delay_dn1b": [],
        "tt_a7": [],
        "tt_dn1b": [],
        "fuel_total": [],
        "poll_a7": [],
        "poll_dn1b": [],
        "poll_total": [],
    }

    for k in valid_keys:
        d = datasets[k]
        last = d.iloc[-1]

        m["diverted_pct"].append(float(last.get("diverted_traffic_pct", 0.0)))
        m["speed_a7"].append(float(last.get("mean_speed_A7_demand_kmh", 0.0)))
        m["speed_dn1b"].append(float(last.get("mean_speed_DN1B_local_kmh", 0.0)))

        exit_a7 = max(float(last.get("last_exit_A7_only_SN", 0.0)), float(last.get("last_exit_rerouted_SN", 0.0)))
        exit_dn = max(float(last.get("last_exit_DN1B_only_SN", 0.0)), float(last.get("last_exit_DN1B_NS", 0.0)))
        m["clear_a7"].append(exit_a7 / 60.0)
        m["clear_dn1b"].append(exit_dn / 60.0)

        m["delay_a7"].append(float(last.get("mean_time_loss_A7_demand_sec", 0.0)))
        m["delay_dn1b"].append(float(last.get("mean_time_loss_DN1B_local_sec", 0.0)))

        m["tt_a7"].append(float(last.get("mean_travel_time_A7_demand_sec", 0.0)) / 60.0)
        m["tt_dn1b"].append(float(last.get("mean_travel_time_DN1B_local_sec", 0.0)) / 60.0)

        m["fuel_total"].append(float(last.get("total_fuel_liters", 0.0)))

        p_a7 = float(last.get("pollutants_A7_demand_kg", 0.0))
        p_dn = float(last.get("pollutants_DN1B_local_kg", 0.0))
        m["poll_a7"].append(p_a7)
        m["poll_dn1b"].append(p_dn)
        m["poll_total"].append(p_a7 + p_dn)

    fig, axes = plt.subplots(4, 2, figsize=(15, 18))
    x = np.arange(len(names))
    w = 0.36

    def draw_single(ax, vals, title, unit, fmt="{:.1f}"):
        bars = ax.bar(x, vals, color=colors, edgecolor="black", linewidth=0.6)
        ymax = max(vals) if vals and max(vals) > 0 else 1.0
        ax.set_ylim(0, ymax * 1.16)
        ax.set_xticks(x)
        ax.set_xticklabels(names, rotation=22, fontsize=8.5)
        ax.set_title(title, fontsize=10.5, fontweight="bold")
        ax.set_ylabel(unit, fontsize=9)
        ax.grid(axis="y", linestyle="--", alpha=0.4)
        for b in bars:
            h = b.get_height()
            ax.text(b.get_x() + b.get_width() / 2.0, h + ymax * 0.02, fmt.format(h), ha="center", va="bottom", fontsize=7.5)

    def draw_grouped(ax, vals_a7, vals_dn, title, unit, fmt="{:.1f}"):
        b1 = ax.bar(x - w / 2, vals_a7, w, label="A7 Demand", color="#1f77b4", edgecolor="black", linewidth=0.6)
        b2 = ax.bar(x + w / 2, vals_dn, w, label="DN1B Local", color="#ff7f0e", edgecolor="black", linewidth=0.6)
        ymax = max(max(vals_a7, default=0.0), max(vals_dn, default=0.0))
        ymax = ymax if ymax > 0 else 1.0
        ax.set_ylim(0, ymax * 1.18)
        ax.set_xticks(x)
        ax.set_xticklabels(names, rotation=22, fontsize=8.5)
        ax.set_title(title, fontsize=10.5, fontweight="bold")
        ax.set_ylabel(unit, fontsize=9)
        ax.legend(fontsize=8, loc="upper right", frameon=True)
        ax.grid(axis="y", linestyle="--", alpha=0.4)
        for b in b1:
            h = b.get_height()
            ax.text(b.get_x() + b.get_width() / 2.0, h + ymax * 0.02, fmt.format(h), ha="center", va="bottom", fontsize=6.8)
        for b in b2:
            h = b.get_height()
            ax.text(b.get_x() + b.get_width() / 2.0, h + ymax * 0.02, fmt.format(h), ha="center", va="bottom", fontsize=6.8)

    draw_single(axes[0, 0], m["diverted_pct"], "1. Diverted A7 Traffic Share [%]", "%", "{:.1f}%")
    draw_grouped(axes[0, 1], m["speed_a7"], m["speed_dn1b"], "2. Mean Speed: A7 Demand vs. DN1B Local [km/h]", "km/h", "{:.1f}")
    draw_grouped(axes[1, 0], m["clear_a7"], m["clear_dn1b"], "3. Clearance Time: A7 Demand vs. DN1B Local [min]", "min", "{:.1f}")
    draw_grouped(axes[1, 1], m["delay_a7"], m["delay_dn1b"], "4. Mean Delay: A7 Demand vs. DN1B Local [s/veh]", "s/veh", "{:.0f}")
    draw_grouped(axes[2, 0], m["tt_a7"], m["tt_dn1b"], "5. Mean Travel Time: A7 Demand vs. DN1B Local [min/veh]", "min/veh", "{:.1f}")
    draw_single(axes[2, 1], m["fuel_total"], "6. Total Fuel Consumption [L]", "Liters", "{:.1f}")
    draw_grouped(axes[3, 0], m["poll_a7"], m["poll_dn1b"], "7. Air Pollutants: A7 Demand vs. DN1B Local [kg]", "kg", "{:.1f}")
    draw_single(axes[3, 1], m["poll_total"], "8. Total Air Pollutants (CO+NOx+HC+PMx) [kg]", "kg", "{:.1f}")

    fig.suptitle(f"Executive Summary Dashboard — {accident_label}", fontsize=13, fontweight="bold", y=0.995)
    plt.tight_layout(rect=[0, 0, 1, 0.985])
    plt.savefig(os.path.join(OUTPUT_PLOTS_DIR, output_filename), dpi=150)
    plt.close()


def generate_all_plots() -> None:
    """Generates the complete suite of 16 comparative PNG figures for Accident 1 and Accident 2."""
    os.makedirs(OUTPUT_PLOTS_DIR, exist_ok=True)
    df_free = load_dataframe("free_traffic.csv")

    for acc_num in (1, 2):
        datasets = {"free_traffic": df_free}
        for sc in ACCIDENT_SCENARIOS:
            datasets[sc] = load_dataframe(f"accident{acc_num}_{sc}.csv")

        if all(v is None for k, v in datasets.items() if k != "free_traffic"):
            continue

        plot_time_series(
            datasets, "A7_J2_speed_SN",
            f"A7_J2 Mean Speed (Upstream of Incident) — Accident {acc_num}",
            "Speed [km/h]", f"acc{acc_num}_01_speed_A7_J2.png", scale_factor=3.6, zero_when_queued=True
        )
        plot_time_series(
            datasets, "A7_J3_speed_SN",
            f"A7_J3 Mean Speed (Downstream Exit) — Accident {acc_num}",
            "Speed [km/h]", f"acc{acc_num}_02_speed_A7_J3.png", scale_factor=3.6, zero_when_queued=False
        )
        plot_time_series(
            datasets, "DN1B_mean_speed_SN",
            f"DN1B Mean Speed (South -> North Diversion Direction) — Accident {acc_num}",
            "Speed [km/h]", f"acc{acc_num}_03_speed_DN1B_SN.png", scale_factor=3.6, zero_when_queued=True
        )

        plot_time_series(
            datasets, "DN1B_mean_speed_NS",
            f"DN1B Mean Speed (North -> South Counter-Flow) — Accident {acc_num}",
            "Speed [km/h]", f"acc{acc_num}_04_speed_DN1B_NS.png", scale_factor=3.6
        )
        plot_time_series(
            datasets, "total_time_loss_SN",
            f"Cumulative Delay (Time Loss) South -> North — Accident {acc_num}",
            "Time Loss [veh·hours / min]", f"acc{acc_num}_05_delay_SN.png", scale_factor=1.0 / 3600.0, ignore_negative=False
        )
        plot_mfd(datasets, f"acc{acc_num}_06_MFD.png", f"Accident {acc_num}")
        plot_fsm_timeline(acc_num)
        plot_summary_3x3(datasets, f"acc{acc_num}_08_summary_3x3.png", f"Accident {acc_num}")

    print(f"[PLOTS] All plots successfully generated in {OUTPUT_PLOTS_DIR}")


if __name__ == "__main__":
    generate_all_plots()


