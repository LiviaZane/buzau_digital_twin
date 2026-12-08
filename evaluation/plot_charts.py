import glob
import os
import pandas as pd
import matplotlib.pyplot as plt
import numpy as np

BASE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REPORTS_DIR = os.path.join(BASE_DIR, "reports")


def load_scenario_csv(filepath: str) -> pd.DataFrame:
    """
    Reads an individual scenario summary CSV file and tags every row with
    its corresponding scenario identifier derived from the filename.
    """
    scenario_name = os.path.splitext(os.path.basename(filepath))[0]
    df_raw = pd.read_csv(filepath)
    df_raw["Scenario"] = scenario_name
    df_raw["Name"] = df_raw["Road_or_Sensor"]
    return df_raw


def _annotate_bars(ax, bar_rects, fmt="{:.1f}"):
    """Places numeric value labels directly above each positive bar."""
    for rect in bar_rects:
        height = rect.get_height()
        if pd.notna(height) and height > 0:
            ax.annotate(
                fmt.format(height),
                xy=(rect.get_x() + rect.get_width() / 2, height),
                xytext=(0, 3),
                textcoords="offset points",
                ha="center",
                fontsize=8,
            )


def compute_hysteresis_area(
    mfd_df: pd.DataFrame, baseline_df: pd.DataFrame | None = None
) -> tuple[np.ndarray, np.ndarray, float]:
    """
    Computes the Macroscopic Fundamental Diagram (MFD) congestion hysteresis
    loop area using the shoelace polygon formula between the free-traffic
    baseline trajectory and the incident trajectory (1800s <= Time_s <= 6000s).
    """
    mfd_incident_window = mfd_df[
        (mfd_df["Time_s"] >= 1800) & (mfd_df["Time_s"] <= 6000)
    ].copy()
    if len(mfd_incident_window) < 4:
        mfd_incident_window = mfd_df.copy()

    density_k = (
        mfd_incident_window["Density_k_veh_km"]
        .rolling(window=5, min_periods=1)
        .mean()
        .to_numpy()
    )
    flow_q = (
        mfd_incident_window["Flow_q_veh_h"]
        .rolling(window=5, min_periods=1)
        .mean()
        .to_numpy()
    )

    if baseline_df is None:
        return density_k, flow_q, 0.0

    mfd_baseline_window = baseline_df[
        (baseline_df["Time_s"] >= 1800) & (baseline_df["Time_s"] <= 6000)
    ].copy()
    baseline_density_k = (
        mfd_baseline_window["Density_k_veh_km"]
        .rolling(window=5, min_periods=1)
        .mean()
        .to_numpy()
    )
    baseline_flow_q = (
        mfd_baseline_window["Flow_q_veh_h"]
        .rolling(window=5, min_periods=1)
        .mean()
        .to_numpy()
    )

    sample_count = min(len(density_k), len(baseline_density_k))
    if sample_count < 3:
        return density_k, flow_q, 0.0

    k_loop = np.concatenate(
        [density_k[:sample_count], baseline_density_k[:sample_count][::-1]]
    )
    q_loop = np.concatenate(
        [flow_q[:sample_count], baseline_flow_q[:sample_count][::-1]]
    )
    k_closed = np.append(k_loop, k_loop[0])
    q_closed = np.append(q_loop, q_loop[0])
    area = 0.5 * abs(
        np.dot(k_closed[:-1], q_closed[1:]) - np.dot(q_closed[:-1], k_closed[1:])
    )
    return density_k, flow_q, float(area)

def plot_mfd_hysteresis(group_tag: str, group_title: str):
    """
    Plots the MFD trajectories (Flow vs. Density) and compares the resulting
    hysteresis deviation areas across all control strategies for an incident case.
    """
    loc_lower = group_tag.lower()
    scenario_map = [
        ("free_traffic", "Free Traffic (Baseline)", "#7f7f7f", "--"),
        (f"accident_{loc_lower}_no_vms", "No VMS", "#d62728", "-"),
        (f"accident_{loc_lower}_auto_reroute", "Auto-Reroute (Waze)", "#9467bd", "-"),
        (f"accident_{loc_lower}_vms_fuzzy", "VMS Fuzzy (Proposed)", "#2ca02c", "-"),
        (f"accident_{loc_lower}_vms_threshold", "VMS Threshold", "#ff7f0e", "-"),
        (f"accident_{loc_lower}_vms_always_on", "VMS Always On", "#1f77b4", "-"),
    ]

    free_path = os.path.join(REPORTS_DIR, "mfd_free_traffic.csv")
    df_free = pd.read_csv(free_path) if os.path.exists(free_path) else None

    fig, (ax_mfd_trajectory, ax_hysteresis_area) = plt.subplots(1, 2, figsize=(16, 6.5))
    fig.suptitle(
        f"Macroscopic Fundamental Diagram (MFD) & Hysteresis Loop Area — {group_title}",
        fontsize=13,
        fontweight="bold",
    )

    areas, labels, colors = [], [], []
    has_any_mfd = False

    for sc_key, label, color, line_style in scenario_map:
        mfd_tag = sc_key.replace("accident_", "")
        path = os.path.join(REPORTS_DIR, f"mfd_{mfd_tag}.csv")
        if not os.path.exists(path):
            continue

        mfd_df = pd.read_csv(path)
        if len(mfd_df) < 4:
            continue

        has_any_mfd = True
        smoothed_density, smoothed_flow, area = compute_hysteresis_area(
            mfd_df, df_free if sc_key != "free_traffic" else None
        )

        line_width = 2.4 if "fuzzy" in sc_key else 1.6
        legend_lbl = (
            f"{label}" if sc_key == "free_traffic" else f"{label} (Area: {area:.1f})"
        )
        ax_mfd_trajectory.plot(
            smoothed_density,
            smoothed_flow,
            label=legend_lbl,
            color=color,
            linestyle=line_style,
            linewidth=line_width,
        )
        ax_mfd_trajectory.scatter(
            smoothed_density[0], smoothed_flow[0], color=color, s=35, zorder=5
        )

        if sc_key != "free_traffic":
            areas.append(area)
            labels.append(label)
            colors.append(color)

    if not has_any_mfd:
        plt.close(fig)
        return

    ax_mfd_trajectory.set_title(
        "Network MFD Trajectory (Active Window: 1800s – 6000s)", fontweight="bold"
    )
    ax_mfd_trajectory.set_xlabel("Network Density k (veh/km)")
    ax_mfd_trajectory.set_ylabel("Network Flow q (veh/h)")
    ax_mfd_trajectory.grid(True, linestyle="--", alpha=0.5)
    ax_mfd_trajectory.legend(loc="best", fontsize=8.5)

    if areas:
        area_bars = ax_hysteresis_area.bar(
            range(len(areas)), areas, color=colors, width=0.55
        )
        ax_hysteresis_area.set_title(
            "MFD Hysteresis Deviation Area vs. Free Traffic (Lower = Better)",
            fontweight="bold",
        )
        ax_hysteresis_area.set_ylabel("Hysteresis Area (veh² / (km·h))")
        ax_hysteresis_area.set_xticks(range(len(areas)))
        ax_hysteresis_area.set_xticklabels(labels, rotation=20, ha="right")
        ax_hysteresis_area.grid(axis="y", linestyle="--", alpha=0.5)
        ax_hysteresis_area.set_ylim(0, max(areas) * 1.22)
        _annotate_bars(ax_hysteresis_area, area_bars, "{:.1f}")

    plt.tight_layout(rect=[0, 0, 1, 0.94])
    out_path = os.path.join(REPORTS_DIR, f"mfd_hysteresis_{group_tag}.png")
    plt.savefig(out_path, dpi=300)
    plt.close(fig)
    print(f"\033[92m[dt_physical_twin]\033[0m MFD Hysteresis chart saved to '{out_path}'!")


def generate_group_outputs(df_subset: pd.DataFrame, group_tag: str, group_title: str):
    """
    Exports the consolidated master summary CSV and generates four 300-DPI
    figures for a given incident case (J2 or J3).
    """
    gen_sn = df_subset[
        (df_subset["Category"] == "General")
        & (df_subset["Direction"] == "South -> North")
    ]
    scenarios = gen_sn["Scenario"].unique()

    if not any("accident_" in s for s in scenarios):
        return

    summary_path = os.path.join(REPORTS_DIR, f"master_summary_{group_tag}.csv")
    df_subset.to_csv(summary_path, index=False)
    print(f"\033[92m[dt_physical_twin]\033[0m Master summary saved to '{summary_path}'!")

    a7_data = gen_sn[gen_sn["Name"] == "A7"].set_index("Scenario").reindex(scenarios)
    dn1b_data = (
        gen_sn[gen_sn["Name"] == "DN1B"].set_index("Scenario").reindex(scenarios)
    )

    has_subgroups = "A7_Rerouted" in gen_sn["Name"].values
    if has_subgroups:
        a7_only_data = (
            gen_sn[gen_sn["Name"] == "A7_Only"].set_index("Scenario").reindex(scenarios)
        )
        a7_rerouted_data = (
            gen_sn[gen_sn["Name"] == "A7_Rerouted"]
            .set_index("Scenario")
            .reindex(scenarios)
        )

    sens_sn = df_subset[
        (df_subset["Category"] == "Sensor")
        & (df_subset["Direction"] == "South -> North")
    ]
    a7_j3_sensor = (
        sens_sn[sens_sn["Name"] == "A7 - Before Junction 3 (North - Buzau S)"]
        .set_index("Scenario")
        .reindex(scenarios)
    )
    dn1b_j3_sensor = (
        sens_sn[sens_sn["Name"] == "DN1B - Midpoint 2 (Between J2 and J3)"]
        .set_index("Scenario")
        .reindex(scenarios)
    )

    x_positions = np.arange(len(scenarios))
    bar_width = 0.35

    fig, axes = plt.subplots(3, 3, figsize=(18, 15))
    axes = axes.flatten()
    fig.suptitle(
        f"Corridor Performance Comparison — {group_title}",
        fontsize=14,
        fontweight="bold",
    )

    general_metrics = [
        ("Avg_Speed_kmh", "Average Speed (km/h)", "km/h", "{:.1f}"),
        ("Avg_Time_min", "Average Travel Time (min)", "Minutes", "{:.1f}"),
        ("Time_Loss_min", "Average Time Loss (min)", "Minutes", "{:.1f}"),
        ("Congestion_pct", "Congestion Level (%)", "%", "{:.1f}"),
    ]

    for ax, (col, title, ylabel, fmt) in zip(axes[:4], general_metrics):
        bars_a7 = ax.bar(
            x_positions - bar_width / 2,
            a7_data[col],
            bar_width,
            label="A7 Demand (Total Origin)",
            color="#1f77b4",
        )
        bars_dn1b = ax.bar(
            x_positions + bar_width / 2,
            dn1b_data[col],
            bar_width,
            label="DN1B Local Traffic",
            color="#ff7f0e",
        )
        ax.set_title(title, fontweight="bold")
        ax.set_ylabel(ylabel)
        ax.set_xticks(x_positions)
        ax.set_xticklabels(scenarios, rotation=22, ha="right")
        ax.grid(axis="y", linestyle="--", alpha=0.5)
        max_val = max(a7_data[col].max(), dn1b_data[col].max())
        if pd.notna(max_val) and max_val > 0:
            ax.set_ylim(0, max_val * 1.24)
        ax.legend(loc="upper right", fontsize=8.5)
        _annotate_bars(ax, list(bars_a7) + list(bars_dn1b), fmt)

    ax_mainline_vs_rerouted = axes[4]
    if has_subgroups:
        bars_mainline = ax_mainline_vs_rerouted.bar(
            x_positions - bar_width / 2,
            a7_only_data["Avg_Time_min"],
            bar_width,
            label="A7 Non-Diverted (Mainline)",
            color="#d62728",
        )
        bars_rerouted = ax_mainline_vs_rerouted.bar(
            x_positions + bar_width / 2,
            a7_rerouted_data["Avg_Time_min"],
            bar_width,
            label="A7 Rerouted Cars (via DN1B)",
            color="#2ca02c",
        )
        ax_mainline_vs_rerouted.set_title(
            "Travel Time: Mainline vs. Rerouted Cars", fontweight="bold"
        )
        ax_mainline_vs_rerouted.set_ylabel("Minutes")
        max_travel_time = max(
            a7_only_data["Avg_Time_min"].max(),
            a7_rerouted_data["Avg_Time_min"].max(),
        )
        if pd.notna(max_travel_time) and max_travel_time > 0:
            ax_mainline_vs_rerouted.set_ylim(0, max_travel_time * 1.26)
        _annotate_bars(
            ax_mainline_vs_rerouted, list(bars_mainline) + list(bars_rerouted), "{:.1f}"
        )
    else:
        bars_mainline = ax_mainline_vs_rerouted.bar(
            x_positions - bar_width / 2,
            a7_j3_sensor["Vehicles"],
            bar_width,
            label="A7 - Before J3 (Buzău S)",
            color="#1f77b4",
        )
        bars_rerouted = ax_mainline_vs_rerouted.bar(
            x_positions + bar_width / 2,
            dn1b_j3_sensor["Vehicles"],
            bar_width,
            label="DN1B - Midpoint 2 (J2–J3)",
            color="#ff7f0e",
        )
        ax_mainline_vs_rerouted.set_title(
            "Effective Vehicle Flow near J3 (veh)", fontweight="bold"
        )
        ax_mainline_vs_rerouted.set_ylabel("Vehicles")
        _annotate_bars(
            ax_mainline_vs_rerouted, list(bars_mainline) + list(bars_rerouted), "{:.0f}"
        )

    ax_mainline_vs_rerouted.set_xticks(x_positions)
    ax_mainline_vs_rerouted.set_xticklabels(scenarios, rotation=22, ha="right")
    ax_mainline_vs_rerouted.grid(axis="y", linestyle="--", alpha=0.5)
    ax_mainline_vs_rerouted.legend(loc="upper right", fontsize=8.5)
    ax_last_vehicle_exit = axes[5]
    exit_df = df_subset[df_subset["Category"] == "Exit_Timestamp"]
    if not exit_df.empty:
        flow_specs = [
            ("Last Vehicle - A7 Only", "South -> North", "A7 Only (S->N)", "#1f77b4"),
            ("Last Vehicle - A7 Rerouted", "South -> North", "A7 Rerouted (S->N)", "#2ca02c"),
            ("Last Vehicle - DN1B Local", "South -> North", "DN1B Local (S->N)", "#ff7f0e"),
            ("Last Vehicle - DN1B Local", "North -> South", "DN1B Local (N->S)", "#9467bd"),
        ]
        narrow_bar_width = 0.20
        max_exit = 0.0
        for idx, (road_name, direction, lbl, color_hex) in enumerate(flow_specs):
            sub_df = (
                exit_df[
                    (exit_df["Name"] == road_name)
                    & (exit_df["Direction"] == direction)
                ]
                .set_index("Scenario")
                .reindex(scenarios)
            )
            exit_vals = sub_df["Avg_Time_min"].fillna(0.0)
            if exit_vals.max() > max_exit:
                max_exit = float(exit_vals.max())
            offset = (idx - 1.5) * narrow_bar_width
            exit_bars = ax_last_vehicle_exit.bar(
                x_positions + offset,
                exit_vals,
                narrow_bar_width,
                label=lbl,
                color=color_hex,
            )
            for rect in exit_bars:
                height = rect.get_height()
                if pd.notna(height) and height > 0:
                    ax_last_vehicle_exit.annotate(
                        f"{height:.0f}",
                        xy=(rect.get_x() + rect.get_width() / 2, height),
                        xytext=(0, 3),
                        textcoords="offset points",
                        ha="center",
                        fontsize=7,
                        rotation=90,
                    )

        ax_last_vehicle_exit.set_title(
            "Network Clearance: Last Vehicle Exit Time (min)", fontweight="bold"
        )
        ax_last_vehicle_exit.set_ylabel("Simulation Minute")
        ax_last_vehicle_exit.set_xticks(x_positions)
        ax_last_vehicle_exit.set_xticklabels(scenarios, rotation=22, ha="right")
        ax_last_vehicle_exit.grid(axis="y", linestyle="--", alpha=0.5)
        if max_exit > 0:
            ax_last_vehicle_exit.set_ylim(0, max_exit * 1.28)
        ax_last_vehicle_exit.legend(loc="upper right", fontsize=7.5, ncol=2)
    else:
        ax_last_vehicle_exit.set_visible(False)

    ax_diverted_share = axes[6]
    if has_subgroups:
        diverted_pct = (
            a7_rerouted_data["Vehicles"].fillna(0.0) / a7_data["Vehicles"]
        ) * 100.0
        bars_diverted = ax_diverted_share.bar(
            x_positions, diverted_pct, width=0.52, color="#2ca02c"
        )
        ax_diverted_share.set_title(
            "Diverted Traffic Share (% of A7 Demand)", fontweight="bold"
        )
        ax_diverted_share.set_ylabel("Rerouted Vehicles (%)")
        ax_diverted_share.set_xticks(x_positions)
        ax_diverted_share.set_xticklabels(scenarios, rotation=22, ha="right")
        ax_diverted_share.grid(axis="y", linestyle="--", alpha=0.5)
        if pd.notna(diverted_pct.max()) and diverted_pct.max() > 0:
            ax_diverted_share.set_ylim(0, diverted_pct.max() * 1.24)
        _annotate_bars(ax_diverted_share, bars_diverted, "{:.1f}%")
    else:
        ax_diverted_share.set_visible(False)

    ax_fuel_consumption = axes[7]
    if (
        "Fuel_L" in a7_data.columns
        and a7_data["Fuel_L"].notna().any()
        and a7_data["Fuel_L"].max() > 0
    ):
        bars_fuel_a7 = ax_fuel_consumption.bar(
            x_positions - bar_width / 2,
            a7_data["Fuel_L"],
            bar_width,
            label="A7 Demand (Motorway + Rerouted)",
            color="#1f77b4",
        )
        bars_fuel_dn1b = ax_fuel_consumption.bar(
            x_positions + bar_width / 2,
            dn1b_data["Fuel_L"],
            bar_width,
            label="DN1B Local Traffic",
            color="#ff7f0e",
        )
        ax_fuel_consumption.set_title("Total Fuel Consumption (L)", fontweight="bold")
        ax_fuel_consumption.set_ylabel("Fuel (Liters)")
        ax_fuel_consumption.set_xticks(x_positions)
        ax_fuel_consumption.set_xticklabels(scenarios, rotation=22, ha="right")
        ax_fuel_consumption.grid(axis="y", linestyle="--", alpha=0.5)
        max_fuel = max(a7_data["Fuel_L"].max(), dn1b_data["Fuel_L"].max())
        if pd.notna(max_fuel) and max_fuel > 0:
            ax_fuel_consumption.set_ylim(0, max_fuel * 1.24)
        ax_fuel_consumption.legend(loc="upper right", fontsize=8.5)
        _annotate_bars(
            ax_fuel_consumption, list(bars_fuel_a7) + list(bars_fuel_dn1b), "{:.0f}"
        )
    else:
        ax_fuel_consumption.set_visible(False)

    ax_air_pollutants = axes[8]
    if (
        "Pollutants_kg" in a7_data.columns
        and a7_data["Pollutants_kg"].notna().any()
        and a7_data["Pollutants_kg"].max() > 0
    ):
        bars_pollutants_a7 = ax_air_pollutants.bar(
            x_positions - bar_width / 2,
            a7_data["Pollutants_kg"],
            bar_width,
            label="A7 Demand (Motorway + Rerouted)",
            color="#1f77b4",
        )
        bars_pollutants_dn1b = ax_air_pollutants.bar(
            x_positions + bar_width / 2,
            dn1b_data["Pollutants_kg"],
            bar_width,
            label="DN1B Local Traffic",
            color="#ff7f0e",
        )
        ax_air_pollutants.set_title(
            "Total Air Pollutants (CO + NOx + HC + PMx)", fontweight="bold"
        )
        ax_air_pollutants.set_ylabel("Pollutants (kg)")
        ax_air_pollutants.set_xticks(x_positions)
        ax_air_pollutants.set_xticklabels(scenarios, rotation=22, ha="right")
        ax_air_pollutants.grid(axis="y", linestyle="--", alpha=0.5)
        max_pollutants = max(
            a7_data["Pollutants_kg"].max(), dn1b_data["Pollutants_kg"].max()
        )
        if pd.notna(max_pollutants) and max_pollutants > 0:
            ax_air_pollutants.set_ylim(0, max_pollutants * 1.24)
        ax_air_pollutants.legend(loc="upper right", fontsize=8.5)
        _annotate_bars(
            ax_air_pollutants,
            list(bars_pollutants_a7) + list(bars_pollutants_dn1b),
            "{:.1f}",
        )
    else:
        ax_air_pollutants.set_visible(False)

    plt.tight_layout(rect=[0, 0, 1, 0.96])
    chart1_path = os.path.join(REPORTS_DIR, f"corridor_comparison_A7_DN1B_{group_tag}.png")
    plt.savefig(chart1_path, dpi=300)
    plt.close(fig)
    print(f"\033[92m[dt_physical_twin]\033[0m Chart saved to '{chart1_path}'!")


    p1_name = "DN1B - Midpoint 1 (Between J1 and J2)"
    p2_name = "DN1B - Midpoint 2 (Between J2 and J3)"
    sensors_dn1b = df_subset[
        (df_subset["Category"] == "Sensor")
        & (df_subset["Name"].isin([p1_name, p2_name]))
    ]

    p1_data = (
        sensors_dn1b[sensors_dn1b["Name"] == p1_name]
        .set_index("Scenario")
        .reindex(scenarios)
    )
    p2_data = (
        sensors_dn1b[sensors_dn1b["Name"] == p2_name]
        .set_index("Scenario")
        .reindex(scenarios)
    )

    fig2, axes2 = plt.subplots(1, 2, figsize=(13, 5.5))
    fig2.suptitle(
        f"DN1B Midpoint Sensors (P1 & P2) — {group_title}",
        fontsize=13,
        fontweight="bold",
    )

    sensor_metrics = [
        ("Avg_Speed_kmh", "DN1B Sensor Mean Speed (km/h)", "Mean Speed (km/h)"),
        ("Vehicles", "DN1B Sensor Vehicle Volume", "Vehicle Count"),
    ]

    for ax, (col, title, ylabel) in zip(axes2, sensor_metrics):
        bars_sensor_p1 = ax.bar(
            x_positions - bar_width / 2,
            p1_data[col],
            bar_width,
            label="P1 (Between J1 and J2)",
            color="#2ca02c",
        )
        bars_sensor_p2 = ax.bar(
            x_positions + bar_width / 2,
            p2_data[col],
            bar_width,
            label="P2 (Between J2 and J3)",
            color="#d62728",
        )
        ax.set_title(title, fontweight="bold")
        ax.set_ylabel(ylabel)
        ax.set_xticks(x_positions)
        ax.set_xticklabels(scenarios, rotation=22, ha="right")
        ax.grid(axis="y", linestyle="--", alpha=0.5)
        max_sensor_val = max(p1_data[col].max(), p2_data[col].max())
        if pd.notna(max_sensor_val) and max_sensor_val > 0:
            ax.set_ylim(0, max_sensor_val * 1.22)
        ax.legend(loc="upper right")
        fmt = "{:.1f}" if col == "Avg_Speed_kmh" else "{:.0f}"
        _annotate_bars(ax, list(bars_sensor_p1) + list(bars_sensor_p2), fmt)

    plt.tight_layout(rect=[0, 0, 1, 0.95])
    chart2_path = os.path.join(REPORTS_DIR, f"dn1b_sensors_P1_P2_{group_tag}.png")
    plt.savefig(chart2_path, dpi=300)
    plt.close(fig2)
    print(f"\033[92m[dt_physical_twin]\033[0m Chart saved to '{chart2_path}'!")

    total_veh = a7_data["Vehicles"] + dn1b_data["Vehicles"]
    total_loss_veh_hrs = (
        (a7_data["Time_Loss_min"] * a7_data["Vehicles"])
        + (dn1b_data["Time_Loss_min"] * dn1b_data["Vehicles"])
    ) / 60.0
    weighted_speed_kmh = (
        (a7_data["Avg_Speed_kmh"] * a7_data["Vehicles"])
        + (dn1b_data["Avg_Speed_kmh"] * dn1b_data["Vehicles"])
    ) / total_veh

    fig3, axes3 = plt.subplots(1, 2, figsize=(13, 5.5))
    fig3.suptitle(
        f"Network-Wide Corridor Resilience (A7 + DN1B Combined) — {group_title}",
        fontsize=13,
        fontweight="bold",
    )

    ax_total_delay = axes3[0]
    bars_loss = ax_total_delay.bar(
        x_positions, total_loss_veh_hrs, width=0.52, color="#9467bd"
    )
    ax_total_delay.set_title(
        "Total Corridor Delay / Time Loss (veh·hours)", fontweight="bold"
    )
    ax_total_delay.set_ylabel("Vehicle-Hours Lost (Lower = Better)")
    ax_total_delay.set_xticks(x_positions)
    ax_total_delay.set_xticklabels(scenarios, rotation=22, ha="right")
    ax_total_delay.grid(axis="y", linestyle="--", alpha=0.5)
    if pd.notna(total_loss_veh_hrs.max()) and total_loss_veh_hrs.max() > 0:
        ax_total_delay.set_ylim(0, total_loss_veh_hrs.max() * 1.20)
    _annotate_bars(ax_total_delay, bars_loss, "{:.0f}")

    ax_weighted_speed = axes3[1]
    bars_speed = ax_weighted_speed.bar(
        x_positions, weighted_speed_kmh, width=0.52, color="#17becf"
    )
    ax_weighted_speed.set_title(
        "Corridor Weighted Mean Speed (km/h)", fontweight="bold"
    )
    ax_weighted_speed.set_ylabel("Speed (km/h) (Higher = Better)")
    ax_weighted_speed.set_xticks(x_positions)
    ax_weighted_speed.set_xticklabels(scenarios, rotation=22, ha="right")
    ax_weighted_speed.grid(axis="y", linestyle="--", alpha=0.5)
    if pd.notna(weighted_speed_kmh.max()) and weighted_speed_kmh.max() > 0:
        ax_weighted_speed.set_ylim(0, weighted_speed_kmh.max() * 1.20)
    _annotate_bars(ax_weighted_speed, bars_speed, "{:.1f}")

    plt.tight_layout(rect=[0, 0, 1, 0.94])
    chart3_path = os.path.join(
        REPORTS_DIR, f"corridor_network_resilience_{group_tag}.png"
    )
    plt.savefig(chart3_path, dpi=300)
    plt.close(fig3)
    print(f"\033[92m[dt_physical_twin]\033[0m Chart saved to '{chart3_path}'!")

    plot_mfd_hysteresis(group_tag, group_title)


def run_analytics():
    """
    Scans the reports/ directory for scenario summary CSVs and generates
    consolidated comparison tables and figures separately for Case A (J3)
    and Case B (J2).
    """
    csv_files = [
        f for f in sorted(glob.glob(os.path.join(REPORTS_DIR, "*.csv")))
        if not os.path.basename(f).startswith("master_summary_")
        and not os.path.basename(f).startswith("tabel_centralizator_")
        and not os.path.basename(f).startswith("dn1b_sensors_15s")
        and not os.path.basename(f).startswith("mfd_")
    ]

    if not csv_files:
        print(
            f"\033[92m[dt_physical_twin]\033[0m No scenario CSV files found in '{REPORTS_DIR}'. "
            "Run simulations first."
        )
        return

    all_df = pd.concat([load_scenario_csv(f) for f in csv_files], ignore_index=True)

    order_j3 = [
        "free_traffic",
        "accident_j3_no_vms",
        "accident_j3_auto_reroute",
        "accident_j3_vms_fuzzy",
        "accident_j3_vms_threshold",
        "accident_j3_vms_always_on",
    ]
    order_j2 = [
        "free_traffic",
        "accident_j2_no_vms",
        "accident_j2_auto_reroute",
        "accident_j2_vms_fuzzy",
        "accident_j2_vms_threshold",
        "accident_j2_vms_always_on",
    ]

    df_j3 = all_df[all_df["Scenario"].isin(order_j3)].copy()
    df_j3["Scenario"] = pd.Categorical(
        df_j3["Scenario"], categories=order_j3, ordered=True
    )
    df_j3 = df_j3.sort_values("Scenario")
    generate_group_outputs(df_j3, "J3", "Case A: Zero-Flow Accident near J3")

    df_j2 = all_df[all_df["Scenario"].isin(order_j2)].copy()
    df_j2["Scenario"] = pd.Categorical(
        df_j2["Scenario"], categories=order_j2, ordered=True
    )
    df_j2 = df_j2.sort_values("Scenario")
    generate_group_outputs(
        df_j2, "J2", "Case B: Shockwave Accident downstream of J2"
    )


if __name__ == "__main__":
    run_analytics()
