import glob
import os
import pandas as pd
import matplotlib.pyplot as plt
import numpy as np

BASE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REPORTS_DIR = os.path.join(BASE_DIR, "reports")


def load_scenario_csv(filepath: str) -> pd.DataFrame:
    """Reads a single scenario summary CSV and tags it with its scenario filename."""
    scenario_name = os.path.splitext(os.path.basename(filepath))[0]
    df_raw = pd.read_csv(filepath)
    df_raw["Scenario"] = scenario_name
    df_raw["Name"] = df_raw["Road_or_Sensor"]
    return df_raw


def _annotate_bars(ax, rects, fmt="{:.1f}"):
    for rect in rects:
        h = rect.get_height()
        if pd.notna(h) and h > 0:
            ax.annotate(
                fmt.format(h),
                xy=(rect.get_x() + rect.get_width() / 2, h),
                xytext=(0, 3),
                textcoords="offset points",
                ha="center",
                fontsize=8,
            )


def compute_hysteresis_area(df: pd.DataFrame, df_base: pd.DataFrame | None = None) -> tuple[np.ndarray, np.ndarray, float]:
    """
    Computes the MFD Congestion Hysteresis Loop Area as the closed-loop deviation
    between the Free-Traffic equilibrium trajectory and the incident trajectory
    during the active congestion & recovery window (1800s <= Time_s <= 6000s).
    """
    df_win = df[(df["Time_s"] >= 1800) & (df["Time_s"] <= 6000)].copy()
    if len(df_win) < 4:
        df_win = df.copy()

    k = df_win["Density_k_veh_km"].rolling(window=5, min_periods=1).mean().to_numpy()
    q = df_win["Flow_q_veh_h"].rolling(window=5, min_periods=1).mean().to_numpy()

    if df_base is None:
        return k, q, 0.0

    df_b = df_base[(df_base["Time_s"] >= 1800) & (df_base["Time_s"] <= 6000)].copy()
    kb = df_b["Density_k_veh_km"].rolling(window=5, min_periods=1).mean().to_numpy()
    qb = df_b["Flow_q_veh_h"].rolling(window=5, min_periods=1).mean().to_numpy()

    n = min(len(k), len(kb))
    if n < 3:
        return k, q, 0.0

    k_loop = np.concatenate([k[:n], kb[:n][::-1]])
    q_loop = np.concatenate([q[:n], qb[:n][::-1]])
    k_closed = np.append(k_loop, k_loop[0])
    q_closed = np.append(q_loop, q_loop[0])
    area = 0.5 * abs(np.dot(k_closed[:-1], q_closed[1:]) - np.dot(q_closed[:-1], k_closed[1:]))
    return k, q, float(area)


def plot_mfd_hysteresis(group_tag: str, group_title: str):
    """Generates MFD (Flow vs Density) hysteresis loops and compares loop areas across scenarios."""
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

    fig, (ax_mfd, ax_area) = plt.subplots(1, 2, figsize=(16, 6.5))
    fig.suptitle(
        f"Macroscopic Fundamental Diagram (MFD) & Hysteresis Loop Area — {group_title}",
        fontsize=13,
        fontweight="bold",
    )

    areas, labels, colors = [], [], []
    has_any_mfd = False

    for sc_key, label, color, ls in scenario_map:
        mfd_tag = sc_key.replace("accident_", "")
        path = os.path.join(REPORTS_DIR, f"mfd_{mfd_tag}.csv")
        if not os.path.exists(path):
            continue

        df = pd.read_csv(path)
        if len(df) < 4:
            continue

        has_any_mfd = True
        k_smooth, q_smooth, area = compute_hysteresis_area(df, df_free if sc_key != "free_traffic" else None)

        lw = 2.4 if "fuzzy" in sc_key else 1.6
        lbl = f"{label}" if sc_key == "free_traffic" else f"{label} (Area: {area:.1f})"
        ax_mfd.plot(k_smooth, q_smooth, label=lbl, color=color, linestyle=ls, linewidth=lw)
        ax_mfd.scatter(k_smooth[0], q_smooth[0], color=color, s=35, zorder=5)

        if sc_key != "free_traffic":
            areas.append(area)
            labels.append(label)
            colors.append(color)

    if not has_any_mfd:
        plt.close(fig)
        return

    ax_mfd.set_title("Network MFD Trajectory (Active Window: 1800s – 6000s)", fontweight="bold")
    ax_mfd.set_xlabel("Network Density k (veh/km)")
    ax_mfd.set_ylabel("Network Flow q (veh/h)")
    ax_mfd.grid(True, linestyle="--", alpha=0.5)
    ax_mfd.legend(loc="best", fontsize=8.5)

    if areas:
        bars = ax_area.bar(range(len(areas)), areas, color=colors, width=0.55)
        ax_area.set_title("MFD Hysteresis Deviation Area vs. Free Traffic (Lower = Better)", fontweight="bold")
        ax_area.set_ylabel("Hysteresis Area (veh² / (km·h))")
        ax_area.set_xticks(range(len(areas)))
        ax_area.set_xticklabels(labels, rotation=20, ha="right")
        ax_area.grid(axis="y", linestyle="--", alpha=0.5)
        ax_area.set_ylim(0, max(areas) * 1.22)
        _annotate_bars(ax_area, bars, "{:.1f}")

    plt.tight_layout(rect=[0, 0, 1, 0.94])
    out_path = os.path.join(REPORTS_DIR, f"mfd_hysteresis_{group_tag}.png")
    plt.savefig(out_path, dpi=300)
    plt.close(fig)
    print(f"MFD Hysteresis chart saved to '{out_path}'!")
def generate_group_outputs(df_subset: pd.DataFrame, group_tag: str, group_title: str):
    """Saves master summary CSV and generates Corridor, Sensor, Resilience & MFD PNG charts."""
    gen_sn = df_subset[(df_subset["Category"] == "General") & (df_subset["Direction"] == "South -> North")]
    scenarios = gen_sn["Scenario"].unique()

    if not any("accident_" in s for s in scenarios):
        return

    summary_path = os.path.join(REPORTS_DIR, f"master_summary_{group_tag}.csv")
    df_subset.to_csv(summary_path, index=False)
    print(f"Master summary saved to '{summary_path}'!")

    a7_data = gen_sn[gen_sn["Name"] == "A7"].set_index("Scenario").reindex(scenarios)
    dn1b_data = gen_sn[gen_sn["Name"] == "DN1B"].set_index("Scenario").reindex(scenarios)

    has_subgroups = "A7_Rerouted" in gen_sn["Name"].values
    if has_subgroups:
        a7_only_data = gen_sn[gen_sn["Name"] == "A7_Only"].set_index("Scenario").reindex(scenarios)
        a7_rerouted_data = gen_sn[gen_sn["Name"] == "A7_Rerouted"].set_index("Scenario").reindex(scenarios)

    sens_sn = df_subset[(df_subset["Category"] == "Sensor") & (df_subset["Direction"] == "South -> North")]
    a7_j3_sensor = sens_sn[sens_sn["Name"] == "A7 - Before Junction 3 (North - Buzau S)"].set_index("Scenario").reindex(scenarios)
    dn1b_j3_sensor = sens_sn[sens_sn["Name"] == "DN1B - Midpoint 2 (Between J2 and J3)"].set_index("Scenario").reindex(scenarios)

    x = np.arange(len(scenarios))
    width = 0.35

    # --- CHART 1: Corridor Performance Comparison (2x3 grid) ---
    fig, axes = plt.subplots(2, 3, figsize=(18, 10))
    axes = axes.flatten()
    fig.suptitle(f"Corridor Performance Comparison — {group_title}", fontsize=14, fontweight="bold")

    general_metrics = [
        ("Avg_Speed_kmh", "Average Speed (km/h)", "km/h", "{:.1f}"),
        ("Avg_Time_min", "Average Travel Time (min)", "Minutes", "{:.1f}"),
        ("Time_Loss_min", "Average Time Loss (min)", "Minutes", "{:.1f}"),
        ("Congestion_pct", "Congestion Level (%)", "%", "{:.1f}"),
    ]

    for ax, (col, title, ylabel, fmt) in zip(axes[:4], general_metrics):
        rects1 = ax.bar(x - width / 2, a7_data[col], width, label="A7 Demand (Total Origin)", color="#1f77b4")
        rects2 = ax.bar(x + width / 2, dn1b_data[col], width, label="DN1B Local Traffic", color="#ff7f0e")
        ax.set_title(title, fontweight="bold")
        ax.set_ylabel(ylabel)
        ax.set_xticks(x)
        ax.set_xticklabels(scenarios, rotation=22, ha="right")
        ax.grid(axis="y", linestyle="--", alpha=0.5)
        max_val = max(a7_data[col].max(), dn1b_data[col].max())
        if pd.notna(max_val) and max_val > 0:
            ax.set_ylim(0, max_val * 1.24)
        ax.legend(loc="upper right", fontsize=8.5)
        _annotate_bars(ax, list(rects1) + list(rects2), fmt)

    ax_p5 = axes[4]
    if has_subgroups:
        r_p5_1 = ax_p5.bar(x - width / 2, a7_only_data["Avg_Time_min"], width, label="A7 Non-Diverted (Mainline)", color="#d62728")
        r_p5_2 = ax_p5.bar(x + width / 2, a7_rerouted_data["Avg_Time_min"], width, label="A7 Rerouted Cars (via DN1B)", color="#2ca02c")
        ax_p5.set_title("Travel Time: Mainline vs. Rerouted Cars", fontweight="bold")
        ax_p5.set_ylabel("Minutes")
        max_p5 = max(a7_only_data["Avg_Time_min"].max(), a7_rerouted_data["Avg_Time_min"].max())
        if pd.notna(max_p5) and max_p5 > 0:
            ax_p5.set_ylim(0, max_p5 * 1.26)
        _annotate_bars(ax_p5, list(r_p5_1) + list(r_p5_2), "{:.1f}")
    else:
        r_p5_1 = ax_p5.bar(x - width / 2, a7_j3_sensor["Vehicles"], width, label="A7 - Before J3 (Buzău S)", color="#1f77b4")
        r_p5_2 = ax_p5.bar(x + width / 2, dn1b_j3_sensor["Vehicles"], width, label="DN1B - Midpoint 2 (J2–J3)", color="#ff7f0e")
        ax_p5.set_title("Effective Vehicle Flow near J3 (veh)", fontweight="bold")
        ax_p5.set_ylabel("Vehicles")
        max_p5 = max(a7_j3_sensor["Vehicles"].max(), dn1b_j3_sensor["Vehicles"].max())
        if pd.notna(max_p5) and max_p5 > 0:
            ax_p5.set_ylim(0, max_p5 * 1.24)
        _annotate_bars(ax_p5, list(r_p5_1) + list(r_p5_2), "{:.0f}")

    ax_p5.set_xticks(x)
    ax_p5.set_xticklabels(scenarios, rotation=22, ha="right")
    ax_p5.grid(axis="y", linestyle="--", alpha=0.5)
    ax_p5.legend(loc="upper right", fontsize=8.5)

    ax_nox = axes[5]
    if "Pollutants_kg" in a7_data.columns and a7_data["Pollutants_kg"].notna().any() and a7_data["Pollutants_kg"].max() > 0:
        r_nox_1 = ax_nox.bar(x - width / 2, a7_data["Pollutants_kg"], width, label="A7 Demand (Motorway + Rerouted)", color="#1f77b4")
        r_nox_2 = ax_nox.bar(x + width / 2, dn1b_data["Pollutants_kg"], width, label="DN1B Local Traffic", color="#ff7f0e")
        ax_nox.set_title("Total Air Pollutants (CO + NOx + HC + PMx)", fontweight="bold")
        ax_nox.set_ylabel("Pollutants (kg)")
        ax_nox.set_xticks(x)
        ax_nox.set_xticklabels(scenarios, rotation=22, ha="right")
        ax_nox.grid(axis="y", linestyle="--", alpha=0.5)
        max_nox = max(a7_data["Pollutants_kg"].max(), dn1b_data["Pollutants_kg"].max())
        if pd.notna(max_nox) and max_nox > 0:
            ax_nox.set_ylim(0, max_nox * 1.24)
        ax_nox.legend(loc="upper right", fontsize=8.5)
        _annotate_bars(ax_nox, list(r_nox_1) + list(r_nox_2), "{:.1f}")
    else:
        ax_nox.set_visible(False)

    plt.tight_layout(rect=[0, 0, 1, 0.96])
    chart1_path = os.path.join(REPORTS_DIR, f"corridor_comparison_A7_DN1B_{group_tag}.png")
    plt.savefig(chart1_path, dpi=300)
    plt.close(fig)
    print(f"Chart saved to '{chart1_path}'!")
    # --- CHART 2: DN1B Midpoint Sensors (P1 & P2) ---
    p1_name = "DN1B - Midpoint 1 (Between J1 and J2)"
    p2_name = "DN1B - Midpoint 2 (Between J2 and J3)"
    sensors_dn1b = df_subset[(df_subset["Category"] == "Sensor") & (df_subset["Name"].isin([p1_name, p2_name]))]

    p1_data = sensors_dn1b[sensors_dn1b["Name"] == p1_name].set_index("Scenario").reindex(scenarios)
    p2_data = sensors_dn1b[sensors_dn1b["Name"] == p2_name].set_index("Scenario").reindex(scenarios)

    fig2, axes2 = plt.subplots(1, 2, figsize=(13, 5.5))
    fig2.suptitle(f"DN1B Midpoint Sensors (P1 & P2) — {group_title}", fontsize=13, fontweight="bold")

    sensor_metrics = [
        ("Avg_Speed_kmh", "DN1B Sensor Mean Speed (km/h)", "Mean Speed (km/h)"),
        ("Vehicles", "DN1B Sensor Vehicle Volume", "Vehicle Count")
    ]

    for ax, (col, title, ylabel) in zip(axes2, sensor_metrics):
        r1 = ax.bar(x - width / 2, p1_data[col], width, label="P1 (Between J1 and J2)", color="#2ca02c")
        r2 = ax.bar(x + width / 2, p2_data[col], width, label="P2 (Between J2 and J3)", color="#d62728")
        ax.set_title(title, fontweight="bold")
        ax.set_ylabel(ylabel)
        ax.set_xticks(x)
        ax.set_xticklabels(scenarios, rotation=22, ha="right")
        ax.grid(axis="y", linestyle="--", alpha=0.5)
        max_s = max(p1_data[col].max(), p2_data[col].max())
        if pd.notna(max_s) and max_s > 0:
            ax.set_ylim(0, max_s * 1.22)
        ax.legend(loc="upper right")
        fmt = "{:.1f}" if col == "Avg_Speed_kmh" else "{:.0f}"
        _annotate_bars(ax, list(r1) + list(r2), fmt)

    plt.tight_layout(rect=[0, 0, 1, 0.95])
    chart2_path = os.path.join(REPORTS_DIR, f"dn1b_sensors_P1_P2_{group_tag}.png")
    plt.savefig(chart2_path, dpi=300)
    plt.close(fig2)
    print(f"Chart saved to '{chart2_path}'!")

    # --- CHART 3: System-Wide Corridor Resilience (A7 + DN1B Combined) ---
    total_veh = a7_data["Vehicles"] + dn1b_data["Vehicles"]
    total_loss_veh_hrs = ((a7_data["Time_Loss_min"] * a7_data["Vehicles"]) + (dn1b_data["Time_Loss_min"] * dn1b_data["Vehicles"])) / 60.0
    weighted_speed_kmh = ((a7_data["Avg_Speed_kmh"] * a7_data["Vehicles"]) + (dn1b_data["Avg_Speed_kmh"] * dn1b_data["Vehicles"])) / total_veh

    fig3, axes3 = plt.subplots(1, 2, figsize=(13, 5.5))
    fig3.suptitle(f"Network-Wide Corridor Resilience (A7 + DN1B Combined) — {group_title}", fontsize=13, fontweight="bold")

    ax_res1 = axes3[0]
    bars_loss = ax_res1.bar(x, total_loss_veh_hrs, width=0.52, color="#9467bd")
    ax_res1.set_title("Total Corridor Delay / Time Loss (veh·hours)", fontweight="bold")
    ax_res1.set_ylabel("Vehicle-Hours Lost (Lower = Better)")
    ax_res1.set_xticks(x)
    ax_res1.set_xticklabels(scenarios, rotation=22, ha="right")
    ax_res1.grid(axis="y", linestyle="--", alpha=0.5)
    if pd.notna(total_loss_veh_hrs.max()) and total_loss_veh_hrs.max() > 0:
        ax_res1.set_ylim(0, total_loss_veh_hrs.max() * 1.20)
    _annotate_bars(ax_res1, bars_loss, "{:.0f}")

    ax_res2 = axes3[1]
    bars_spd = ax_res2.bar(x, weighted_speed_kmh, width=0.52, color="#17becf")
    ax_res2.set_title("Corridor Weighted Mean Speed (km/h)", fontweight="bold")
    ax_res2.set_ylabel("Speed (km/h) (Higher = Better)")
    ax_res2.set_xticks(x)
    ax_res2.set_xticklabels(scenarios, rotation=22, ha="right")
    ax_res2.grid(axis="y", linestyle="--", alpha=0.5)
    if pd.notna(weighted_speed_kmh.max()) and weighted_speed_kmh.max() > 0:
        ax_res2.set_ylim(0, weighted_speed_kmh.max() * 1.20)
    _annotate_bars(ax_res2, bars_spd, "{:.1f}")

    plt.tight_layout(rect=[0, 0, 1, 0.94])
    chart3_path = os.path.join(REPORTS_DIR, f"corridor_network_resilience_{group_tag}.png")
    plt.savefig(chart3_path, dpi=300)
    plt.close(fig3)
    print(f"Chart saved to '{chart3_path}'!")

    # --- CHART 4: MFD Hysteresis Loop & Area ---
    plot_mfd_hysteresis(group_tag, group_title)


def run_analytics():
    """Aggregates scenario CSVs in reports/ and generates separate tables and charts for J3 and J2."""
    csv_files = [
        f for f in sorted(glob.glob(os.path.join(REPORTS_DIR, "*.csv")))
        if not os.path.basename(f).startswith("master_summary_")
        and not os.path.basename(f).startswith("tabel_centralizator_")
        and not os.path.basename(f).startswith("dn1b_sensors_15s")
        and not os.path.basename(f).startswith("mfd_")
    ]

    if not csv_files:
        print(f"No scenario CSV files found in '{REPORTS_DIR}'. Run simulations first.")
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
    df_j3["Scenario"] = pd.Categorical(df_j3["Scenario"], categories=order_j3, ordered=True)
    df_j3 = df_j3.sort_values("Scenario")
    generate_group_outputs(df_j3, "J3", "Case A: Zero-Flow Accident near J3")

    df_j2 = all_df[all_df["Scenario"].isin(order_j2)].copy()
    df_j2["Scenario"] = pd.Categorical(df_j2["Scenario"], categories=order_j2, ordered=True)
    df_j2 = df_j2.sort_values("Scenario")
    generate_group_outputs(df_j2, "J2", "Case B: Shockwave Accident downstream of J2")


if __name__ == "__main__":
    run_analytics()
