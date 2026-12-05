import os
import sys
import csv
import json
import time
import random

# Ensure project root is in sys.path so 'physical_twin' can be imported cleanly
PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if PROJECT_ROOT not in sys.path:
    sys.path.insert(0, PROJECT_ROOT)

from physical_twin.physical_twin import (
    REPORTS_DIR, ACCIDENT_PRESETS, ACCIDENT_START, ACCIDENT_END,
    NORMAL_CAR_SPEED, TOPIC_SENSORS,
    start_sumo, get_corridor_length_km, init_sensors,
    get_normal_max_speed, spawn_accident, clear_accident,
    poll_induction_loops, execute_vms_portals,
    connect_mqtt, publish_and_wait, sample_mfd, export_reports
)

# ==============================================================================
# 1. SCENARIO CONFIGURATION (Select LOC = "J2" or "J3" | Closed-Loop VMS Fuzzy)
# ==============================================================================
LOC = os.environ.get("TWIN_LOC", "J2").upper()
USE_GUI = False

LOC_TAG = LOC.lower()
PRESET = ACCIDENT_PRESETS[LOC]
OUT_CSV = os.path.join(REPORTS_DIR, f"accident_{LOC_TAG}_vms_fuzzy.csv")
MFD_CSV = os.path.join(REPORTS_DIR, f"mfd_{LOC_TAG}_vms_fuzzy.csv")
SENSORS_15S_CSV = os.path.join(REPORTS_DIR, f"dn1b_sensors_15s_{LOC_TAG}_fuzzy.csv")
TRIPINFO_XML = os.path.join(REPORTS_DIR, f"temp_tripinfo_{LOC_TAG}_vms_fuzzy.xml")


# ==============================================================================
# 2. MAIN SIMULATION LOOP (Synchronized with Digital Twin via Mosquitto)
# ==============================================================================
def main():
    """Runs the closed-loop Mamdani Fuzzy VMS scenario over MQTT and exports all reports."""
    print(f"\n>>> STARTING SCENARIO: ACCIDENT_{LOC}_VMS_FUZZY <<<")
    random.seed(1)

    mqtt_client, reply_event, latest_cmd = connect_mqtt()
    traci = start_sumo(TRIPINFO_XML, use_gui=USE_GUI)

    edge_len = traci.lane.getLength(f"{PRESET['edge']}_0")
    stop_pos = max(20.0, edge_len - PRESET["meters_from_end"])
    spawn_pos = max(5.0, stop_pos - PRESET["offset_vms"])

    corridor_km = get_corridor_length_km(traci)
    sensor_groups = init_sensors()

    p1_speeds, p2_speeds, dn1b_15s_rows = [], [], []
    mfd_rows = []
    vehicles_rerouted, vehicles_speed_limited = set(), set()

    vms_state = {
        "j1_active": False, "j2_active": False,
        "j1_div_en": 1, "j2_div_en": 1,
        "j2_speed_kmh": 130.0, "j2_speed_ms": NORMAL_CAR_SPEED,
        "eval_j1": set(), "eval_j2": set(),
        "div_j1": 0, "div_j2": 0,
        "p1_pauses": 0, "p2_pauses": 0,
        "p1_paused_s": 0, "p2_paused_s": 0,
    }

    last_j3_seen = j2_shock_streak = 0
    j3_seen_win = False
    j2_latest_spd = None

    step = 0
    while traci.simulation.getMinExpectedNumber() > 0:
        traci.simulationStep()
        step = int(traci.simulation.getTime())
        acc_active = (ACCIDENT_START <= step < ACCIDENT_END)
        acc_cleared = (step > ACCIDENT_END)

        if step == ACCIDENT_START:
            spawn_accident(traci, PRESET, stop_pos, spawn_pos)
        elif step == ACCIDENT_END:
            clear_accident(traci)

        # Monitor J3 (Zero-Flow / Post-incident recovery) & J2 (Shockwave < 65 km/h)
        for lid in ("A7_J3_L0", "A7_J3_L1"):
            v_ids = [v for v in traci.inductionloop.getLastStepVehicleIDs(lid) if not v.startswith("accident_veh_")]
            if v_ids:
                last_j3_seen = step
                if acc_cleared:
                    j3_seen_win = True
        if not acc_cleared:
            j3_seen_win = False

        j2_spds = [
            traci.inductionloop.getLastStepMeanSpeed(lid) * 3.6
            for lid in ("A7_J2_L0", "A7_J2_L1")
            if [v for v in traci.inductionloop.getLastStepVehicleIDs(lid) if not v.startswith("accident_veh_")]
            and traci.inductionloop.getLastStepMeanSpeed(lid) >= 0
        ]
        if j2_spds:
            j2_latest_spd = round(sum(j2_spds) / len(j2_spds), 1)
            j2_shock_streak = (j2_shock_streak + 1) if (acc_active and j2_latest_spd < 75.0) else 0
            if acc_cleared and LOC == "J2" and j2_latest_spd > 75.0:
                j3_seen_win = True
        elif not acc_active:
            j2_shock_streak = 0

        poll_induction_loops(traci, sensor_groups, p1_speeds, p2_speeds)
        sample_mfd(traci, step, corridor_km, mfd_rows)

        if vms_state["j1_active"] and vms_state["j1_div_en"] == 0:
            vms_state["p1_paused_s"] += 1
        if vms_state["j1_active"] and vms_state["j2_active"] and vms_state["j2_div_en"] == 0:
            vms_state["p2_paused_s"] += 1
        execute_vms_portals(traci, vms_state, vehicles_rerouted, vehicles_speed_limited, random)

        # Every 15s: Publish telemetry to Digital Twin via Mosquitto & apply reply
        if step > 0 and step % 15 == 0:
            vp1_avg = round(sum(p1_speeds) / len(p1_speeds), 1) if p1_speeds else None
            vp2_avg = round(sum(p2_speeds) / len(p2_speeds), 1) if p2_speeds else None
            dn1b_15s_rows.append([f"{step - 15}-{step}", vp1_avg or "", vp2_avg or ""])
            p1_speeds.clear()
            p2_speeds.clear()

            cmd = publish_and_wait(mqtt_client, reply_event, latest_cmd, {
                "step": step, "vP1": vp1_avg, "vP2": vp2_avg,
                "j3_zero_flow_sec": step - last_j3_seen, "j2_shockwave_sec": j2_shock_streak,
                "j2_speed_kmh": j2_latest_spd, "j3_has_vehicle": j3_seen_win,
                "accident_active": acc_active, "accident_cleared": acc_cleared,
            })
            j3_seen_win = False

            if cmd:
                n1, n2 = bool(cmd["vms1_active"]), bool(cmd["vms2_active"])
                d1, d2 = int(cmd["vms1_enable"]), int(cmd["vms2_enable"])
                n_spd = float(cmd.get("vms2_speed_kmh", 130.0))

                if n_spd != vms_state["j2_speed_kmh"]:
                    vms_state["j2_speed_kmh"] = n_spd
                    vms_state["j2_speed_ms"] = round(n_spd / 3.6, 2)
                    active_ids = set(traci.vehicle.getIDList())
                    for vid in list(vehicles_speed_limited):
                        if vid in active_ids:
                            traci.vehicle.setMaxSpeed(vid, min(get_normal_max_speed(traci, vid), vms_state["j2_speed_ms"]))
                        else:
                            vehicles_speed_limited.remove(vid)

                if not n2 and vms_state["j2_active"]:
                    for vid in traci.vehicle.getIDList():
                        if not vid.startswith("accident_veh_"):
                            traci.vehicle.setMaxSpeed(vid, get_normal_max_speed(traci, vid))
                    vehicles_speed_limited.clear()

                vms_state["j1_active"], vms_state["j2_active"] = n1, n2
                if d1 != vms_state["j1_div_en"]:
                    vms_state["j1_div_en"] = d1
                    if n1 and d1 == 0:
                        vms_state["p1_pauses"] += 1
                if d2 != vms_state["j2_div_en"]:
                    vms_state["j2_div_en"] = d2
                    if n1 and n2 and d2 == 0:
                        vms_state["p2_pauses"] += 1

    traci.close()
    mqtt_client.publish(TOPIC_SENSORS, json.dumps({"step": step, "status": "FINISHED"}), qos=1)
    time.sleep(0.2)
    mqtt_client.loop_stop()
    mqtt_client.disconnect()

    with open(SENSORS_15S_CSV, "w", newline="", encoding="utf-8") as f:
        csv.writer(f).writerows([["Time_Interval_s", "DN1B_P1_Speed_kmh", "DN1B_P2_Speed_kmh"]] + dn1b_15s_rows)

    export_reports(TRIPINFO_XML, OUT_CSV, MFD_CSV, mfd_rows, sensor_groups, vehicles_rerouted)


if __name__ == "__main__":
    main()
