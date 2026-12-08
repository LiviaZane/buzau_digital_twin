import os
import sys
import json
import time
import random

PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if PROJECT_ROOT not in sys.path:
    sys.path.insert(0, PROJECT_ROOT)

from physical_twin.physical_twin import (
    REPORTS_DIR, ACCIDENT_PRESETS, ACCIDENT_START, ACCIDENT_END,
    NORMAL_CAR_SPEED, TOPIC_SENSOR_A7,
    start_sumo, get_corridor_length_km, init_sensors,
    get_normal_max_speed, spawn_accident, clear_accident,
    poll_induction_loops, execute_vms_portals,
    connect_mqtt, publish_and_wait
)
from evaluation.export_reports import sample_mfd, export_reports

LOC = os.environ.get("TWIN_LOC", "J2").upper()
USE_GUI = False

LOC_TAG = LOC.lower()
PRESET = ACCIDENT_PRESETS[LOC]
OUT_CSV = os.path.join(REPORTS_DIR, f"accident_{LOC_TAG}_vms_threshold.csv")
MFD_CSV = os.path.join(REPORTS_DIR, f"mfd_{LOC_TAG}_vms_threshold.csv")
SENSORS_15S_CSV = os.path.join(REPORTS_DIR, f"dn1b_sensors_15s_{LOC_TAG}_threshold.csv")
TRIPINFO_XML = os.path.join(REPORTS_DIR, f"temp_tripinfo_{LOC_TAG}_vms_threshold.xml")


def main():
    """
    Runs the adaptive hysteresis-threshold VMS benchmark over MQTT, publishing
    independent sensor packets (P1, P2, A7), applying separate VMS1/VMS2 commands,
    and exporting all CSV reports via evaluation.export_reports.
    """
    print(f"\n\033[92m[dt_physical_twin]\033[0m >>> STARTING SCENARIO: ACCIDENT_{LOC}_VMS_THRESHOLD <<<")
    random.seed(1)

    mqtt_client, reply_event, latest_cmds = connect_mqtt(loc=LOC, controller="threshold")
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
        "vms1_active": False,
        "vms2_active": False,
        "activation_threshold_p1": 1,
        "activation_threshold_p2": 1,
        "vms2_speed_kmh": 130.0,
        "vms2_speed_ms": NORMAL_CAR_SPEED,
        "eval_j1": set(),
        "eval_j2": set(),
        "div_j1": 0,
        "div_j2": 0,
        "p1_pauses": 0,
        "p2_pauses": 0,
        "p1_paused_s": 0,
        "p2_paused_s": 0,
    }

    last_j3_seen = j2_shock_streak = 0
    j3_seen_window = False
    j2_latest_speed = None
    step = 0
    while traci.simulation.getMinExpectedNumber() > 0:
        traci.simulationStep()
        step = int(traci.simulation.getTime())
        accident_active = (ACCIDENT_START <= step < ACCIDENT_END)
        accident_cleared = (step > ACCIDENT_END)

        if step == ACCIDENT_START:
            spawn_accident(traci, PRESET, stop_pos, spawn_pos)
        elif step == ACCIDENT_END:
            clear_accident(traci)

        j3_has_veh, j2_speed_now = poll_induction_loops(traci, sensor_groups, p1_speeds, p2_speeds)

        if not accident_cleared:
            j3_seen_window = False
        if j3_has_veh:
            last_j3_seen = step
            if accident_cleared:
                j3_seen_window = True

        if j2_speed_now is not None:
            j2_latest_speed = j2_speed_now
            j2_shock_streak = (j2_shock_streak + 1) if (accident_active and j2_latest_speed < 75.0) else 0
            if accident_cleared and LOC == "J2" and j2_latest_speed > 75.0:
                j3_seen_window = True
        elif not accident_active:
            j2_shock_streak = 0

        sample_mfd(traci, step, corridor_km, mfd_rows)

        if vms_state["vms1_active"] and vms_state["activation_threshold_p1"] == 0:
            vms_state["p1_paused_s"] += 1
        if vms_state["vms1_active"] and vms_state["vms2_active"] and vms_state["activation_threshold_p2"] == 0:
            vms_state["p2_paused_s"] += 1
        execute_vms_portals(traci, vms_state, vehicles_rerouted, vehicles_speed_limited, random)

        # Every 15s: publish independent sensor packets & apply VMS1 / VMS2 replies
        if step > 0 and step % 15 == 0:
            avg_speed_P1 = round(sum(p1_speeds) / len(p1_speeds), 1) if p1_speeds else None
            avg_speed_P2 = round(sum(p2_speeds) / len(p2_speeds), 1) if p2_speeds else None
            dn1b_15s_rows.append([f"{step - 15}-{step}", avg_speed_P1 or "", avg_speed_P2 or ""])
            p1_speeds.clear()
            p2_speeds.clear()

            p1_payload = {"step": step, "sensor_id": "DN1B_P1", "speed_P1": avg_speed_P1}
            p2_payload = {"step": step, "sensor_id": "DN1B_P2", "speed_P2": avg_speed_P2}
            a7_payload = {
                "step": step,
                "j3_zero_flow_sec": step - last_j3_seen,
                "j2_shockwave_sec": j2_shock_streak,
                "j2_speed_kmh": j2_latest_speed,
                "j3_has_vehicle": j3_seen_window,
                "accident_active": accident_active,
                "accident_cleared": accident_cleared,
            }
            vms1_cmd, vms2_cmd = publish_and_wait(
                mqtt_client, reply_event, latest_cmds, p1_payload, p2_payload, a7_payload
            )
            j3_seen_window = False

            if vms1_cmd and vms2_cmd:
                vms1_active = bool(vms1_cmd["vms1_active"])
                vms2_active = bool(vms2_cmd["vms2_active"])
                activation_threshold_p1 = int(vms1_cmd["activation_threshold_p1"])
                activation_threshold_p2 = int(vms2_cmd["activation_threshold_p2"])
                vms2_speed_kmh = float(vms2_cmd.get("vms2_speed_kmh", 130.0))

                if vms2_speed_kmh != vms_state["vms2_speed_kmh"]:
                    vms_state["vms2_speed_kmh"] = vms2_speed_kmh
                    vms_state["vms2_speed_ms"] = round(vms2_speed_kmh / 3.6, 2)
                    active_ids = set(traci.vehicle.getIDList())
                    for vid in list(vehicles_speed_limited):
                        if vid in active_ids:
                            traci.vehicle.setMaxSpeed(
                                vid, min(get_normal_max_speed(traci, vid), vms_state["vms2_speed_ms"])
                            )
                        else:
                            vehicles_speed_limited.remove(vid)

                if not vms2_active and vms_state["vms2_active"]:
                    for vid in traci.vehicle.getIDList():
                        if not vid.startswith("accident_veh_"):
                            traci.vehicle.setMaxSpeed(vid, get_normal_max_speed(traci, vid))
                    vehicles_speed_limited.clear()

                vms_state["vms1_active"] = vms1_active
                vms_state["vms2_active"] = vms2_active

                if activation_threshold_p1 != vms_state["activation_threshold_p1"]:
                    vms_state["activation_threshold_p1"] = activation_threshold_p1
                    if vms1_active and activation_threshold_p1 == 0:
                        vms_state["p1_pauses"] += 1

                if activation_threshold_p2 != vms_state["activation_threshold_p2"]:
                    vms_state["activation_threshold_p2"] = activation_threshold_p2
                    if vms1_active and vms2_active and activation_threshold_p2 == 0:
                        vms_state["p2_pauses"] += 1

    traci.close()
    mqtt_client.publish(TOPIC_SENSOR_A7, json.dumps({"step": step, "status": "FINISHED"}), qos=1)
    time.sleep(0.2)
    mqtt_client.loop_stop()
    mqtt_client.disconnect()

    export_reports(
        TRIPINFO_XML,
        OUT_CSV,
        MFD_CSV,
        mfd_rows,
        sensor_groups,
        vehicles_rerouted,
        sensors_15s_csv=SENSORS_15S_CSV,
        dn1b_15s_rows=dn1b_15s_rows,
    )


if __name__ == "__main__":
    main()
