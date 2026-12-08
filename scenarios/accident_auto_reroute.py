import os
import sys
import json
import time

PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if PROJECT_ROOT not in sys.path:
    sys.path.insert(0, PROJECT_ROOT)

from physical_twin.physical_twin import (
    REPORTS_DIR, ACCIDENT_PRESETS, ACCIDENT_START, ACCIDENT_END, TOPIC_SENSOR_A7,
    start_sumo, get_corridor_length_km, init_sensors,
    spawn_accident, clear_accident, poll_induction_loops,
    connect_mqtt, publish_and_wait
)
from evaluation.export_reports import sample_mfd, export_reports

LOC = os.environ.get("TWIN_LOC", "J2").upper()
USE_GUI = False

LOC_TAG = LOC.lower()
PRESET = ACCIDENT_PRESETS[LOC]
OUT_CSV = os.path.join(REPORTS_DIR, f"accident_{LOC_TAG}_auto_reroute.csv")
MFD_CSV = os.path.join(REPORTS_DIR, f"mfd_{LOC_TAG}_auto_reroute.csv")
TRIPINFO_XML = os.path.join(REPORTS_DIR, f"temp_tripinfo_{LOC_TAG}_auto_reroute.xml")


def evaluate_waze_official_routes(traci, vehicles_rerouted):
    """
    Simulates selfish navigation-app rerouting (e.g., Waze) every 60 seconds during
    the active incident window by comparing real-time travel times along A7 against
    the official diversion corridors via J1 and J2.
    """
    edges_a7 = traci.route.getEdges("route_A7_South_North")
    edges_j1 = traci.route.getEdges("route_diversion_J1_J3")
    edges_j2 = traci.route.getEdges("route_diversion_J2_J3")

    time_a7 = sum(traci.edge.getTraveltime(e) for e in edges_a7)
    time_j1 = sum(traci.edge.getTraveltime(e) for e in edges_j1)
    time_j2 = sum(traci.edge.getTraveltime(e) for e in edges_j2)

    split_j1 = next((e for e in edges_j1 if e not in edges_a7), None)
    before_j1 = set(edges_j1[:edges_j1.index(split_j1)]) if split_j1 else set()

    split_j2 = next((e for e in edges_j2 if e not in edges_a7), None)
    before_j2 = set(edges_j2[:edges_j2.index(split_j2)]) if split_j2 else set()

    for vid in traci.vehicle.getIDList():
        if (
            vid.startswith("A7_South_North")
            and traci.vehicle.getTypeID(vid) == "passenger_car"
            and traci.vehicle.getRouteID(vid) == "route_A7_South_North"
        ):
            curr_edge = traci.vehicle.getRoadID(vid)
            if curr_edge in before_j1 and time_j1 < time_a7:
                traci.vehicle.setRouteID(vid, "route_diversion_J1_J3")
                traci.vehicle.setColor(vid, (180, 0, 255, 255))
                vehicles_rerouted.add(vid)
            elif curr_edge in before_j2 and time_j2 < time_a7:
                traci.vehicle.setRouteID(vid, "route_diversion_J2_J3")
                traci.vehicle.setColor(vid, (180, 0, 255, 255))
                vehicles_rerouted.add(vid)

def main():
    """
    Runs the uncoordinated dynamic auto-rerouting benchmark in MQTT monitor mode,
    publishing independent sensor packets every 15s and exporting final reports.
    """
    print(f"\n\033[92m[dt_physical_twin]\033[0m >>> STARTING SCENARIO: ACCIDENT_{LOC}_AUTO_REROUTE (MQTT MONITOR) <<<")
    mqtt_client, reply_event, latest_cmds = connect_mqtt(loc=LOC, controller="monitor")
    extra_args = [
        "--device.rerouting.probability", "0",
        "--device.rerouting.adaptation-interval", "15",
        "--device.rerouting.adaptation-steps", "18",
    ]
    traci = start_sumo(TRIPINFO_XML, use_gui=USE_GUI, extra_args=extra_args)

    edge_len = traci.lane.getLength(f"{PRESET['edge']}_0")
    stop_pos = max(20.0, edge_len - PRESET["meters_from_end"])
    spawn_pos = max(5.0, stop_pos - PRESET["offset_vms"])

    corridor_km = get_corridor_length_km(traci)
    sensor_groups = init_sensors()
    p1_speeds, p2_speeds, mfd_rows = [], [], []
    vehicles_rerouted = set()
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

        if ACCIDENT_START <= step <= ACCIDENT_END and step % 60 == 0:
            evaluate_waze_official_routes(traci, vehicles_rerouted)

        if step > 0 and step % 15 == 0:
            avg_speed_P1 = round(sum(p1_speeds) / len(p1_speeds), 1) if p1_speeds else None
            avg_speed_P2 = round(sum(p2_speeds) / len(p2_speeds), 1) if p2_speeds else None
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
            publish_and_wait(mqtt_client, reply_event, latest_cmds, p1_payload, p2_payload, a7_payload)
            j3_seen_window = False

    traci.close()
    mqtt_client.publish(TOPIC_SENSOR_A7, json.dumps({"step": step, "status": "FINISHED"}), qos=1)
    time.sleep(0.2)
    mqtt_client.loop_stop()
    mqtt_client.disconnect()

    export_reports(TRIPINFO_XML, OUT_CSV, MFD_CSV, mfd_rows, sensor_groups, vehicles_rerouted)


if __name__ == "__main__":
    main()
