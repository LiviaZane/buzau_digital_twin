import os
import sys
import json
import time

PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if PROJECT_ROOT not in sys.path:
    sys.path.insert(0, PROJECT_ROOT)

from physical_twin.physical_twin import (
    REPORTS_DIR, TOPIC_SENSOR_A7,
    start_sumo, get_corridor_length_km, init_sensors,
    poll_induction_loops, connect_mqtt, publish_and_wait
)
from evaluation.export_reports import sample_mfd, export_reports

USE_GUI = False
OUT_CSV = os.path.join(REPORTS_DIR, "free_traffic.csv")
MFD_CSV = os.path.join(REPORTS_DIR, "mfd_free_traffic.csv")
TRIPINFO_XML = os.path.join(REPORTS_DIR, "temp_tripinfo_free.xml")


def main():
    """
    Runs the free-traffic baseline scenario (no incident) in MQTT monitor mode,
    publishing independent sensor packets every 15s and exporting baseline reports.
    """
    print("\n\033[92m[dt_physical_twin]\033[0m >>> STARTING SCENARIO: FREE TRAFFIC (BASELINE - MQTT MONITOR) <<<")
    mqtt_client, reply_event, latest_cmds = connect_mqtt(loc="FREE", controller="monitor")
    traci = start_sumo(TRIPINFO_XML, use_gui=USE_GUI)

    corridor_km = get_corridor_length_km(traci)
    sensor_groups = init_sensors()
    p1_speeds, p2_speeds, mfd_rows = [], [], []
    last_j3_seen = 0
    j2_latest_speed = None

    step = 0
    while traci.simulation.getMinExpectedNumber() > 0:
        traci.simulationStep()
        step = int(traci.simulation.getTime())

        j3_has_veh, j2_speed_now = poll_induction_loops(traci, sensor_groups, p1_speeds, p2_speeds)
        if j3_has_veh:
            last_j3_seen = step
        if j2_speed_now is not None:
            j2_latest_speed = j2_speed_now

        sample_mfd(traci, step, corridor_km, mfd_rows)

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
                "j2_shockwave_sec": 0,
                "j2_speed_kmh": j2_latest_speed,
                "j3_has_vehicle": j3_has_veh,
                "accident_active": False,
                "accident_cleared": False,
            }
            publish_and_wait(mqtt_client, reply_event, latest_cmds, p1_payload, p2_payload, a7_payload)

    traci.close()
    mqtt_client.publish(TOPIC_SENSOR_A7, json.dumps({"step": step, "status": "FINISHED"}), qos=1)
    time.sleep(0.2)
    mqtt_client.loop_stop()
    mqtt_client.disconnect()

    export_reports(TRIPINFO_XML, OUT_CSV, MFD_CSV, mfd_rows, sensor_groups, set())


if __name__ == "__main__":
    main()
