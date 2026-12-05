import os
import sys
import csv
import json
import threading
import xml.etree.ElementTree as ET
import paho.mqtt.client as mqtt

if "SUMO_HOME" in os.environ:
    sys.path.append(os.path.join(os.environ["SUMO_HOME"], "tools"))

# ==============================================================================
# 1. PROJECT DIRECTORIES & MQTT BROKER CONFIGURATION (Mosquitto)
# ==============================================================================
BASE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SUMO_CFG = os.path.join(BASE_DIR, "sumo_network", "simulation.sumocfg")
REPORTS_DIR = os.path.join(BASE_DIR, "reports")
os.makedirs(REPORTS_DIR, exist_ok=True)

BROKER_HOST = os.environ.get("BROKER_HOST", "localhost")
BROKER_PORT = 1883
TOPIC_SENSORS = "traffic/sensors/dn1b"   # Physical Twin -> Digital Twin (15s telemetry)
TOPIC_COMMAND = "traffic/vms/command"     # Digital Twin -> Physical Twin (VMS decisions)

# ==============================================================================
# 2. PHYSICAL FIELD CONSTANTS & INCIDENT LOCATION PRESETS
# ==============================================================================
ACCIDENT_START = 1800
ACCIDENT_END = 5400
DIVERSION_RATE_J1 = 0.30
DIVERSION_RATE_J2 = 0.30
NORMAL_CAR_SPEED = 36.11      # 130 km/h
NORMAL_TRUCK_SPEED = 25.0     # 90 km/h

ACCIDENT_PRESETS = {
    "J3": {
        "edge": "1408795942",             # Motorway A7 segment right before Junction 3 (Buzau S)
        "meters_from_end": 10.0,
        "offset_vms": 60.0,
        "offset_no_vms": 15.0,
        "route": [
            "1408795942", "951189990", "1444120526", "1453091299",
            "1453091308", "1453091302", "1453091310", "1453091291",
            "1453091289", "256086668"
        ],
    },
    "J2": {
        "edge": "950225632#1",            # Motorway A7 segment 112.9m downstream of Junction 2
        "meters_from_end": 1250.0,
        "offset_vms": 60.0,
        "offset_no_vms": 60.0,
        "route": [
            "950225632#1", "950225632#2", "950225631", "923801596",
            "1408795942", "951189990", "1444120526", "1453091299",
            "1453091308", "1453091302", "1453091310", "1453091291",
            "1453091289", "256086668"
        ],
    },
}


# ==============================================================================
# 3. SUMO ENGINE STARTUP & FIELD SENSOR INITIALIZATION
# ==============================================================================
def start_sumo(tripinfo_xml, use_gui=False, extra_args=None):
    """
    Launches the SUMO simulation engine (selecting high-speed C++ libsumo when headless,
    or sumo-gui when visual inspection is enabled) and logs the active engine mode.
    """
    if use_gui:
        import traci
        print("[SUMO Engine] Using TRACI (GUI Mode)")
        cmd = ["sumo-gui", "--start"]
    else:
        try:
            import libsumo as traci
            print("[SUMO Engine] Using LIBSUMO (High-Speed C++ Mode)")
        except ImportError:
            import traci
            print("[SUMO Engine] WARNING: libsumo not found, falling back to slow TRACI!")
        cmd = ["sumo"]

    cmd += [
        "-c", SUMO_CFG,
        "--no-step-log", "true",
        "--no-warnings", "true",
        "--tripinfo-output", tripinfo_xml
    ]
    if extra_args:
        cmd += extra_args
    traci.start(cmd)
    return traci


def get_corridor_length_km(traci):
    """Computes total physical road length (in km) across all non-internal network edges."""
    total_m = 0.0
    for e in traci.edge.getIDList():
        if not e.startswith(":"):
            try:
                total_m += traci.lane.getLength(f"{e}_0")
            except Exception:
                pass
    return total_m / 1000.0


def init_sensors():
    """Returns a fresh dictionary structure for the 5 induction-loop stations (A7 & DN1B)."""
    return {
        "A7_J1":   {"name": "A7 - Before Junction 1 (South - Mizil)",   "lanes": ["A7_J1_L0", "A7_J1_L1"], "veh_ids": set(), "speeds": []},
        "A7_J2":   {"name": "A7 - Before Junction 2 (Middle)",          "lanes": ["A7_J2_L0", "A7_J2_L1"], "veh_ids": set(), "speeds": []},
        "A7_J3":   {"name": "A7 - Before Junction 3 (North - Buzau S)", "lanes": ["A7_J3_L0", "A7_J3_L1"], "veh_ids": set(), "speeds": []},
        "DN1B_P1": {"name": "DN1B - Midpoint 1 (Between J1 and J2)",    "lanes": ["DN1B_P1_L0"],           "veh_ids": set(), "speeds": []},
        "DN1B_P2": {"name": "DN1B - Midpoint 2 (Between J2 and J3)",    "lanes": ["DN1B_P2_L0"],           "veh_ids": set(), "speeds": []},
    }
# ==============================================================================
# 4. PHYSICAL ACCIDENT & VMS FIELD ACTUATION HELPERS
# ==============================================================================
def get_normal_max_speed(traci, vid):
    """Returns statutory free-flow max speed (130 km/h cars, 90 km/h heavy trucks)."""
    return NORMAL_TRUCK_SPEED if traci.vehicle.getTypeID(vid) == "heavy_truck" else NORMAL_CAR_SPEED


def spawn_accident(traci, preset, stop_pos, spawn_pos):
    """Spawns two stationary passenger cars blocking both A7 lanes at stop_pos."""
    traci.route.add("accident_dummy_route", preset["route"])
    for lane_idx in (0, 1):
        vid = f"accident_veh_L{lane_idx}"
        traci.vehicle.add(
            vid, "accident_dummy_route", typeID="passenger_car",
            depart="now", departLane=str(lane_idx), departPos=str(spawn_pos), departSpeed="0"
        )
        traci.vehicle.setColor(vid, (255, 0, 0, 255))
        traci.vehicle.setStop(
            vid, preset["edge"], pos=stop_pos, laneIndex=lane_idx,
            duration=ACCIDENT_END - ACCIDENT_START
        )
    print(f"[Sec {ACCIDENT_START}] PHYSICAL ACCIDENT SPAWNED on {preset['edge']} at {stop_pos:.1f}m.")


def clear_accident(traci):
    """Removes the two stationary accident vehicles once the incident ends."""
    active_ids = set(traci.vehicle.getIDList())
    for lane_idx in (0, 1):
        vid = f"accident_veh_L{lane_idx}"
        if vid in active_ids:
            traci.vehicle.remove(vid)
    print(f"[Sec {ACCIDENT_END}] PHYSICAL ACCIDENT CLEARED.")


def poll_induction_loops(traci, sensor_groups, p1_speeds=None, p2_speeds=None):
    """
    Reads all induction loops at 1-second resolution (ignoring accident vehicles)
    and optionally accumulates DN1B P1/P2 passage speeds for 15s MQTT telemetry.
    """
    for s_key, s_data in sensor_groups.items():
        for lid in s_data["lanes"]:
            v_ids = traci.inductionloop.getLastStepVehicleIDs(lid)
            if v_ids:
                vc = traci.inductionloop.getLastStepMeanSpeed(lid) * 3.6
                for vid in v_ids:
                    if not vid.startswith("accident_veh_"):
                        if vid not in s_data["veh_ids"]:
                            s_data["veh_ids"].add(vid)
                            if vc >= 0:
                                s_data["speeds"].append(vc)
                        if p1_speeds is not None and s_key == "DN1B_P1" and vc >= 0:
                            p1_speeds.append(vc)
                        elif p2_speeds is not None and s_key == "DN1B_P2" and vc >= 0:
                            p2_speeds.append(vc)


def execute_vms_portals(traci, vms_state, vehicles_rerouted, vehicles_speed_limited, random_mod):
    """
    Applies 1-second VMS diversion and stepped speed-limit commands to vehicles entering
    the VMS_J1 and VMS_J2 detector zones according to the active Digital Twin command.
    """
    if vms_state["j1_active"]:
        for det in ("VMS_J1_L0", "VMS_J1_L1"):
            for vid in traci.lanearea.getLastStepVehicleIDs(det):
                if not vid.startswith("accident_veh_") and vid not in vms_state["eval_j1"]:
                    vms_state["eval_j1"].add(vid)
                    if (
                        traci.vehicle.getTypeID(vid) == "passenger_car"
                        and vms_state["j1_div_en"] == 1
                        and traci.vehicle.getRouteID(vid) == "route_A7_South_North"
                        and random_mod.random() < DIVERSION_RATE_J1
                    ):
                        traci.vehicle.setRouteID(vid, "route_diversion_J1_J3")
                        traci.vehicle.setColor(vid, (0, 255, 0, 255))
                        vehicles_rerouted.add(vid)
                        vms_state["div_j1"] += 1
                    else:
                        traci.vehicle.setMaxSpeed(vid, min(get_normal_max_speed(traci, vid), NORMAL_CAR_SPEED))
                        vehicles_speed_limited.add(vid)

    if vms_state["j2_active"]:
        eff_j2_div = vms_state["j2_div_en"] if vms_state["j1_active"] else 0
        for det in ("VMS_J2_L0", "VMS_J2_L1"):
            for vid in traci.lanearea.getLastStepVehicleIDs(det):
                if not vid.startswith("accident_veh_") and vid not in vehicles_rerouted and vid not in vms_state["eval_j2"]:
                    vms_state["eval_j2"].add(vid)
                    if (
                        traci.vehicle.getTypeID(vid) == "passenger_car"
                        and eff_j2_div == 1
                        and traci.vehicle.getRouteID(vid) == "route_A7_South_North"
                        and random_mod.random() < DIVERSION_RATE_J2
                    ):
                        traci.vehicle.setRouteID(vid, "route_diversion_J2_J3")
                        traci.vehicle.setColor(vid, (0, 255, 180, 255))
                        if vid in vehicles_speed_limited:
                            traci.vehicle.setMaxSpeed(vid, get_normal_max_speed(traci, vid))
                            vehicles_speed_limited.remove(vid)
                        vehicles_rerouted.add(vid)
                        vms_state["div_j2"] += 1
                    else:
                        traci.vehicle.setMaxSpeed(vid, min(get_normal_max_speed(traci, vid), vms_state["j2_speed_ms"]))
                        vehicles_speed_limited.add(vid)
# ==============================================================================
# 5. MQTT CLIENT HELPERS (Synchronous 15s Request/Reply with Digital Twin)
# ==============================================================================
def connect_mqtt():
    """Connects Physical Twin to local Mosquitto broker on port 1883 (QoS 1)."""
    reply_event = threading.Event()
    latest_cmd = {"data": None}

    def on_connect(client, userdata, flags, rc, props=None):
        if rc == 0:
            client.subscribe(TOPIC_COMMAND, qos=1)
            print("[Physical Twin] Connected to Mosquitto broker.")

    def on_message(client, userdata, msg):
        latest_cmd["data"] = json.loads(msg.payload.decode("utf-8"))
        reply_event.set()

    client = mqtt.Client(callback_api_version=mqtt.CallbackAPIVersion.VERSION2, client_id="sumo_physical_twin")
    client.on_connect = on_connect
    client.on_message = on_message
    client.connect(BROKER_HOST, BROKER_PORT, 60)
    client.loop_start()
    return client, reply_event, latest_cmd


def publish_and_wait(client, reply_event, latest_cmd, payload):
    """Publishes a 15-second telemetry packet (QoS 1) and waits for the Digital Twin reply."""
    reply_event.clear()
    latest_cmd["data"] = None
    client.publish(TOPIC_SENSORS, json.dumps(payload), qos=1)
    reply_event.wait(timeout=5.0)
    return latest_cmd["data"]


# ==============================================================================
# 6. MACROSCOPIC FUNDAMENTAL DIAGRAM (MFD) & CSV REPORT EXPORT
# ==============================================================================
def sample_mfd(traci, step, corridor_km, mfd_rows):
    """Samples macroscopic density k (veh/km) & flow q (veh/h) directly every 60s."""
    if step > 0 and step % 60 == 0 and corridor_km > 0:
        sn_vehs = [
            v for v in traci.vehicle.getIDList()
            if not v.startswith("accident_veh_") and (v.startswith("A7_South_North") or v.startswith("DN1B_South_North"))
        ]
        n = len(sn_vehs)
        k_now = n / corridor_km
        v_mean = (sum(traci.vehicle.getSpeed(v) * 3.6 for v in sn_vehs) / n) if n > 0 else 0.0
        mfd_rows.append([step, round(k_now, 3), round(k_now * v_mean, 2)])


def export_reports(tripinfo_xml, out_csv, mfd_csv, mfd_rows, sensor_groups, vehicles_rerouted):
    """
    Parses tripinfo XML, prints console diagnostics (including last-vehicle exit timestamps),
    converts fuel mass (mg) to Liters (/ 740,000), and exports both scenario and MFD CSVs.
    """
    if mfd_rows:
        with open(mfd_csv, "w", newline="", encoding="utf-8") as f:
            csv.writer(f).writerows([["Time_s", "Density_k_veh_km", "Flow_q_veh_h"]] + mfd_rows)

    buckets = {
        k: {"name": n, "dir": d, "cnt": 0, "spd": [], "dur": [], "loss": [], "nox": 0.0, "co2": 0.0, "fuel": 0.0}
        for k, n, d in [
            ("A7_SN", "A7", "South -> North"),
            ("A7_ONLY", "A7_Only", "South -> North"),
            ("A7_RER", "A7_Rerouted", "South -> North"),
            ("A7_NS", "A7", "North -> South"),
            ("DN1B_SN", "DN1B", "South -> North"),
            ("DN1B_NS", "DN1B", "North -> South"),
        ]
    }

    last_a7_only_exit = None
    last_rerouted_exit = None
    last_dn1b_sn_exit = None
    last_dn1b_ns_exit = None

    for _, elem in ET.iterparse(tripinfo_xml, events=("end",)):
        if elem.tag == "tripinfo":
            vid = elem.get("id", "")
            if vid and not vid.startswith("accident_veh_"):
                dur = float(elem.get("duration"))
                dist = float(elem.get("routeLength"))
                loss = float(elem.get("timeLoss"))
                arrival = float(elem.get("arrival"))
                spd = (dist / dur) * 3.6 if dur > 0 else 0.0

                em = elem.find("emissions")
                nox = sum(float(em.get(x, 0.0)) for x in ("CO_abs", "NOx_abs", "HC_abs", "PMx_abs")) if em is not None else 0.0
                co2 = float(em.get("CO2_abs", 0.0)) if em is not None else 0.0
                fuel = float(em.get("fuel_abs", 0.0)) if em is not None else 0.0

                if vid.startswith("A7_South_North"):
                    if vid in vehicles_rerouted:
                        keys = ["A7_SN", "A7_RER"]
                        if last_rerouted_exit is None or arrival > last_rerouted_exit[0]:
                            last_rerouted_exit = (arrival, vid)
                    else:
                        keys = ["A7_SN", "A7_ONLY"]
                        if last_a7_only_exit is None or arrival > last_a7_only_exit[0]:
                            last_a7_only_exit = (arrival, vid)
                elif vid.startswith("A7_North_South"):
                    keys = ["A7_NS"]
                elif vid.startswith("DN1B_South_North"):
                    keys = ["DN1B_SN"]
                    if last_dn1b_sn_exit is None or arrival > last_dn1b_sn_exit[0]:
                        last_dn1b_sn_exit = (arrival, vid)
                elif vid.startswith("DN1B_North_South"):
                    keys = ["DN1B_NS"]
                    if last_dn1b_ns_exit is None or arrival > last_dn1b_ns_exit[0]:
                        last_dn1b_ns_exit = (arrival, vid)
                else:
                    keys = []

                for k in keys:
                    b = buckets[k]
                    b["cnt"] += 1
                    b["spd"].append(spd)
                    b["dur"].append(dur)
                    b["loss"].append(loss)
                    b["nox"] += nox
                    b["co2"] += co2
                    b["fuel"] += fuel
            elem.clear()

    if os.path.exists(tripinfo_xml):
        os.remove(tripinfo_xml)

    print("\n" + "=" * 120)
    print(f"{'Group':<12} | {'Direction':<15} | {'Veh.':<6} | {'Avg.V':<8} | {'Time':<9} | {'Loss':<9} | {'Cong.':<7} | {'CO2(kg)':<9} | {'Fuel(L)'}")
    print("-" * 120)

    csv_rows = []
    for k in ("A7_SN", "A7_ONLY", "A7_RER", "A7_NS", "DN1B_SN", "DN1B_NS"):
        b = buckets[k]
        if b["cnt"] > 0:
            av, mv = sum(b["spd"]) / b["cnt"], min(b["spd"])
            at, al = (sum(b["dur"]) / b["cnt"]) / 60.0, (sum(b["loss"]) / b["cnt"]) / 60.0
            cg = (al / at) * 100.0 if at > 0 else 0.0
            nox_kg, co2_kg, fuel_l = b["nox"] / 1e6, b["co2"] / 1e6, b["fuel"] / 740000.0
            print(f"{b['name']:<12} | {b['dir']:<15} | {b['cnt']:<6} | {av:5.1f}km/h | {at:5.1f}min | {al:5.1f}min | {cg:5.1f}% | {co2_kg:8.1f} | {fuel_l:7.1f}")
            csv_rows.append([
                "General", b["name"], b["dir"], b["cnt"], round(av, 1), round(mv, 1), round(at, 1), round(al, 1), round(cg, 1),
                round(nox_kg, 2), round(co2_kg, 1), round(fuel_l, 1)
            ])

    for s_data in sensor_groups.values():
        cnt = len(s_data["veh_ids"])
        av = sum(s_data["speeds"]) / len(s_data["speeds"]) if s_data["speeds"] else 0.0
        csv_rows.append(["Sensor", s_data["name"], "South -> North", cnt, round(av, 1), "", "", "", "", "", "", ""])

    print("-" * 120)
    print("LAST VEHICLE EXIT TIMESTAMPS:")
    if last_a7_only_exit is not None:
        sec_val = int(last_a7_only_exit[0])
        print(f"  Last vehicle ONLY on A7 (S->N)   : Sec {sec_val} (ID: {last_a7_only_exit[1]})")
        csv_rows.append(["Exit_Timestamp", "Last Vehicle - A7 Only", "South -> North", sec_val, "", "", round(sec_val / 60.0, 1), "", "", "", "", ""])
    if last_rerouted_exit is not None:
        sec_val = int(last_rerouted_exit[0])
        print(f"  Last REROUTED vehicle (S->N)     : Sec {sec_val} (ID: {last_rerouted_exit[1]})")
        csv_rows.append(["Exit_Timestamp", "Last Vehicle - A7 Rerouted", "South -> North", sec_val, "", "", round(sec_val / 60.0, 1), "", "", "", "", ""])
    if last_dn1b_sn_exit is not None:
        sec_val = int(last_dn1b_sn_exit[0])
        print(f"  Last local DN1B vehicle (S->N)   : Sec {sec_val} (ID: {last_dn1b_sn_exit[1]})")
        csv_rows.append(["Exit_Timestamp", "Last Vehicle - DN1B Local", "South -> North", sec_val, "", "", round(sec_val / 60.0, 1), "", "", "", "", ""])
    if last_dn1b_ns_exit is not None:
        sec_val = int(last_dn1b_ns_exit[0])
        print(f"  Last local DN1B vehicle (N->S)   : Sec {sec_val} (ID: {last_dn1b_ns_exit[1]})")
        csv_rows.append(["Exit_Timestamp", "Last Vehicle - DN1B Local", "North -> South", sec_val, "", "", round(sec_val / 60.0, 1), "", "", "", "", ""])
    print("=" * 120)

    with open(out_csv, "w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow([
            "Category", "Road_or_Sensor", "Direction", "Vehicles", "Avg_Speed_kmh", "Min_Speed_kmh",
            "Avg_Time_min", "Time_Loss_min", "Congestion_pct", "Pollutants_kg", "CO2_kg", "Fuel_L"
        ])
        writer.writerows(csv_rows)
    print(f"Report saved to '{out_csv}' (Rerouted: {len(vehicles_rerouted)} cars).\n")
