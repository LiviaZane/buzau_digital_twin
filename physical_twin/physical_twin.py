import os
import sys
import json
import time
import threading
import paho.mqtt.client as mqtt

if "SUMO_HOME" in os.environ:
    sys.path.append(os.path.join(os.environ["SUMO_HOME"], "tools"))

BASE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SUMO_CFG = os.path.join(BASE_DIR, "sumo_network", "simulation.sumocfg")
REPORTS_DIR = os.path.join(BASE_DIR, "reports")
os.makedirs(REPORTS_DIR, exist_ok=True)

BROKER_HOST = os.environ.get("BROKER_HOST", "localhost")
BROKER_PORT = 1883

# Separate MQTT topics for field sensors and VMS gantries
TOPIC_SENSOR_P1 = "traffic/sensors/dn1b/p1"
TOPIC_SENSOR_P2 = "traffic/sensors/dn1b/p2"
TOPIC_SENSOR_A7 = "traffic/sensors/a7/status"

TOPIC_COMMAND_VMS1 = "traffic/vms/vms1/command"
TOPIC_COMMAND_VMS2 = "traffic/vms/vms2/command"

TOPIC_SESSION = "traffic/control/session"
TOPIC_SESSION_ACK = "traffic/control/session_ack"

ACCIDENT_START = 1800
ACCIDENT_END = 5400
DIVERSION_RATE_J1 = 0.30
DIVERSION_RATE_J2 = 0.30
NORMAL_CAR_SPEED = 36.11      # 130 km/h
NORMAL_TRUCK_SPEED = 25.0     # 90 km/h

ACCIDENT_PRESETS = {
    "J3": {
        "edge": "1408795942",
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
        "edge": "950225632#1",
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


def start_sumo(tripinfo_xml, use_gui=False, extra_args=None):
    """
    Launches the SUMO microscopic simulator using C++ libsumo in headless mode
    (or sumo-gui when visual inspection is enabled) and configures tripinfo output.
    """
    if use_gui:
        import traci
        print("\033[92m[dt_physical_twin]\033[0m [SUMO Engine] Using TRACI (GUI Mode)")
        cmd = ["sumo-gui", "--start"]
    else:
        try:
            import libsumo as traci
            print("\033[92m[dt_physical_twin]\033[0m [SUMO Engine] Using LIBSUMO (High-Speed C++ Mode)")
        except ImportError:
            import traci
            print("\033[92m[dt_physical_twin]\033[0m [SUMO Engine] WARNING: libsumo not found, falling back to TRACI!")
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
    """Computes the total physical road length (in km) across all non-internal network edges."""
    total_m = 0.0
    for edge_id in traci.edge.getIDList():
        if not edge_id.startswith(":"):
            try:
                total_m += traci.lane.getLength(f"{edge_id}_0")
            except Exception:
                pass
    return total_m / 1000.0


def init_sensors():
    """Initializes tracking dictionaries for the 5 induction-loop stations on A7 and DN1B."""
    return {
        "A7_J1":   {"name": "A7 - Before Junction 1 (South - Mizil)",   "lanes": ["A7_J1_L0", "A7_J1_L1"], "veh_ids": set(), "speeds": []},
        "A7_J2":   {"name": "A7 - Before Junction 2 (Middle)",          "lanes": ["A7_J2_L0", "A7_J2_L1"], "veh_ids": set(), "speeds": []},
        "A7_J3":   {"name": "A7 - Before Junction 3 (North - Buzau S)", "lanes": ["A7_J3_L0", "A7_J3_L1"], "veh_ids": set(), "speeds": []},
        "DN1B_P1": {"name": "DN1B - Midpoint 1 (Between J1 and J2)",    "lanes": ["DN1B_P1_L0"],           "veh_ids": set(), "speeds": []},
        "DN1B_P2": {"name": "DN1B - Midpoint 2 (Between J2 and J3)",    "lanes": ["DN1B_P2_L0"],           "veh_ids": set(), "speeds": []},
    }

def get_normal_max_speed(traci, vid):
    """Returns the statutory free-flow speed limit (130 km/h cars, 90 km/h trucks)."""
    return NORMAL_TRUCK_SPEED if traci.vehicle.getTypeID(vid) == "heavy_truck" else NORMAL_CAR_SPEED


def spawn_accident(traci, preset, stop_pos, spawn_pos):
    """Spawns two stationary vehicles blocking both A7 lanes at stop_pos."""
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
    print(f"\033[92m[dt_physical_twin]\033[0m [Sec {ACCIDENT_START}] PHYSICAL ACCIDENT SPAWNED on {preset['edge']} at {stop_pos:.1f}m.")


def clear_accident(traci):
    """Removes the two stationary accident vehicles once the incident window ends."""
    active_ids = set(traci.vehicle.getIDList())
    for lane_idx in (0, 1):
        vid = f"accident_veh_L{lane_idx}"
        if vid in active_ids:
            traci.vehicle.remove(vid)
    print(f"\033[92m[dt_physical_twin]\033[0m [Sec {ACCIDENT_END}] PHYSICAL ACCIDENT CLEARED.")


def poll_induction_loops(traci, sensor_groups, p1_speeds=None, p2_speeds=None):
    """
    Polls all induction-loop detectors at 1-second resolution, accumulates DN1B P1/P2
    speed samples, and returns instant presence/speed indicators for A7_J3 and A7_J2.
    """
    j3_has_veh = False
    j2_speeds = []

    for sensor_key, sensor_data in sensor_groups.items():
        for loop_id in sensor_data["lanes"]:
            veh_ids = traci.inductionloop.getLastStepVehicleIDs(loop_id)
            if veh_ids:
                valid_vids = [v for v in veh_ids if not v.startswith("accident_veh_")]
                if not valid_vids:
                    continue

                current_speed_kmh = traci.inductionloop.getLastStepMeanSpeed(loop_id) * 3.6
                if sensor_key == "A7_J3":
                    j3_has_veh = True
                elif sensor_key == "A7_J2" and current_speed_kmh >= 0:
                    j2_speeds.append(current_speed_kmh)

                for vid in valid_vids:
                    if vid not in sensor_data["veh_ids"]:
                        sensor_data["veh_ids"].add(vid)
                        if current_speed_kmh >= 0:
                            sensor_data["speeds"].append(current_speed_kmh)
                    if p1_speeds is not None and sensor_key == "DN1B_P1" and current_speed_kmh >= 0:
                        p1_speeds.append(current_speed_kmh)
                    elif p2_speeds is not None and sensor_key == "DN1B_P2" and current_speed_kmh >= 0:
                        p2_speeds.append(current_speed_kmh)

    j2_mean_speed = round(sum(j2_speeds) / len(j2_speeds), 1) if j2_speeds else None
    return j3_has_veh, j2_mean_speed


def execute_vms_portals(traci, vms_state, vehicles_rerouted, vehicles_speed_limited, random_mod):
    """
    Applies active VMS1 (diversion only) and VMS2 (diversion + variable speed limit)
    commands to vehicles crossing the VMS_J1 and VMS_J2 detector zones.
    """
    if vms_state["vms1_active"]:
        for detector in ("VMS_J1_L0", "VMS_J1_L1"):
            for vid in traci.lanearea.getLastStepVehicleIDs(detector):
                if not vid.startswith("accident_veh_") and vid not in vms_state["eval_j1"]:
                    vms_state["eval_j1"].add(vid)
                    if (
                        traci.vehicle.getTypeID(vid) == "passenger_car"
                        and vms_state["activation_threshold_p1"] == 1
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

    if vms_state["vms2_active"]:
        effective_j2_diversion = vms_state["activation_threshold_p2"] if vms_state["vms1_active"] else 0
        for detector in ("VMS_J2_L0", "VMS_J2_L1"):
            for vid in traci.lanearea.getLastStepVehicleIDs(detector):
                if not vid.startswith("accident_veh_") and vid not in vehicles_rerouted and vid not in vms_state["eval_j2"]:
                    vms_state["eval_j2"].add(vid)
                    if (
                        traci.vehicle.getTypeID(vid) == "passenger_car"
                        and effective_j2_diversion == 1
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
                        traci.vehicle.setMaxSpeed(vid, min(get_normal_max_speed(traci, vid), vms_state["vms2_speed_ms"]))
                        vehicles_speed_limited.add(vid)


def connect_mqtt(loc=None, controller=None):
    """Connects Physical Twin to Mosquitto, subscribes to VMS1/VMS2 topics, and starts a session."""
    reply_event = threading.Event()
    session_ready = threading.Event()
    latest_cmds = {"vms1": None, "vms2": None}

    active_loc = loc or os.environ.get("TWIN_LOC", "N/A")
    active_ctrl = controller or os.environ.get("TWIN_CONTROLLER", "fuzzy")

    def on_connect(client, userdata, flags, rc, props=None):
        if rc == 0:
            client.subscribe([(TOPIC_COMMAND_VMS1, 1), (TOPIC_COMMAND_VMS2, 1), (TOPIC_SESSION_ACK, 1)])
            print(f"\033[92m[dt_physical_twin]\033[0m Connected to Mosquitto (Session: {active_loc} | {active_ctrl.upper()}).")

    def on_message(client, userdata, msg):
        payload = json.loads(msg.payload.decode("utf-8"))
        if msg.topic == TOPIC_SESSION_ACK:
            session_ready.set()
        elif msg.topic == TOPIC_COMMAND_VMS1:
            latest_cmds["vms1"] = payload
            if latest_cmds["vms2"] is not None:
                reply_event.set()
        elif msg.topic == TOPIC_COMMAND_VMS2:
            latest_cmds["vms2"] = payload
            if latest_cmds["vms1"] is not None:
                reply_event.set()

    client = mqtt.Client(callback_api_version=mqtt.CallbackAPIVersion.VERSION2, client_id="sumo_physical_twin")
    client.on_connect = on_connect
    client.on_message = on_message
    client.connect(BROKER_HOST, BROKER_PORT, 60)
    client.loop_start()

    for _ in range(10):
        session_ready.clear()
        client.publish(TOPIC_SESSION, json.dumps({"action": "START", "loc": active_loc, "controller": active_ctrl}), qos=1)
        if session_ready.wait(timeout=1.5):
            break

    return client, reply_event, latest_cmds


def publish_and_wait(client, reply_event, latest_cmds, p1_payload, p2_payload, a7_payload):
    """Publishes independent telemetry packets for P1, P2, and A7, and awaits VMS1 & VMS2 replies."""
    reply_event.clear()
    latest_cmds["vms1"] = None
    latest_cmds["vms2"] = None
    now_ts = round(time.time(), 3)

    p1_payload["timestamp_unix"] = now_ts
    p2_payload["timestamp_unix"] = now_ts
    a7_payload["timestamp_unix"] = now_ts

    client.publish(TOPIC_SENSOR_P1, json.dumps(p1_payload), qos=1)
    client.publish(TOPIC_SENSOR_P2, json.dumps(p2_payload), qos=1)
    client.publish(TOPIC_SENSOR_A7, json.dumps(a7_payload), qos=1)

    reply_event.wait(timeout=5.0)
    return latest_cmds["vms1"], latest_cmds["vms2"]

