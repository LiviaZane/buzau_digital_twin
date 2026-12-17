import os
import ast
import json
import time
import shutil
import random
import threading
import libsumo as traci
from libsumo import constants as tc
import paho.mqtt.client as mqtt

# MQTT & SUMO SIMULATION CONFIGURATION PARAMETERS
BROKER_HOST = os.getenv("MQTT_BROKER", "broker")
BROKER_PORT = int(os.getenv("MQTT_PORT", "1883"))
SCENARIO = os.getenv("SCENARIO", "fuzzy")  # free_traffic, no_vms, waze, always_on, auto_reroute, hysteresis, fuzzy
ACCIDENT_NUMBER = int(os.getenv("ACCIDENT_NUM", "1"))
TRAFFIC_REGIME = os.getenv("TRAFFIC_REGIME", "low").strip().lower()  # low, moderate, peak

SAMPLING_STEP_SEC = 15       # Periodic sensor telemetry reporting interval [seconds]
METRICS_INTERVAL_SEC = 60    # Macroscopic corridor metrics reporting interval [seconds]

SUMO_CONFIG_PATH = "/app/physical_twin/sumo_network/simulation.sumocfg"
ACCIDENT_SAMPLES_DIR = "/app/accident_samples"

TOPIC_VMS_WILDCARD = "buzau_digital_twin/vms/+/command"
TOPIC_SYNC = "buzau_digital_twin/system/sync"
TOPIC_METRICS_60S = "buzau_digital_twin/system/metrics_60s"


# TRAFFIC CLASSIFICATION & NETWORK GEOMETRY CONSTANTS
MIN_FREE_FLOW_SPEED_MS = 65.0 / 3.6        # Threshold for free-flowing vehicle detection [m/s]
CRITICAL_SHOCKWAVE_SPEED_MS = 15.0 / 3.6   # Threshold for shockwave slow vehicle detection [m/s]
MAX_RESIDUAL_QUEUE_SPEED_MS = 35.0 / 3.6   # Threshold for residual queue classification [m/s]
STOPPED_IN_QUEUE_SPEED_MS = 1.0            # Speed below which a vehicle is considered stopped in queue [m/s]
QUEUE_START_SPEED_MS = 10.0                # Speed above which a previously stopped vehicle resumes motion [m/s]
MAX_PASSENGER_CAR_SPEED_KMH = 130.0        # Free-flow speed limit for passenger cars [km/h]
MAX_TRUCK_SPEED_KMH = 90.0                 # Free-flow speed limit for heavy trucks [km/h]
VSL_SAFETY_MARGIN_KMH = 5.0                # Tolerance margin subtracted from VSL limit [km/h]

NETWORK_TOTAL_LANE_KM = 247.29             # Total network lane-kilometers used to compute density (k = N/L) and MFD flow (q = k*v)

SENSOR_STATIONS = {
    "A7_J1": ["A7_J1_L0", "A7_J1_L1"],
    "A7_J2": ["A7_J2_L0", "A7_J2_L1"],
    "A7_J3": ["A7_J3_L0", "A7_J3_L1"],
    "DN1B_P1": ["DN1B_P1_L0"],
    "DN1B_P2": ["DN1B_P2_L0"],
}
ALL_INDUCTIVE_SENSORS = [s for sensors in SENSOR_STATIONS.values() for s in sensors]

VMS_J1_PORTAL_DETECTORS = ["VMS_J1_L0", "VMS_J1_L1"]
VMS_J2_PORTAL_DETECTORS = ["VMS_J2_L0", "VMS_J2_L1"]
ALL_VMS_DETECTORS = VMS_J1_PORTAL_DETECTORS + VMS_J2_PORTAL_DETECTORS

VEHICLE_SUBSCRIPTION_VARS = [
    tc.VAR_SPEED,
    tc.VAR_ROAD_ID,
    tc.VAR_TIMELOSS,
    tc.VAR_ROUTE_ID,
    tc.VAR_CO2EMISSION,
    tc.VAR_FUELCONSUMPTION,
    tc.VAR_COEMISSION,
    tc.VAR_NOXEMISSION,
    tc.VAR_HCEMISSION,
    tc.VAR_PMXEMISSION,
    tc.VAR_DISTANCE,
]

SENSOR_SUBSCRIPTION_VARS = [
    tc.LAST_STEP_VEHICLE_NUMBER,
    tc.LAST_STEP_MEAN_SPEED,
    tc.LAST_STEP_OCCUPANCY,
    tc.LAST_STEP_VEHICLE_ID_LIST,
]


def load_accident_config(accident_num: int) -> tuple[dict, int, int, float]:
    """Reads accident edge location, start/end timestamps, and VMS compliance rate from disk."""
    loc_path = os.path.join(ACCIDENT_SAMPLES_DIR, f"accident{accident_num}_location")
    with open(loc_path, "r", encoding="utf-8") as f:
        content = f.read().strip()
    if not content.startswith("{"):
        content = "{\n" + content + "\n}"
    location_cfg = ast.literal_eval(content)

    times = {}
    time_path = os.path.join(ACCIDENT_SAMPLES_DIR, "accident_time")
    with open(time_path, "r", encoding="utf-8") as f:
        for line in f:
            if "=" in line:
                k, v = line.split("=")
                times[k.strip()] = float(v.strip())
    return location_cfg, int(times["ACCIDENT_START"]), int(times["ACCIDENT_END"]), times["DIVERSION_RATE_VMS"]


def get_vehicle_design_speed_ms(vehicle_id: str) -> float:
    """Returns the nominal maximum speed [m/s] for a passenger car or heavy truck."""
    return (MAX_TRUCK_SPEED_KMH if "Truck" in vehicle_id else MAX_PASSENGER_CAR_SPEED_KMH) / 3.6


class PhysicalTwinSimulator:
    """
    Physical Twin wrapper around SUMO (libsumo):
      - Advances traffic microsimulation at 1s resolution.
      - Injects physical lane-blocking incidents on A7.
      - Publishes inductive loop telemetry and 60s corridor metrics via MQTT.
      - Applies dynamic rerouting and Variable Speed Limits (VSL) commanded by the Digital Twin.
    """

    def __init__(self):
        self.client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id="physical_twin_sumo")
        self.client.on_connect = self._on_connect
        self.client.on_message = self._on_message

        self.lock = threading.Lock()
        self.commands_received = threading.Event()
        self.vms_replied = set()

        self.fsm_state = "IDLE"
        self.vms1_reroute = False
        self.vms2_reroute = False
        self.vsl_limit_kmh = MAX_PASSENGER_CAR_SPEED_KMH
        self.reset_vsl_requested = False

    def _on_connect(self, client, userdata, flags, rc, properties=None):
        print(f"[PHYSICAL] Connected to Mosquitto ({BROKER_HOST}:{BROKER_PORT}) | Scenario: {SCENARIO}")
        client.subscribe(TOPIC_VMS_WILDCARD, qos=1)

    def _on_message(self, client, userdata, message):
        if not message.payload:
            return
        payload = json.loads(message.payload.decode("utf-8"))
        if payload.get("event") == "SIMULATION_END":
            return

        with self.lock:
            vms_id = payload.get("vms_id")
            self.fsm_state = payload.get("fsm_state", self.fsm_state)
            if vms_id == "VMS1":
                self.vms1_reroute = bool(payload.get("reroute_active", False))
                self.vms_replied.add("VMS1")
            elif vms_id == "VMS2":
                self.vms2_reroute = bool(payload.get("reroute_active", False))
                self.vsl_limit_kmh = float(payload.get("vsl_limit_kmh", MAX_PASSENGER_CAR_SPEED_KMH))
                if payload.get("reset_vsl_vehicles", False):
                    self.reset_vsl_requested = True
                self.vms_replied.add("VMS2")

            if {"VMS1", "VMS2"}.issubset(self.vms_replied):
                self.commands_received.set()

    def evaluate_waze_official_routes(self, vehicle_registry: dict) -> int:
        """
        Simulates decentralized GPS navigation (Waze / User Equilibrium) every 60s
        during active incidents: reroutes passenger cars on A7_South_North onto the
        official J1_J3 or J2_J3 diversion corridors whenever their instantaneous
        travel time is lower than staying on A7, without VSL or DN1B protection.
        """
        e_a7 = traci.route.getEdges("route_A7_South_North")
        e_j1 = traci.route.getEdges("route_diversion_J1_J3")
        e_j2 = traci.route.getEdges("route_diversion_J2_J3")

        t_a7 = sum(traci.edge.getTraveltime(e) for e in e_a7)
        t_j1 = sum(traci.edge.getTraveltime(e) for e in e_j1)
        t_j2 = sum(traci.edge.getTraveltime(e) for e in e_j2)

        s_j1 = next((e for e in e_j1 if e not in e_a7), None)
        before_j1 = set(e_j1[: e_j1.index(s_j1)]) if s_j1 else set()

        s_j2 = next((e for e in e_j2 if e not in e_a7), None)
        before_j2 = set(e_j2[: e_j2.index(s_j2)]) if s_j2 else set()

        newly_rerouted = 0
        for vid, info in vehicle_registry.items():
            if info["cat"] == "A7_ONLY_SN" and "Truck" not in vid:
                curr_edge = traci.vehicle.getRoadID(vid)
                if curr_edge in before_j1 and t_j1 < t_a7:
                    traci.vehicle.setRouteID(vid, "route_diversion_J1_J3")
                    info["cat"] = "REROUTED_SN"
                    newly_rerouted += 1
                elif curr_edge in before_j2 and t_j2 < t_a7:
                    traci.vehicle.setRouteID(vid, "route_diversion_J2_J3")
                    info["cat"] = "REROUTED_SN"
                    newly_rerouted += 1
        return newly_rerouted

    def connect_mqtt(self) -> None:
        """Connects to the MQTT broker with automatic retry and starts the network loop."""
        while True:
            try:
                self.client.connect(BROKER_HOST, BROKER_PORT, keepalive=60)
                break
            except Exception:
                time.sleep(1)
        self.client.loop_start()

    def run(self) -> None:
        """Executes the main 1-second simulation loop until all vehicles exit the network."""
        self.connect_mqtt()
        has_accident = SCENARIO != "free_traffic"
        if has_accident:
            acc_cfg, acc_start_sec, acc_end_sec, diversion_rate = load_accident_config(ACCIDENT_NUMBER)
            acc_edge = acc_cfg["edge"]
        else:
            acc_cfg, acc_start_sec, acc_end_sec, diversion_rate, acc_edge = None, -1, -1, 0.0, ""

        # Select and copy the route demand file matching TRAFFIC_REGIME (low, moderate, peak)
        sumo_net_dir = os.path.dirname(SUMO_CONFIG_PATH)
        regime_route_file = os.path.join(sumo_net_dir, f"routes_{TRAFFIC_REGIME}.rou.xml")
        active_route_file = os.path.join(sumo_net_dir, "routes.rou.xml")
        if os.path.exists(regime_route_file):
            shutil.copyfile(regime_route_file, active_route_file)
            print(f"[PHYSICAL] Loaded traffic regime '{TRAFFIC_REGIME.upper()}' from {regime_route_file}")
        else:
            print(f"[PHYSICAL] WARNING: {regime_route_file} not found, using existing routes.rou.xml")

        random.seed(1)
        sumo_cmd = [
            "sumo", "-c", SUMO_CONFIG_PATH, "--seed", "1",
            "--no-warnings", "true", "--no-step-log", "true",
            "--device.rerouting.probability", "0",
        ]

        traci.start(sumo_cmd)

        for sensor in ALL_INDUCTIVE_SENSORS:
            traci.inductionloop.subscribe(sensor, SENSOR_SUBSCRIPTION_VARS)
        for det in ALL_VMS_DETECTORS:
            traci.lanearea.subscribe(det, [tc.LAST_STEP_VEHICLE_ID_LIST])

        uses_vsl = SCENARIO in ("always_on", "hysteresis", "fuzzy")
        physical_accident_flag = 0
        total_rerouted_vehicles = 0
        vms_processed_vehicles = set()
        speed_limited_vehicles = set()
        vehicles_passed_vms2 = set()
        vehicles_stopped_in_queue = set()
        prev_fsm_state = "IDLE"

        vehicle_registry = {}
        last_exit_sec = {"A7_ONLY_SN": -1, "DN1B_ONLY_SN": -1, "REROUTED_SN": -1, "DN1B_NS": -1}
        total_a7_sn_departures = 0

        # Short-window sensor accumulators (reset at every MQTT sync message, max 15s)
        last_sent_step = 0
        sensor_buf = {
            st: {"veh": 0, "free": 0, "slow": 0, "queue": 0, "speed_sum": 0.0, "speed_n": 0, "occ_sum": 0.0, "occ_n": 0}
            for st in SENSOR_STATIONS
        }

        # 60-second macroscopic metric accumulators
        durations_a7, durations_dn1b, durations_rerouted = [], [], []
        speeds_dn1b_sn, speeds_dn1b_ns = [], []
        speeds_j2_60s, speeds_j3_60s = [], []
        distinct_vehicles_60s = {"J2": set(), "J3": set(), "P1": set(), "P2": set()}
        time_loss_60s = 0.0
        total_co2_mg = 0.0
        total_fuel_ml = 0.0
        network_accumulation_60s = []
        network_flow_vehh_60s = []
        network_speed_kmh_60s = []

        # Cumulative statistics per demand group for the 3x3 summary dashboard
        group_stats = {
            "A7_DEMAND": {"fuel_ml": 0.0, "pollutants_mg": 0.0, "dist_m": 0.0, "time_s": 0.0, "timeloss_s": 0.0, "n": 0},
            "DN1B_LOCAL": {"fuel_ml": 0.0, "pollutants_mg": 0.0, "dist_m": 0.0, "time_s": 0.0, "timeloss_s": 0.0, "n": 0},
        }

        step = 0
        while traci.simulation.getMinExpectedNumber() > 0:
            traci.simulationStep()
            step += 1

            # 1. Physical accident injection & removal
            if has_accident and step == acc_start_sec:
                lane_len = traci.lane.getLength(f"{acc_edge}_0")
                stop_pos = max(10.0, lane_len - acc_cfg["meters_from_end"])
                traci.route.add("accident_blockage_route", [acc_edge])
                for lane_idx in (0, 1):
                    vid = f"VEH_ACCIDENT_{lane_idx}"
                    traci.vehicle.add(vid, "accident_blockage_route", typeID="heavy_truck", departLane=str(lane_idx), departPos=str(stop_pos - 5))
                    traci.vehicle.setStop(vid, acc_edge, pos=stop_pos, laneIndex=lane_idx, duration=acc_end_sec - acc_start_sec)
                physical_accident_flag = 1
                print(f"[t={step}s] [PHYSICAL] Accident {ACCIDENT_NUMBER} started")
            elif has_accident and step == acc_end_sec:
                active_ids = set(traci.vehicle.getIDList())
                for lane_idx in (0, 1):
                    vid = f"VEH_ACCIDENT_{lane_idx}"
                    if vid in active_ids:
                        traci.vehicle.remove(vid)
                physical_accident_flag = 0
                print(f"[t={step}s] [PHYSICAL] Accident {ACCIDENT_NUMBER} cleared")

            # 2. Vehicle departures and arrivals tracking
            for vid in traci.simulation.getDepartedIDList():
                for prefix, category in (
                    ("A7_South_North", "A7_ONLY_SN"),
                    ("DN1B_South_North", "DN1B_ONLY_SN"),
                    ("DN1B_North_South", "DN1B_NS"),
                ):
                    if vid.startswith(prefix):
                        vehicle_registry[vid] = {"cat": category, "t_in": step, "dist": 0.0, "timeloss": 0.0}
                        if category == "A7_ONLY_SN":
                            total_a7_sn_departures += 1
                        traci.vehicle.subscribe(vid, VEHICLE_SUBSCRIPTION_VARS)
                        break

            for vid in traci.simulation.getArrivedIDList():
                speed_limited_vehicles.discard(vid)
                vehicles_passed_vms2.discard(vid)
                vehicles_stopped_in_queue.discard(vid)
                if vid in vehicle_registry:
                    info = vehicle_registry.pop(vid)
                    cat = info["cat"]
                    travel_time = max(1, step - info["t_in"])
                    if cat in last_exit_sec:
                        last_exit_sec[cat] = step
                    if cat == "A7_ONLY_SN":
                        durations_a7.append(travel_time)
                    elif cat == "REROUTED_SN":
                        durations_rerouted.append(travel_time)
                    elif cat == "DN1B_ONLY_SN":
                        durations_dn1b.append(travel_time)

                    grp = "A7_DEMAND" if cat in ("A7_ONLY_SN", "REROUTED_SN") else "DN1B_LOCAL"
                    group_stats[grp]["dist_m"] += info["dist"]
                    group_stats[grp]["time_s"] += travel_time
                    group_stats[grp]["timeloss_s"] += info["timeloss"]
                    group_stats[grp]["n"] += 1
            sensor_data = traci.inductionloop.getAllSubscriptionResults()
            vms_data = traci.lanearea.getAllSubscriptionResults()
            veh_data = traci.vehicle.getAllSubscriptionResults()

            # 3. Inductive loop aggregation & critical A7 event detection
            critical_a7_event = False
            for st, loop_list in SENSOR_STATIONS.items():
                buf = sensor_buf[st]
                step_occ = sum(sensor_data[s][tc.LAST_STEP_OCCUPANCY] for s in loop_list if s in sensor_data) / len(loop_list)
                buf["occ_sum"] += step_occ
                buf["occ_n"] += 1

                for s in loop_list:
                    val = sensor_data.get(s)
                    if not val:
                        continue
                    count = val[tc.LAST_STEP_VEHICLE_NUMBER]
                    speed = val[tc.LAST_STEP_MEAN_SPEED]
                    if count > 0 and speed >= 0:
                        buf["veh"] += count
                        buf["speed_sum"] += speed * count
                        buf["speed_n"] += count
                        if speed >= MIN_FREE_FLOW_SPEED_MS:
                            buf["free"] += count
                        if speed <= CRITICAL_SHOCKWAVE_SPEED_MS:
                            buf["slow"] += count
                            if st == "A7_J2" and self.fsm_state == "NORMAL":
                                critical_a7_event = True
                        if speed <= MAX_RESIDUAL_QUEUE_SPEED_MS:
                            buf["queue"] += count

            # Monitor queue discharge downstream of VMS2 during ACCIDENT_ACTIVE
            queue_started_now = False
            if self.fsm_state == "ACCIDENT_ACTIVE":
                for det in VMS_J2_PORTAL_DETECTORS:
                    det_val = vms_data.get(det)
                    if det_val:
                        vehicles_passed_vms2.update(det_val[tc.LAST_STEP_VEHICLE_ID_LIST])

                start_threshold = min(QUEUE_START_SPEED_MS, (self.vsl_limit_kmh - VSL_SAFETY_MARGIN_KMH) / 3.6)
                for vid in list(vehicles_passed_vms2):
                    if vid in vehicle_registry and vehicle_registry[vid]["cat"] == "A7_ONLY_SN" and vid in veh_data:
                        v_cur = veh_data[vid][tc.VAR_SPEED]
                        if v_cur < STOPPED_IN_QUEUE_SPEED_MS:
                            vehicles_stopped_in_queue.add(vid)
                        elif vid in vehicles_stopped_in_queue and v_cur > start_threshold:
                            queue_started_now = True
                            critical_a7_event = True
                            break

            active_vehicles_after_vms2 = any(
                vid in vehicle_registry and vehicle_registry[vid]["cat"] == "A7_ONLY_SN"
                for vid in vehicles_passed_vms2
            )

            # 4. Hybrid MQTT transmission: Periodic every 15s + Instant on A7 critical events
            is_periodic_15s = (step % SAMPLING_STEP_SEC == 0)
            if is_periodic_15s or critical_a7_event:
                dt_sec = step - last_sent_step
                last_sent_step = step
                trigger = "PERIODIC_15S" if is_periodic_15s else "EVENT_A7"

                stations_to_send = SENSOR_STATIONS.keys() if is_periodic_15s else ("A7_J1", "A7_J2", "A7_J3")
                for st in stations_to_send:
                    buf = sensor_buf[st]
                    sensor_payload = {
                        "timestamp_sec": step,
                        "dt_sec": dt_sec,
                        "sensor_id": st,
                        "trigger": trigger,
                        "vehicles": buf["veh"],
                        "free_flow_vehicles": buf["free"],
                        "slow_vehicles": buf["slow"],
                        "residual_queue_vehicles": buf["queue"],
                        "occupancy_pct": round(buf["occ_sum"] / buf["occ_n"], 2) if buf["occ_n"] > 0 else 0.0,
                        "speed_ms": round(buf["speed_sum"] / buf["speed_n"], 2) if buf["speed_n"] > 0 else -1.0,
                    }
                    self.client.publish(
                        f"buzau_digital_twin/sensors/{st}/telemetry",
                        json.dumps(sensor_payload),
                        qos=1,
                        retain=False,
                    )
                    sensor_buf[st] = {"veh": 0, "free": 0, "slow": 0, "queue": 0, "speed_sum": 0.0, "speed_n": 0, "occ_sum": 0.0, "occ_n": 0}

                self.commands_received.clear()
                with self.lock:
                    self.vms_replied.clear()

                sync_payload = {
                    "timestamp_sec": step,
                    "dt_sec": dt_sec,
                    "is_periodic_15s": is_periodic_15s,
                    "queue_started_after_vms2": queue_started_now,
                    "active_vehicles_after_vms2": active_vehicles_after_vms2,
                }
                self.client.publish(TOPIC_SYNC, json.dumps(sync_payload), qos=1, retain=False)
                self.commands_received.wait(timeout=5.0)

                with self.lock:
                    if self.fsm_state == "RECOVERY2" and prev_fsm_state != "RECOVERY2":
                        vms_processed_vehicles.clear()
                    prev_fsm_state = self.fsm_state

                    if self.reset_vsl_requested:
                        self.reset_vsl_requested = False
                        for vid in speed_limited_vehicles:
                            if vid in vehicle_registry:
                                traci.vehicle.setMaxSpeed(vid, get_vehicle_design_speed_ms(vid))
                        speed_limited_vehicles.clear()
                        vehicles_stopped_in_queue.clear()

            # 5. Apply active VMS1 & VMS2 rerouting/VSL (or Waze User Equilibrium every 60s)
            if SCENARIO == "waze":
                if has_accident and acc_start_sec <= step <= acc_end_sec and step % 60 == 0:
                    total_rerouted_vehicles += self.evaluate_waze_official_routes(vehicle_registry)
            elif self.fsm_state in ("ACCIDENT_ACTIVE", "RECOVERY1") and self.vms1_reroute:

                for det in VMS_J1_PORTAL_DETECTORS:
                    det_val = vms_data.get(det)
                    if not det_val:
                        continue
                    for vid in det_val[tc.LAST_STEP_VEHICLE_ID_LIST]:
                        if ("VMS1", vid) not in vms_processed_vehicles:
                            vms_processed_vehicles.add(("VMS1", vid))
                            route_id = veh_data[vid][tc.VAR_ROUTE_ID] if vid in veh_data else traci.vehicle.getRouteID(vid)
                            if route_id == "route_A7_South_North" and random.random() < diversion_rate:
                                traci.vehicle.setRouteID(vid, "route_diversion_J1_J3")
                                total_rerouted_vehicles += 1
                                if vid in vehicle_registry:
                                    vehicle_registry[vid]["cat"] = "REROUTED_SN"

            if self.fsm_state in ("ACCIDENT_ACTIVE", "RECOVERY1", "RECOVERY2"):
                for det in VMS_J2_PORTAL_DETECTORS:
                    det_val = vms_data.get(det)
                    if not det_val:
                        continue
                    for vid in det_val[tc.LAST_STEP_VEHICLE_ID_LIST]:
                        route_id = veh_data[vid][tc.VAR_ROUTE_ID] if vid in veh_data else traci.vehicle.getRouteID(vid)
                        if route_id != "route_A7_South_North":
                            continue
                        rerouted_now = False
                        if self.fsm_state in ("ACCIDENT_ACTIVE", "RECOVERY1") and self.vms2_reroute:
                            if ("VMS2", vid) not in vms_processed_vehicles:
                                vms_processed_vehicles.add(("VMS2", vid))
                                if random.random() < diversion_rate:
                                    traci.vehicle.setRouteID(vid, "route_diversion_J2_J3")
                                    total_rerouted_vehicles += 1
                                    rerouted_now = True
                                    if vid in vehicle_registry:
                                        vehicle_registry[vid]["cat"] = "REROUTED_SN"
                        if uses_vsl and not rerouted_now and vid not in speed_limited_vehicles:
                            limit_ms = min(self.vsl_limit_kmh / 3.6, get_vehicle_design_speed_ms(vid))
                            traci.vehicle.setMaxSpeed(vid, limit_ms)
                            speed_limited_vehicles.add(vid)

            # 6. Collect 60-second corridor & MFD metrics (including CO2, fuel, and air pollutants)
            for s in SENSOR_STATIONS["A7_J2"]:
                if s in sensor_data:
                    distinct_vehicles_60s["J2"].update(sensor_data[s][tc.LAST_STEP_VEHICLE_ID_LIST])
                    if sensor_data[s][tc.LAST_STEP_VEHICLE_NUMBER] > 0:
                        speeds_j2_60s.append(sensor_data[s][tc.LAST_STEP_MEAN_SPEED])
            for s in SENSOR_STATIONS["A7_J3"]:
                if s in sensor_data:
                    distinct_vehicles_60s["J3"].update(sensor_data[s][tc.LAST_STEP_VEHICLE_ID_LIST])
                    if sensor_data[s][tc.LAST_STEP_VEHICLE_NUMBER] > 0:
                        speeds_j3_60s.append(sensor_data[s][tc.LAST_STEP_MEAN_SPEED])
            if "DN1B_P1_L0" in sensor_data:
                distinct_vehicles_60s["P1"].update(sensor_data["DN1B_P1_L0"][tc.LAST_STEP_VEHICLE_ID_LIST])
            if "DN1B_P2_L0" in sensor_data:
                distinct_vehicles_60s["P2"].update(sensor_data["DN1B_P2_L0"][tc.LAST_STEP_VEHICLE_ID_LIST])

            active_vehicles_step = len(vehicle_registry)
            speed_sum_step = 0.0

            for vid, info in vehicle_registry.items():
                v_d = veh_data.get(vid)
                if not v_d or v_d[tc.VAR_SPEED] < 0 or v_d[tc.VAR_FUELCONSUMPTION] < 0:
                    continue
                cat = info["cat"]
                info["dist"] = max(0.0, v_d[tc.VAR_DISTANCE])
                info["timeloss"] = max(0.0, v_d[tc.VAR_TIMELOSS])

                fuel_step = max(0.0, v_d[tc.VAR_FUELCONSUMPTION])
                pollutants_step = max(
                    0.0,
                    v_d[tc.VAR_COEMISSION] + v_d[tc.VAR_NOXEMISSION] + v_d[tc.VAR_HCEMISSION] + v_d[tc.VAR_PMXEMISSION],
                )

                speed_sum_step += v_d[tc.VAR_SPEED]

                total_co2_mg += v_d[tc.VAR_CO2EMISSION]
                total_fuel_ml += fuel_step

                grp = "A7_DEMAND" if cat in ("A7_ONLY_SN", "REROUTED_SN") else "DN1B_LOCAL"
                group_stats[grp]["fuel_ml"] += fuel_step
                group_stats[grp]["pollutants_mg"] += pollutants_step

                if cat in ("A7_ONLY_SN", "DN1B_ONLY_SN", "REROUTED_SN"):
                    time_loss_60s += v_d[tc.VAR_TIMELOSS]
                if cat in ("DN1B_ONLY_SN", "REROUTED_SN") and not v_d[tc.VAR_ROAD_ID].startswith(("949", "950", "951", "1408")):
                    speeds_dn1b_sn.append(v_d[tc.VAR_SPEED])
                elif cat == "DN1B_NS":
                    speeds_dn1b_ns.append(v_d[tc.VAR_SPEED])

            network_accumulation_60s.append(active_vehicles_step)
            mean_net_speed_kmh = (speed_sum_step / active_vehicles_step) * 3.6 if active_vehicles_step > 0 else 0.0
            network_speed_kmh_60s.append(mean_net_speed_kmh)
            network_flow_vehh_60s.append((active_vehicles_step / NETWORK_TOTAL_LANE_KM) * mean_net_speed_kmh)
            if step % METRICS_INTERVAL_SEC == 0:
                s_a7 = group_stats["A7_DEMAND"]
                s_dn = group_stats["DN1B_LOCAL"]
                mean_speed_a7_kmh = round((s_a7["dist_m"] / s_a7["time_s"]) * 3.6, 2) if s_a7["time_s"] > 0 else -1.0
                mean_speed_dn_kmh = round((s_dn["dist_m"] / s_dn["time_s"]) * 3.6, 2) if s_dn["time_s"] > 0 else -1.0
                diverted_pct = round((total_rerouted_vehicles / total_a7_sn_departures) * 100.0, 2) if total_a7_sn_departures > 0 else 0.0

                metrics_payload = {
                    "timestamp_sec": step,
                    "physical_accident": physical_accident_flag,
                    "A7_J2_speed_SN": round(sum(speeds_j2_60s) / len(speeds_j2_60s), 2) if speeds_j2_60s else -1.0,
                    "A7_J2_flow_SN": len(distinct_vehicles_60s["J2"]),
                    "A7_J3_speed_SN": round(sum(speeds_j3_60s) / len(speeds_j3_60s), 2) if speeds_j3_60s else -1.0,
                    "A7_J3_flow_SN": len(distinct_vehicles_60s["J3"]),
                    "DN1B_P1_flow_SN": len(distinct_vehicles_60s["P1"]),
                    "DN1B_P2_flow_SN": len(distinct_vehicles_60s["P2"]),
                    "DN1B_mean_speed_SN": round(sum(speeds_dn1b_sn) / len(speeds_dn1b_sn), 2) if speeds_dn1b_sn else -1.0,
                    "DN1B_mean_speed_NS": round(sum(speeds_dn1b_ns) / len(speeds_dn1b_ns), 2) if speeds_dn1b_ns else -1.0,
                    "rerouted_vehicles_cumulative": total_rerouted_vehicles,
                    "mean_travel_time_A7_SN": round(sum(durations_a7) / len(durations_a7), 2) if durations_a7 else -1.0,
                    "mean_travel_time_DN1B_SN": round(sum(durations_dn1b) / len(durations_dn1b), 2) if durations_dn1b else -1.0,
                    "total_time_loss_SN": round(time_loss_60s, 2),
                    "last_exit_A7_only_SN": last_exit_sec["A7_ONLY_SN"],
                    "last_exit_DN1B_only_SN": last_exit_sec["DN1B_ONLY_SN"],
                    "last_exit_rerouted_SN": last_exit_sec["REROUTED_SN"],
                    "total_CO2_kg": round(total_co2_mg / 1_000_000.0, 2),
                    "total_fuel_liters": round(total_fuel_ml / 1_000_000.0, 2),
                    "active_vehicles_network": round(sum(network_accumulation_60s) / len(network_accumulation_60s), 1),
                    "mean_network_flow_vehh": round(sum(network_flow_vehh_60s) / len(network_flow_vehh_60s), 1),
                    "mean_travel_time_rerouted_SN": round(sum(durations_rerouted) / len(durations_rerouted), 2) if durations_rerouted else -1.0,
                    "last_exit_DN1B_NS": last_exit_sec["DN1B_NS"],
                    "mean_speed_A7_demand_kmh": mean_speed_a7_kmh,
                    "mean_speed_DN1B_local_kmh": mean_speed_dn_kmh,
                    "mean_travel_time_A7_demand_sec": round(s_a7["time_s"] / s_a7["n"], 2) if s_a7["n"] > 0 else 0.0,
                    "mean_travel_time_DN1B_local_sec": round(s_dn["time_s"] / s_dn["n"], 2) if s_dn["n"] > 0 else 0.0,
                    "mean_time_loss_A7_demand_sec": round(s_a7["timeloss_s"] / s_a7["n"], 2) if s_a7["n"] > 0 else 0.0,
                    "mean_time_loss_DN1B_local_sec": round(s_dn["timeloss_s"] / s_dn["n"], 2) if s_dn["n"] > 0 else 0.0,
                    "diverted_traffic_pct": diverted_pct,
                    "fuel_A7_demand_liters": round(s_a7["fuel_ml"] / 1_000_000.0, 2),
                    "fuel_DN1B_local_liters": round(s_dn["fuel_ml"] / 1_000_000.0, 2),
                    "pollutants_A7_demand_kg": round(s_a7["pollutants_mg"] / 1_000_000.0, 2),
                    "pollutants_DN1B_local_kg": round(s_dn["pollutants_mg"] / 1_000_000.0, 2),
                    "mean_network_speed_kmh": round(sum(network_speed_kmh_60s) / len(network_speed_kmh_60s), 2),
                }
                self.client.publish(TOPIC_METRICS_60S, json.dumps(metrics_payload), qos=1, retain=False)

                durations_a7.clear()
                durations_dn1b.clear()
                durations_rerouted.clear()
                speeds_dn1b_sn.clear()
                speeds_dn1b_ns.clear()
                speeds_j2_60s.clear()
                speeds_j3_60s.clear()
                for k in distinct_vehicles_60s:
                    distinct_vehicles_60s[k].clear()
                time_loss_60s = 0.0
                network_accumulation_60s.clear()
                network_flow_vehh_60s.clear()
                network_speed_kmh_60s.clear()

        traci.close()
        self.client.publish(TOPIC_SYNC, json.dumps({"event": "SIMULATION_END"}), qos=1, retain=False)
        self.client.publish(TOPIC_METRICS_60S, json.dumps({"event": "SIMULATION_END"}), qos=1, retain=False)
        time.sleep(1.0)
        self.client.loop_stop()
        self.client.disconnect()
        print(f"[PHYSICAL] SUMO simulation completed at t={step}s.")


if __name__ == "__main__":
    PhysicalTwinSimulator().run()

