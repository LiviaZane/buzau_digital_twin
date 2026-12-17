import os
import sys
import json
import time
from collections import deque
import paho.mqtt.client as mqtt

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))

from fuzzy_controller import FuzzyController
from hysteresis_controller import HysteresisController
from evaluation.generate_csv import MqttCsvLogger

# MQTT & SIMULATION RUNTIME CONFIGURATION
BROKER_HOST = os.getenv("MQTT_BROKER", "broker")
BROKER_PORT = int(os.getenv("MQTT_PORT", "1883"))
SCENARIO = os.getenv("SCENARIO", "fuzzy")  # free_traffic, no_vms, waze, always_on, auto_reroute, hysteresis, fuzzy
ACCIDENT_NUMBER = os.getenv("ACCIDENT_NUM", "1")
TRAFFIC_REGIME = os.getenv("TRAFFIC_REGIME", "low").strip().lower()  # low, moderate, peak
SAMPLING_STEP_SEC = 15  # Periodic telemetry sampling interval [seconds]
TOPIC_SENSORS_WILDCARD = "buzau_digital_twin/sensors/+/telemetry"
TOPIC_SYNC = "buzau_digital_twin/system/sync"
TOPIC_VMS1_CMD = "buzau_digital_twin/vms/VMS1/command"
TOPIC_VMS2_CMD = "buzau_digital_twin/vms/VMS2/command"

# FINITE STATE MACHINE (FSM) & VSL THRESHOLD PARAMETERS
MIN_FREE_FLOW_SPEED_KMH = 65.0           # Minimum speed for a vehicle to be classified as free-flowing [km/h]
CRITICAL_SHOCKWAVE_SPEED_KMH = 15.0      # Speed threshold below which vehicles trigger a shockwave alert [km/h]
MIN_TRAFFIC_RESUMPTION_SPEED_KMH = 65.0  # Minimum speed confirming traffic flow resumption after blockage [km/h]
MAX_RESIDUAL_QUEUE_SPEED_KMH = 35.0      # Upper speed bound for residual queue dissipation check [km/h]
FALLBACK_NORMALIZATION_SPEED_KMH = 65.0  # Default recovery normalization threshold if uncalibrated [km/h]
J2_BLOCKAGE_OCCUPANCY_PCT = 80.0         # Occupancy threshold confirming queue spillback at J2 [%]
J2_CLEARANCE_OCCUPANCY_PCT = 50.0        # Occupancy threshold confirming queue dissipation at J2 [%]
MAX_PASSENGER_CAR_SPEED_KMH = 130.0      # Highway posted speed limit [km/h]
VSL_STEP_DOWN_LEVELS_KMH = [90.0, 60.0, 30.0]   # Progressive VSL speed reduction steps during incident [km/h]
VSL_STEP_UP_LEVELS_KMH = [60.0, 90.0, 130.0]    # Progressive VSL speed restoration steps during recovery [km/h]
VSL_STEP_HOLD_DURATION_SEC = 60          # Minimum hold time per VSL step before transitioning [seconds]
VSL_SAFETY_MARGIN_KMH = 5.0              # Speed tolerance margin below active VSL limit [km/h]
NORMAL_TRAFFIC_WINDOW_SEC = 60           # Sliding window to confirm active station traffic [seconds]
STATION_INACTIVITY_TIMEOUT_SEC = 300     # Inactivity timeout after which a station reverts to IDLE [seconds]
SHOCKWAVE_DETECTION_WINDOW_SEC = 180     # Sliding window for shockwave vehicle accumulation at J2 [seconds]
J2_BLOCKAGE_CONFIRMATION_SEC = 60        # Sustained high occupancy duration at J2 to confirm queue [seconds]
J2_CLEARANCE_CONFIRMATION_SEC = 60       # Sustained low occupancy duration at J2 to confirm clearance [seconds]
J3_ZERO_FLOW_CONFIRMATION_SEC = 180      # Zero-vehicle duration at J3 required to detect downstream blockage [s]
J3_MIN_INCIDENT_BLOCKAGE_SEC = 180       # Minimum zero-flow duration at J3 during an active incident [seconds]
J3_CLEARANCE_WINDOW_SEC = 180            # Sliding window to confirm downstream flow resumption at J3 [seconds]
NO_QUEUE_FOR_NORMAL_DURATION_SEC = 180   # Queue-free duration at J2 required before returning to NORMAL [seconds]
NORMALIZATION_WINDOW_SEC = 180           # Sliding window to verify sustained normal speeds at J2 & J3 [seconds]
NORMAL_TRAFFIC_VEHICLE_THRESHOLD = 1     # Minimum free-flowing vehicles to mark station as NORMAL_TRAFFIC
SHOCKWAVE_VEHICLE_THRESHOLD = 20         # Minimum slow vehicles at J2 within window to trigger accident state
J2_CLEARANCE_VEHICLE_THRESHOLD = 10      # Minimum free-flowing vehicles at J2 to confirm queue clearance
J3_CLEARANCE_VEHICLE_THRESHOLD = 30      # Minimum free-flowing vehicles at J3 to confirm downstream clearance
NORMALIZATION_VEHICLE_THRESHOLD = 15     # Minimum normalized-speed vehicles at J2 & J3 to close incident


def update_sliding_window(event_queue: deque, current_step: int, window_sec: int, new_events: int = 0) -> None:
    """Appends new event timestamps and evicts entries older than `window_sec`."""
    for _ in range(new_events):
        event_queue.append(current_step)
    while event_queue and current_step - event_queue[0] > window_sec:
        event_queue.popleft()


class DigitalTwinBrain:
    """
    Core decision engine of the Digital Twin:
      1. Tracks station states (IDLE vs NORMAL_TRAFFIC) across A7_J1, A7_J2, A7_J3.
      2. Executes the 5-state incident management FSM (IDLE -> NORMAL -> ACCIDENT_ACTIVE -> RECOVERY1 -> RECOVERY2).
      3. Computes Variable Speed Limits (VSL) and delegates DN1B diversion decisions to Fuzzy/Hysteresis controllers.
    """

    def __init__(self, strategy: str):
        self.strategy = strategy
        self.uses_vsl = strategy in ("always_on", "hysteresis", "fuzzy")
        self.fuzzy_ctrl = FuzzyController() if strategy == "fuzzy" else None
        self.hyst_ctrl = HysteresisController(SAMPLING_STEP_SEC) if strategy == "hysteresis" else None

        self.network_state = "IDLE"
        self.vsl_limit_kmh = MAX_PASSENGER_CAR_SPEED_KMH
        self.accident_entry_sec = 0
        self.recovery_entry_sec = 0
        self.vsl_step_index = 0

        self.station_state = {"J1": "IDLE", "J2": "IDLE", "J3": "IDLE"}
        self.free_flow_timestamps = {"J1": deque(), "J2": deque(), "J3": deque()}
        self.last_activity_sec = {"J1": -9999, "J2": -9999, "J3": -9999}

        self.is_calibrated = False
        self.a7_speed_sum = {"J2": 0.0, "J3": 0.0}
        self.a7_vehicle_count = {"J2": 0, "J3": 0}
        self.normalization_threshold_ms = {
            "J2": FALLBACK_NORMALIZATION_SPEED_KMH / 3.6,
            "J3": FALLBACK_NORMALIZATION_SPEED_KMH / 3.6,
        }

        self.j2_shockwave_timestamps = deque()
        self.j2_blocked_duration = 0
        self.j2_clearance_duration = 0
        self.j2_cleared_vehicles = 0
        self.j3_zero_flow_duration = 0
        self.last_j3_speed_kmh = FALLBACK_NORMALIZATION_SPEED_KMH

        self.j2_queue_free_duration = 0
        self.had_j2_queue = False
        self.had_j3_blockage = False
        self.j3_clearance_timestamps = deque()
        self.normalization_timestamps = {"J2": deque(), "J3": deque()}
        self.last_dn1b_decision = (False, False)
        self.unix_start_time = int(time.time())

    def _reset_clearance_counters(self) -> None:
        """Resets temporary clearance timers and vehicle counters between FSM phases."""
        self.j2_clearance_duration = 0
        self.j2_cleared_vehicles = 0
        self.j3_clearance_timestamps.clear()
    def evaluate_step(self, sync_msg: dict, sensor_cache: dict) -> tuple[dict, dict]:
        """
        Processes one synchronized simulation step, updates the FSM, and builds VMS1/VMS2 command payloads.
        """
        step = sync_msg["timestamp_sec"]
        dt = sync_msg.get("dt_sec", SAMPLING_STEP_SEC)
        is_periodic_15s = sync_msg.get("is_periodic_15s", True)
        queue_started = sync_msg.get("queue_started_after_vms2", False)
        active_vehicles_after_vms2 = sync_msg.get("active_vehicles_after_vms2", False)

        # 1. Update station states (J1, J2, J3) from inductive loop telemetry
        for st in ("J1", "J2", "J3"):
            data = sensor_cache.get(f"A7_{st}", {})
            if data.get("vehicles", 0) > 0:
                self.last_activity_sec[st] = step
            update_sliding_window(
                self.free_flow_timestamps[st], step, NORMAL_TRAFFIC_WINDOW_SEC, data.get("free_flow_vehicles", 0)
            )
            if len(self.free_flow_timestamps[st]) >= NORMAL_TRAFFIC_VEHICLE_THRESHOLD:
                self.station_state[st] = "NORMAL_TRAFFIC"
            elif step - self.last_activity_sec[st] >= STATION_INACTIVITY_TIMEOUT_SEC:
                self.station_state[st] = "IDLE"

        # Accumulate pre-incident free-flow speeds on A7 for dynamic threshold calibration
        if self.network_state == "NORMAL" and not self.is_calibrated:
            for st in ("J2", "J3"):
                data = sensor_cache.get(f"A7_{st}", {})
                if data.get("vehicles", 0) > 0 and data.get("speed_ms", -1.0) >= 0:
                    self.a7_speed_sum[st] += data["speed_ms"] * data["vehicles"]
                    self.a7_vehicle_count[st] += data["vehicles"]
        d_j2 = sensor_cache.get("A7_J2", {})
        d_j3 = sensor_cache.get("A7_J3", {})
        occ_j2 = d_j2.get("occupancy_pct", 0.0)
        speed_j2_ms = d_j2.get("speed_ms", -1.0)
        speed_j3_ms = d_j3.get("speed_ms", -1.0)

        # Track zero-traffic duration at J3 (only when road emptied from free-flow, not stationary queue)
        if d_j3.get("vehicles", 0) > 0:
            if speed_j3_ms >= 0:
                self.last_j3_speed_kmh = speed_j3_ms * 3.6
            self.j3_zero_flow_duration = 0
        elif self.last_j3_speed_kmh >= MIN_FREE_FLOW_SPEED_KMH:
            self.j3_zero_flow_duration += dt
            if self.network_state in ("ACCIDENT_ACTIVE", "RECOVERY1") and self.j3_zero_flow_duration >= J3_MIN_INCIDENT_BLOCKAGE_SEC:
                self.had_j3_blockage = True
        else:
            self.j3_zero_flow_duration = 0

        # Track shockwave slow vehicles and queue persistence at J2
        update_sliding_window(self.j2_shockwave_timestamps, step, SHOCKWAVE_DETECTION_WINDOW_SEC, d_j2.get("slow_vehicles", 0))

        if occ_j2 >= J2_BLOCKAGE_OCCUPANCY_PCT and (speed_j2_ms < 0 or speed_j2_ms < CRITICAL_SHOCKWAVE_SPEED_KMH / 3.6):
            self.j2_blocked_duration += dt
            if self.network_state in ("ACCIDENT_ACTIVE", "RECOVERY1") and self.j2_blocked_duration >= J2_BLOCKAGE_CONFIRMATION_SEC:
                self.had_j2_queue = True
        else:
            self.j2_blocked_duration = 0

        if d_j2.get("residual_queue_vehicles", 0) > 0 or occ_j2 >= J2_BLOCKAGE_OCCUPANCY_PCT:
            self.j2_queue_free_duration = 0
        else:
            self.j2_queue_free_duration += dt

        # 2. Finite State Machine (FSM) state transitions
        reset_vsl_now = False

        if self.network_state == "IDLE":
            if self.station_state["J1"] == "NORMAL_TRAFFIC":
                self.network_state = "NORMAL"
                print(f"[t={step}s] [DIGITAL] State: IDLE -> NORMAL")

        elif self.network_state == "NORMAL":
            detected_sensor = None
            reason = ""
            downstream_blocked = self.station_state["J3"] != "NORMAL_TRAFFIC"

            if self.station_state["J1"] == "NORMAL_TRAFFIC":
                if downstream_blocked and len(self.j2_shockwave_timestamps) >= SHOCKWAVE_VEHICLE_THRESHOLD:
                    detected_sensor = "A7_J2"
                    self.had_j2_queue = True
                    reason = f"Shockwave ({len(self.j2_shockwave_timestamps)} veh)"
                elif (
                    downstream_blocked
                    and occ_j2 >= J2_BLOCKAGE_OCCUPANCY_PCT
                    and (speed_j2_ms < 0 or speed_j2_ms <= CRITICAL_SHOCKWAVE_SPEED_KMH / 3.6)
                ):
                    detected_sensor = "A7_J2"
                    self.had_j2_queue = True
                    reason = f"Stationary queue at J2 (occ={occ_j2:.1f}%)"
                elif (
                    self.station_state["J3"] == "NORMAL_TRAFFIC"
                    and self.j3_zero_flow_duration >= J3_ZERO_FLOW_CONFIRMATION_SEC
                ):
                    detected_sensor = "A7_J3"
                    self.had_j3_blockage = True
                    reason = f"Zero traffic ({self.j3_zero_flow_duration}s)"

            if detected_sensor:
                self.network_state = "ACCIDENT_ACTIVE"
                self.accident_entry_sec = step
                self.vsl_step_index = 0
                self.vsl_limit_kmh = VSL_STEP_DOWN_LEVELS_KMH[0] if self.uses_vsl else MAX_PASSENGER_CAR_SPEED_KMH
                self._reset_clearance_counters()
                reset_vsl_now = True

                if not self.is_calibrated:
                    self.is_calibrated = True
                    for st in ("J2", "J3"):
                        if self.a7_vehicle_count[st] > 0:
                            mean_v_kmh = (self.a7_speed_sum[st] / self.a7_vehicle_count[st]) * 3.6
                            self.normalization_threshold_ms[st] = (mean_v_kmh / 2.0) / 3.6
                    print(
                        f"[t={step}s] [DIGITAL] A7 Calibration | "
                        f"J2={self.normalization_threshold_ms['J2']*3.6:.1f} km/h | "
                        f"J3={self.normalization_threshold_ms['J3']*3.6:.1f} km/h"
                    )

                if self.fuzzy_ctrl:
                    self.fuzzy_ctrl.on_accident_detected(step)
                if self.hyst_ctrl:
                    self.hyst_ctrl.on_accident_detected(step)
                self.last_dn1b_decision = (True, True)
                print(
                    f"[t={step}s] [DIGITAL] State: NORMAL -> ACCIDENT_ACTIVE | "
                    f"{detected_sensor} [{reason}] | VSL={int(self.vsl_limit_kmh)} km/h"
                )
            elif all(st == "IDLE" for st in self.station_state.values()):
                self.network_state = "IDLE"
                print(f"[t={step}s] [DIGITAL] State: NORMAL -> IDLE")

        elif self.network_state == "ACCIDENT_ACTIVE":
            if self.uses_vsl:
                vsl_idx = min((step - self.accident_entry_sec) // VSL_STEP_HOLD_DURATION_SEC, len(VSL_STEP_DOWN_LEVELS_KMH) - 1)
                if vsl_idx > self.vsl_step_index:
                    self.vsl_step_index = vsl_idx
                    self.vsl_limit_kmh = VSL_STEP_DOWN_LEVELS_KMH[self.vsl_step_index]
                    print(f"[t={step}s] [DIGITAL] VMS2 speed limit: {int(self.vsl_limit_kmh)} km/h")

            highway_clearing = occ_j2 < J2_BLOCKAGE_OCCUPANCY_PCT or d_j3.get("vehicles", 0) > 0
            upstream_drained = (
                (step - self.accident_entry_sec) >= J2_BLOCKAGE_CONFIRMATION_SEC
                and self.station_state["J1"] == "IDLE"
                and self.station_state["J2"] == "IDLE"
                and not active_vehicles_after_vms2
            )
            if (queue_started and highway_clearing) or upstream_drained:
                self.network_state = "RECOVERY1"
                self._reset_clearance_counters()
                reset_vsl_now = True
                print(f"[t={step}s] [DIGITAL] State: ACCIDENT_ACTIVE -> RECOVERY1")
        elif self.network_state == "RECOVERY1":
            movement_threshold_ms = min(MIN_TRAFFIC_RESUMPTION_SPEED_KMH, self.vsl_limit_kmh - VSL_SAFETY_MARGIN_KMH) / 3.6
            if occ_j2 < J2_CLEARANCE_OCCUPANCY_PCT and (speed_j2_ms < 0 or speed_j2_ms >= movement_threshold_ms):
                self.j2_clearance_duration += dt
                if speed_j2_ms >= movement_threshold_ms:
                    self.j2_cleared_vehicles += d_j2.get("free_flow_vehicles", 0)
            else:
                self.j2_clearance_duration = 0
                self.j2_cleared_vehicles = 0

            update_sliding_window(self.j3_clearance_timestamps, step, J3_CLEARANCE_WINDOW_SEC, d_j3.get("free_flow_vehicles", 0))

            confirmed_j2 = (
                self.had_j2_queue
                and self.j2_clearance_duration >= J2_CLEARANCE_CONFIRMATION_SEC
                and self.j2_cleared_vehicles >= J2_CLEARANCE_VEHICLE_THRESHOLD
            )
            confirmed_j3 = self.had_j3_blockage and len(self.j3_clearance_timestamps) >= J3_CLEARANCE_VEHICLE_THRESHOLD

            if confirmed_j2 or confirmed_j3:
                self.network_state = "RECOVERY2"
                self.recovery_entry_sec = step
                self.vsl_step_index = 0
                self.vsl_limit_kmh = VSL_STEP_UP_LEVELS_KMH[0] if self.uses_vsl else MAX_PASSENGER_CAR_SPEED_KMH
                self._reset_clearance_counters()
                self.had_j2_queue = False
                self.had_j3_blockage = False
                self.j2_shockwave_timestamps.clear()
                self.normalization_timestamps["J2"].clear()
                self.normalization_timestamps["J3"].clear()
                reset_vsl_now = True
                if self.fuzzy_ctrl:
                    self.fuzzy_ctrl.on_recovery_entered()
                if self.hyst_ctrl:
                    self.hyst_ctrl.on_recovery_entered()
                self.last_dn1b_decision = (False, False)
                print(f"[t={step}s] [DIGITAL] State: RECOVERY1 -> RECOVERY2 | VSL={int(self.vsl_limit_kmh)} km/h")

        elif self.network_state == "RECOVERY2":
            if self.uses_vsl:
                vsl_idx = min((step - self.recovery_entry_sec) // VSL_STEP_HOLD_DURATION_SEC, len(VSL_STEP_UP_LEVELS_KMH) - 1)
                if vsl_idx > self.vsl_step_index:
                    self.vsl_step_index = vsl_idx
                    self.vsl_limit_kmh = VSL_STEP_UP_LEVELS_KMH[self.vsl_step_index]
                    reset_vsl_now = True
                    print(f"[t={step}s] [DIGITAL] VMS2 speed limit: {int(self.vsl_limit_kmh)} km/h")

            for st in ("J2", "J3"):
                data = sensor_cache.get(f"A7_{st}", {})
                v_ms = data.get("speed_ms", -1.0)
                norm_veh = data.get("vehicles", 0) if (v_ms >= self.normalization_threshold_ms[st]) else 0
                update_sliding_window(self.normalization_timestamps[st], step, NORMALIZATION_WINDOW_SEC, norm_veh)

            norm_j2_j3 = (
                len(self.normalization_timestamps["J2"]) >= NORMALIZATION_VEHICLE_THRESHOLD
                and len(self.normalization_timestamps["J3"]) >= NORMALIZATION_VEHICLE_THRESHOLD
            )
            network_empty = all(st == "IDLE" for st in self.station_state.values())

            if (
                self.vsl_limit_kmh >= MAX_PASSENGER_CAR_SPEED_KMH
                and self.j2_queue_free_duration >= NO_QUEUE_FOR_NORMAL_DURATION_SEC
                and (norm_j2_j3 or network_empty)
            ):
                self.network_state = "NORMAL"
                self.j2_shockwave_timestamps.clear()
                self.normalization_timestamps["J2"].clear()
                self.normalization_timestamps["J3"].clear()
                print(f"[t={step}s] [DIGITAL] State: RECOVERY2 -> NORMAL")

        # 3. Evaluate individual VMS1 & VMS2 diversion decisions (DN1B evaluated strictly on 15s periodic ticks)
        is_incident = self.network_state in ("ACCIDENT_ACTIVE", "RECOVERY1")
        if self.strategy == "fuzzy":
            if is_periodic_15s:
                self.last_dn1b_decision = self.fuzzy_ctrl.evaluate(step, self.network_state, sensor_cache)
            vms1_on, vms2_on = self.last_dn1b_decision if is_incident else (False, False)
        elif self.strategy == "hysteresis":
            if is_periodic_15s:
                self.last_dn1b_decision = self.hyst_ctrl.evaluate(step, self.network_state, sensor_cache)
            vms1_on, vms2_on = self.last_dn1b_decision if is_incident else (False, False)
        elif self.strategy == "always_on":
            vms1_on, vms2_on = is_incident, is_incident
        elif self.strategy == "auto_reroute":
            vms1_on, vms2_on = is_incident, is_incident
        else:  # free_traffic, no_vms, waze
            vms1_on, vms2_on = False, False

        accident_detected_flag = 1 if is_incident else 0
        unix_ts = self.unix_start_time + int(step)
        current_vsl = int(self.vsl_limit_kmh)

        if is_incident:
            vms1_line1 = "INCIDENT AHEAD BETWEEN J2 AND J3"
            vms1_line2 = "DIVERT ON DN1B TO J3" if vms1_on else ""
            vms2_line1 = "INCIDENT AHEAD"
            vms2_line2 = "DIVERT ON DN1B TO J3" if vms2_on else ""
        elif self.network_state == "RECOVERY2":
            vms1_line1 = ""
            vms1_line2 = ""
            vms2_line1 = "CONGESTION AHEAD"
            vms2_line2 = ""
        else:
            vms1_line1 = ""
            vms1_line2 = ""
            vms2_line1 = ""
            vms2_line2 = ""

        vms2_line3 = f"SPEED LIMIT {current_vsl} KM/H" if current_vsl < 130 else ""

        cmd_vms1 = {
            "timestamp_sec": step,
            "timestamp_UNIX": unix_ts,
            "vms_id": "VMS1",
            "fsm_state": self.network_state,
            "accident_detected": accident_detected_flag,
            "reroute_active": bool(vms1_on),
            "text_line1": vms1_line1,
            "text_line2": vms1_line2,
        }
        cmd_vms2 = {
            "timestamp_sec": step,
            "timestamp_UNIX": unix_ts,
            "vms_id": "VMS2",
            "fsm_state": self.network_state,
            "accident_detected": accident_detected_flag,
            "reroute_active": bool(vms2_on),
            "vsl_limit_kmh": current_vsl,
            "reset_vsl_vehicles": reset_vsl_now,
            "text_line1": vms2_line1,
            "text_line2": vms2_line2,
            "text_line3": vms2_line3,
        }
        return cmd_vms1, cmd_vms2

def main() -> None:
    """Initializes the MQTT client, CSV logger, and Digital Twin event loop."""
    regime_dir = os.path.join("/app/reports", TRAFFIC_REGIME)
    os.makedirs(regime_dir, exist_ok=True)
    report_filename = "free_traffic.csv" if SCENARIO == "free_traffic" else f"accident{ACCIDENT_NUMBER}_{SCENARIO}.csv"
    logger = MqttCsvLogger(BROKER_HOST, BROKER_PORT, os.path.join(regime_dir, report_filename))
    logger.start_in_background()

    brain = DigitalTwinBrain(SCENARIO)
    sensor_cache = {}
    client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id="digital_twin_brain")

    def on_connect(c, userdata, flags, rc, properties=None):
        print(f"[DIGITAL] Connected to Mosquitto ({BROKER_HOST}:{BROKER_PORT}) | Strategy: {SCENARIO}")
        c.subscribe([(TOPIC_SENSORS_WILDCARD, 1), (TOPIC_SYNC, 1)])

    def on_message(c, userdata, message):
        payload = json.loads(message.payload.decode("utf-8"))
        if message.topic.startswith("buzau_digital_twin/sensors/"):
            sensor_id = payload["sensor_id"]
            sensor_cache[sensor_id] = payload
            return

        if message.topic == TOPIC_SYNC:
            if payload.get("event") == "SIMULATION_END":
                print(f"[DIGITAL] Simulation finished for {SCENARIO}.")
                c.publish(TOPIC_VMS1_CMD, json.dumps({"event": "SIMULATION_END"}), qos=1, retain=False)
                c.publish(TOPIC_VMS2_CMD, json.dumps({"event": "SIMULATION_END"}), qos=1, retain=False)
                logger.done_event.wait(timeout=5)
                c.publish(TOPIC_VMS1_CMD, payload="", qos=1, retain=True)
                c.publish(TOPIC_VMS2_CMD, payload="", qos=1, retain=True)
                time.sleep(0.5)
                c.disconnect()
                return

            cmd1, cmd2 = brain.evaluate_step(payload, sensor_cache)
            c.publish(TOPIC_VMS1_CMD, json.dumps(cmd1), qos=1, retain=True)
            c.publish(TOPIC_VMS2_CMD, json.dumps(cmd2), qos=1, retain=True)
            sensor_cache.clear()

    client.on_connect = on_connect
    client.on_message = on_message

    while True:
        try:
            client.connect(BROKER_HOST, BROKER_PORT, keepalive=60)
            break
        except Exception:
            time.sleep(1)

    client.loop_forever()


if __name__ == "__main__":
    main()

