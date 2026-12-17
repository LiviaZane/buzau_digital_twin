import os
import csv
import json
import threading
import paho.mqtt.client as mqtt

# CSV COLUMN HEADERS (60S CORRIDOR METRICS & VMS EVENT LOGS)
METRICS_CSV_COLUMNS = [
    "timestamp_sec",
    "physical_accident",
    "accident_detected",
    "fsm_state",
    "A7_J2_speed_SN",
    "A7_J2_flow_SN",
    "A7_J3_speed_SN",
    "A7_J3_flow_SN",
    "DN1B_P1_flow_SN",
    "DN1B_P2_flow_SN",
    "DN1B_mean_speed_SN",
    "DN1B_mean_speed_NS",
    "rerouted_vehicles_cumulative",
    "mean_travel_time_A7_SN",
    "mean_travel_time_DN1B_SN",
    "total_time_loss_SN",
    "last_exit_A7_only_SN",
    "last_exit_DN1B_only_SN",
    "last_exit_rerouted_SN",
    "total_CO2_kg",
    "total_fuel_liters",
    "active_vehicles_network",
    "mean_network_flow_vehh",
    "mean_travel_time_rerouted_SN",
    "last_exit_DN1B_NS",
    "mean_speed_A7_demand_kmh",
    "mean_speed_DN1B_local_kmh",
    "mean_travel_time_A7_demand_sec",
    "mean_travel_time_DN1B_local_sec",
    "mean_time_loss_A7_demand_sec",
    "mean_time_loss_DN1B_local_sec",
    "diverted_traffic_pct",
    "fuel_A7_demand_liters",
    "fuel_DN1B_local_liters",
    "pollutants_A7_demand_kg",
    "pollutants_DN1B_local_kg",
    "mean_network_speed_kmh",
]

VMS_EVENTS_CSV_COLUMNS = [
    "timestamp_sec",
    "timestamp_UNIX",
    "fsm_state",
    "vms1_reroute",
    "vms2_reroute",
    "vsl_limit_kmh",
]

TOPIC_VMS_WILDCARD = "buzau_digital_twin/vms/+/command"
TOPIC_METRICS_60S = "buzau_digital_twin/system/metrics_60s"


class MqttCsvLogger:
    """
    Subscribes to MQTT telemetry and VMS command topics in a background thread,
    writing:
      1. Periodic 60-second corridor & MFD metrics to `<scenario>.csv`.
      2. State-change events for VMS1/VMS2 rerouting and VSL limits to `<scenario>_vms_events.csv`.
    """

    def __init__(self, broker_host: str, broker_port: int, output_csv_path: str):
        self.broker_host = broker_host
        self.broker_port = broker_port
        self.output_csv_path = output_csv_path
        self.events_csv_path = output_csv_path.replace(".csv", "_vms_events.csv")

        os.makedirs(os.path.dirname(output_csv_path), exist_ok=True)
        self.rows = []
        self.vms_events = []

        self.current_fsm_state = "IDLE"
        self.current_accident_detected = 0
        self.vms1_reroute_active = False
        self.vms2_reroute_active = False
        self.current_vsl_kmh = 130
        self.last_logged_signature = None

        self.done_event = threading.Event()
        self.client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id="csv_report_logger")
        self.client.on_connect = self._on_connect
        self.client.on_message = self._on_message
    def _on_connect(self, client, userdata, flags, rc, properties=None):
        client.subscribe([(TOPIC_VMS_WILDCARD, 1), (TOPIC_METRICS_60S, 1)])

    def _on_message(self, client, userdata, message):
        if not message.payload:
            return
        payload = json.loads(message.payload.decode("utf-8"))

        if message.topic.startswith("buzau_digital_twin/vms/"):
            if payload.get("event") == "SIMULATION_END":
                return

            vms_id = payload.get("vms_id")
            self.current_fsm_state = payload.get("fsm_state", self.current_fsm_state)
            self.current_accident_detected = payload.get("accident_detected", self.current_accident_detected)

            if vms_id == "VMS1":
                self.vms1_reroute_active = bool(payload.get("reroute_active", False))
            elif vms_id == "VMS2":
                self.vms2_reroute_active = bool(payload.get("reroute_active", False))
                self.current_vsl_kmh = int(payload.get("vsl_limit_kmh", self.current_vsl_kmh))

            # Log a VMS event row only when FSM state, rerouting flags, or VSL limit changes
            signature = (
                self.current_fsm_state,
                self.vms1_reroute_active,
                self.vms2_reroute_active,
                self.current_vsl_kmh,
            )
            if signature != self.last_logged_signature:
                self.last_logged_signature = signature
                self.vms_events.append({
                    "timestamp_sec": payload.get("timestamp_sec", 0),
                    "timestamp_UNIX": payload.get("timestamp_UNIX", 0),
                    "fsm_state": self.current_fsm_state,
                    "vms1_reroute": "ON" if self.vms1_reroute_active else "OFF",
                    "vms2_reroute": "ON" if self.vms2_reroute_active else "OFF",
                    "vsl_limit_kmh": self.current_vsl_kmh,
                })

        elif message.topic == TOPIC_METRICS_60S:
            if payload.get("event") == "SIMULATION_END":
                self._flush_to_disk()
                self.done_event.set()
                client.disconnect()
                return

            payload["accident_detected"] = self.current_accident_detected
            payload["fsm_state"] = self.current_fsm_state
            self.rows.append({col: payload.get(col, "") for col in METRICS_CSV_COLUMNS})

    def _flush_to_disk(self) -> None:
        """Writes all buffered 60s metric rows and VMS state-transition events to CSV files."""
        with open(self.output_csv_path, "w", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=METRICS_CSV_COLUMNS)
            writer.writeheader()
            writer.writerows(self.rows)

        with open(self.events_csv_path, "w", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=VMS_EVENTS_CSV_COLUMNS)
            writer.writeheader()
            writer.writerows(self.vms_events)

        print(f"[CSV] Report saved: {self.output_csv_path} ({len(self.rows)} rows, {len(self.vms_events)} VMS events)")

    def start_in_background(self) -> None:
        """Connects to the MQTT broker and starts the non-blocking network listener thread."""
        self.client.connect(self.broker_host, self.broker_port, keepalive=60)
        self.client.loop_start()

