import os
import sys
import json
import time
import argparse
import paho.mqtt.client as mqtt

PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if PROJECT_ROOT not in sys.path:
    sys.path.insert(0, PROJECT_ROOT)

from digital_twin.digital_twin import create_twin_state, process_telemetry

BROKER_HOST = os.environ.get("BROKER_HOST", "localhost")
BROKER_PORT = 1883

# Separate MQTT topics for field sensors and individual VMS gantries
TOPIC_SENSOR_P1 = "traffic/sensors/dn1b/p1"
TOPIC_SENSOR_P2 = "traffic/sensors/dn1b/p2"
TOPIC_SENSOR_A7 = "traffic/sensors/a7/status"

TOPIC_COMMAND_VMS1 = "traffic/vms/vms1/command"
TOPIC_COMMAND_VMS2 = "traffic/vms/vms2/command"

TOPIC_SESSION = "traffic/control/session"
TOPIC_SESSION_ACK = "traffic/control/session_ack"


def main():
    """
    Runs the Digital Twin MQTT service. Subscribes to independent field sensor topics
    (DN1B P1, DN1B P2, and A7 status), synchronizes each 15-second telemetry step,
    evaluates the FSM and control strategy, and publishes separate command payloads
    to VMS1 and VMS2.
    """
    parser = argparse.ArgumentParser(description="MQTT Broker Service for Digital Twin")
    parser.add_argument(
        "--controller",
        choices=["fuzzy", "threshold", "always_on", "monitor"],
        default="fuzzy",
    )
    parser.add_argument("--auto-stop", action="store_true")
    parser.add_argument(
        "--session-mode",
        action="store_true",
        help="Persistent mode: waits for START/STOP session commands over MQTT",
    )
    args = parser.parse_args()

    state_holder = {
        "mode": args.controller,
        "loc": "N/A",
        "twin": None if args.session_mode else create_twin_state(
            controller_mode="fuzzy" if args.controller == "monitor" else args.controller
        ),
        "step_buffer": {},
    }

    def on_connect(client, userdata, flags, rc, props=None):
        """Subscribes to all sensor and session control topics upon broker connection."""
        if rc == 0:
            client.subscribe([
                (TOPIC_SENSOR_P1, 1),
                (TOPIC_SENSOR_P2, 1),
                (TOPIC_SENSOR_A7, 1),
                (TOPIC_SESSION, 1),
            ])
            if args.session_mode:
                print("\033[94m[dt_digital_twin]\033[0m Connected to Mosquitto in PERSISTENT SESSION MODE.")
            else:
                print(f"\033[94m[dt_digital_twin]\033[0m Connected to Mosquitto ({args.controller.upper()})")
        else:
            print(f"\033[94m[dt_digital_twin]\033[0m Connection failed with code: {rc}")

    def on_message(client, userdata, msg):
        """
        Handles session lifecycle events (START/STOP) and aggregates per-step sensor
        packets before triggering the Digital Twin evaluation and publishing VMS commands.
        """
        data = json.loads(msg.payload.decode("utf-8"))

        if msg.topic == TOPIC_SESSION:
            action = data.get("action")
            if action == "START":
                ctrl = data.get("controller", "fuzzy")
                loc = data.get("loc", "N/A")
                internal_mode = "fuzzy" if ctrl == "monitor" else ctrl
                state_holder["mode"] = ctrl
                state_holder["loc"] = loc
                state_holder["twin"] = create_twin_state(controller_mode=internal_mode)
                state_holder["step_buffer"].clear()
                print(f"\n\033[94m[dt_digital_twin]\033[0m [Session START] Location={loc} | Controller={ctrl.upper()}")
                client.publish(TOPIC_SESSION_ACK, json.dumps({"status": "READY", "controller": ctrl}), qos=1)
            elif action == "STOP":
                print(
                    f"\033[94m[dt_digital_twin]\033[0m [Session STOP] Completed Location={state_holder['loc']} "
                    f"| Controller={state_holder['mode'].upper()}"
                )
                state_holder["twin"] = None
                state_holder["step_buffer"].clear()
            return

        step = data["step"]
        if data.get("status") == "FINISHED":
            print(f"\033[94m[dt_digital_twin]\033[0m [Sec {step:4d}] FINISHED signal received from SUMO.")
            if args.auto_stop and not args.session_mode:
                client.disconnect()
            return

        # Buffer incoming sensor packets by simulation step until all 3 sources arrive
        buf = state_holder["step_buffer"].setdefault(step, {"step": step})
        if msg.topic == TOPIC_SENSOR_P1:
            buf["speed_P1"] = data.get("speed_P1")
            buf["_got_p1"] = True
        elif msg.topic == TOPIC_SENSOR_P2:
            buf["speed_P2"] = data.get("speed_P2")
            buf["_got_p2"] = True
        elif msg.topic == TOPIC_SENSOR_A7:
            buf.update({
                "j3_zero_flow_sec": data.get("j3_zero_flow_sec", 0),
                "j2_shockwave_sec": data.get("j2_shockwave_sec", 0),
                "j2_speed_kmh": data.get("j2_speed_kmh"),
                "j3_has_vehicle": data.get("j3_has_vehicle", False),
                "accident_active": data.get("accident_active", False),
                "accident_cleared": data.get("accident_cleared", False),
                "_got_a7": True,
            })

        if not (buf.get("_got_p1") and buf.get("_got_p2") and buf.get("_got_a7")):
            return

        telemetry_packet = state_holder["step_buffer"].pop(step)
        if state_holder["twin"] is None:
            state_holder["twin"] = create_twin_state(controller_mode=args.controller)

        result = process_telemetry(state_holder["twin"], telemetry_packet)
        vms1_cmd = result["vms1"]
        vms2_cmd = result["vms2"]

        if state_holder["mode"] == "monitor":
            vms1_cmd.update({
                "vms1_active": False,
                "activation_threshold_p1": 0,
                "text_line_1": "",
                "text_line_2": "",
            })
            vms2_cmd.update({
                "vms2_active": False,
                "activation_threshold_p2": 0,
                "vms2_speed_kmh": 130.0,
                "text_line_1": "",
                "text_line_2": "",
                "text_line_3": "",
            })

        now_ts = round(time.time(), 3)
        vms1_cmd["timestamp_unix"] = now_ts
        vms2_cmd["timestamp_unix"] = now_ts

        client.publish(TOPIC_COMMAND_VMS1, json.dumps(vms1_cmd), qos=1)
        client.publish(TOPIC_COMMAND_VMS2, json.dumps(vms2_cmd), qos=1)

    client = mqtt.Client(callback_api_version=mqtt.CallbackAPIVersion.VERSION2, client_id="traffic_digital_twin")
    client.on_connect = on_connect
    client.on_message = on_message
    client.connect(BROKER_HOST, BROKER_PORT, 60)
    client.loop_forever()


if __name__ == "__main__":
    main()
