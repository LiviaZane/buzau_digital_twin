import os
import sys
import json
import argparse
import paho.mqtt.client as mqtt

# Ensure project root is in sys.path so 'digital_twin' can be imported cleanly
PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if PROJECT_ROOT not in sys.path:
    sys.path.insert(0, PROJECT_ROOT)

from digital_twin.digital_twin import create_twin_state, process_telemetry

# ==============================================================================
# MQTT BROKER & TOPIC CONFIGURATION (Mosquitto)
# ==============================================================================
BROKER_HOST = os.environ.get("BROKER_HOST", "localhost")
BROKER_PORT = 1883
TOPIC_SENSORS = "traffic/sensors/dn1b"   # Incoming 15s telemetry from SUMO
TOPIC_COMMAND = "traffic/vms/command"     # Outgoing VMS commands to SUMO


def main():
    """
    Runs the Digital Twin MQTT broker listener service: subscribes to 15s sensor
    packets from SUMO, invokes digital_twin.process_telemetry(), and publishes VMS commands.
    """
    parser = argparse.ArgumentParser(description="MQTT Broker Service for Digital Twin")
    parser.add_argument("--controller", choices=["fuzzy", "threshold", "always_on"], default="fuzzy")
    parser.add_argument("--profile", choices=["default", "shockwave"], default="default")
    parser.add_argument("--auto-stop", action="store_true")
    args = parser.parse_args()

    twin_state = create_twin_state(controller_mode=args.controller, profile=args.profile)

    def on_connect(client, userdata, flags, rc, props=None):
        if rc == 0:
            client.subscribe(TOPIC_SENSORS, qos=1)
            print(f"[MQTT Service] Connected to Mosquitto ({args.controller.upper()} | profile={args.profile})")
        else:
            print(f"[MQTT Service] Connection failed with code: {rc}")

    def on_message(client, userdata, msg):
        data = json.loads(msg.payload.decode("utf-8"))
        step = data["step"]

        if data.get("status") == "FINISHED":
            print(f"[Sec {step}] FINISHED signal received from SUMO.")
            if args.auto_stop:
                client.disconnect()
            return

        cmd = process_telemetry(twin_state, data)
        client.publish(TOPIC_COMMAND, json.dumps(cmd), qos=1)
        print(
            f"[Sec {step:4d}] [{cmd['fsm_state']}] vP1={data.get('vP1')} vP2={data.get('vP2')} -> "
            f"VMS1=({cmd['vms1_active']},{cmd['vms1_enable']}) "
            f"VMS2=({cmd['vms2_active']},{cmd['vms2_enable']},{int(cmd['vms2_speed_kmh'])}km/h)"
        )

    client = mqtt.Client(callback_api_version=mqtt.CallbackAPIVersion.VERSION2, client_id="traffic_digital_twin")
    client.on_connect = on_connect
    client.on_message = on_message
    client.connect(BROKER_HOST, BROKER_PORT, 60)
    client.loop_forever()


if __name__ == "__main__":
    main()
