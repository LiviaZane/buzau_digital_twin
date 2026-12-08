import os
import sys
import time
import json
import argparse
import subprocess
import paho.mqtt.client as mqtt

PYTHON_EXE = sys.executable

BROKER_HOST = os.environ.get("BROKER_HOST", "localhost")
BROKER_PORT = 1883
TOPIC_SESSION = "traffic/control/session"

ALL_SCENARIOS = [
    ("no_vms", "monitor", "scenarios/accident_no_vms.py"),
    ("auto_reroute", "monitor", "scenarios/accident_auto_reroute.py"),
    ("fuzzy", "fuzzy", "scenarios/accident_vms_fuzzy.py"),
    ("threshold", "threshold", "scenarios/accident_vms_threshold.py"),
    ("always_on", "always_on", "scenarios/accident_vms_always_on.py"),
]


def send_session_stop():
    """Sends an MQTT session STOP command to reset the Digital Twin state between scenarios."""
    try:
        client = mqtt.Client(
            callback_api_version=mqtt.CallbackAPIVersion.VERSION2,
            client_id="runner_session_reset",
        )
        client.connect(BROKER_HOST, BROKER_PORT, 30)
        client.loop_start()
        info = client.publish(TOPIC_SESSION, json.dumps({"action": "STOP"}), qos=1)
        info.wait_for_publish(timeout=2.0)
        client.loop_stop()
        client.disconnect()
    except Exception as exc:
        print(f"\033[92m\033[92m[dt_physical_twin]\033[0m\033[0m Warning: could not send session STOP: {exc}")


def run_step(cmd, env=None, reset_session=False):
    """Executes a single simulation or analytics subprocess and optionally resets the MQTT session."""
    print(f"\n\033[92m\033[92m[dt_physical_twin]\033[0m\033[0m Executing: {' '.join(cmd)}")
    try:
        subprocess.run(cmd, env=env, check=True)
    finally:
        if reset_session:
            send_session_stop()


def main():
    """Parses CLI arguments and sequentially runs the selected SUMO/MQTT experiments and analytics."""
    parser = argparse.ArgumentParser(
        description="Digital Twin Sequential Experiment Runner (3-Container Architecture)"
    )
    parser.add_argument(
        "--case",
        choices=["all", "J2", "J3", "free"],
        default="all",
        help="Select experiment suite: all (default), J2, J3, or free",
    )
    parser.add_argument(
        "--scenario",
        choices=["all", "no_vms", "auto_reroute", "fuzzy", "threshold", "always_on"],
        default="all",
        help="Select specific scenario for J2/J3",
    )
    parser.add_argument(
        "--no-plots",
        action="store_true",
        help="Skip generating summary CSVs and charts at the end",
    )
    args = parser.parse_args()

    t_start = time.time()

    # Run the free-traffic baseline once when running --case free or a full location suite
    if args.case == "free" or (args.case in ("all", "J2", "J3") and args.scenario == "all"):
        env = os.environ.copy()
        env["TWIN_LOC"] = "FREE"
        env["TWIN_CONTROLLER"] = "monitor"
        run_step([PYTHON_EXE, "scenarios/free_traffic.py"], env=env, reset_session=True)

    # Run incident scenarios sequentially over MQTT with the dt_digital_twin container
    locations = (
        ["J2", "J3"]
        if args.case == "all"
        else ([args.case] if args.case in ("J2", "J3") else [])
    )
    for loc in locations:
        print(f"\n\033[92m[dt_physical_twin]\033[0m --- Running 3-Container MQTT Suite for Location: {loc} ---")
        for sc_name, controller, script in ALL_SCENARIOS:
            if args.scenario in ("all", sc_name):
                env = os.environ.copy()
                env["TWIN_LOC"] = loc
                env["TWIN_CONTROLLER"] = controller
                run_step([PYTHON_EXE, script], env=env, reset_session=True)

    # Generate consolidated summary CSVs and 300-DPI PNG figures
    if not args.no_plots:
        print("\n\033[92m[dt_physical_twin]\033[0m Generating summary CSVs and charts...")
        run_step([PYTHON_EXE, "evaluation/plot_charts.py"])

    elapsed = (time.time() - t_start) / 60.0
    print(f"\n\033[92m[dt_physical_twin]\033[0m All tasks completed in {elapsed:.1f} minutes. Check 'reports/'.")


if __name__ == "__main__":
    main()
