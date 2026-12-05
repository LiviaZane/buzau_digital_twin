import os
import sys
import time
import argparse
import subprocess

PYTHON_EXE = sys.executable

CONTROLLED_SCENARIOS = {
    "fuzzy": "scenarios/accident_vms_fuzzy.py",
    "threshold": "scenarios/accident_vms_threshold.py",
    "always_on": "scenarios/accident_vms_always_on.py",
}


def run_step(cmd, env=None):
    print(f"\n>>> EXECUTING: {' '.join(cmd)}")
    subprocess.run(cmd, env=env, check=True)


def run_controlled_scenario(controller, scenario_script, env):
    mqtt_proc = subprocess.Popen(
        [PYTHON_EXE, "broker/mqtt_service.py", "--controller", controller, "--auto-stop"],
        env=env,
    )
    time.sleep(2.0)
    try:
        run_step([PYTHON_EXE, scenario_script], env=env)
    finally:
        try:
            mqtt_proc.wait(timeout=10)
        except subprocess.TimeoutExpired:
            mqtt_proc.terminate()


def run_location_suite(loc, scenario="all"):
    env = os.environ.copy()
    env["TWIN_LOC"] = loc
    print(f"\n{'='*70}\nRUNNING INCIDENT SUITE FOR LOCATION: {loc} (scenario={scenario})\n{'='*70}")

    if scenario in ("all", "no_vms"):
        run_step([PYTHON_EXE, "scenarios/accident_no_vms.py"], env=env)
    if scenario in ("all", "auto_reroute"):
        run_step([PYTHON_EXE, "scenarios/accident_auto_reroute.py"], env=env)

    for controller, script in CONTROLLED_SCENARIOS.items():
        if scenario in ("all", controller):
            run_controlled_scenario(controller, script, env)


def main():
    parser = argparse.ArgumentParser(description="Digital Twin Experiment Runner")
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
        help="Select specific scenario for J2/J3: all (default), no_vms, auto_reroute, fuzzy, threshold, or always_on",
    )
    args = parser.parse_args()

    if args.case == "free" or (args.case in ("all", "J2", "J3") and args.scenario == "all"):
        run_step([PYTHON_EXE, "scenarios/free_traffic.py"])

    if args.case in ("all", "J2"):
        run_location_suite("J2", args.scenario)

    if args.case in ("all", "J3"):
        run_location_suite("J3", args.scenario)

    print("\n>>> GENERATING SUMMARY CSVs & CHARTS...")
    run_step([PYTHON_EXE, "evaluation/plot_charts.py"])
    print("\n>>> ALL TASKS COMPLETED! Check the 'reports/' directory.")


if __name__ == "__main__":
    main()
