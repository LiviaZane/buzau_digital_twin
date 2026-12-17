import os
import json
import time
import subprocess
from concurrent.futures import ThreadPoolExecutor, as_completed

# PARALLEL BATCH ORCHESTRATOR CONFIGURATION
REGIMES = ["low", "moderate", "peak"]           # Traffic demand regimes execution order
SCENARIOS = [                                   # Exact scenario order per regime
    "no_vms",
    "auto_reroute",
    "always_on",
    "waze",
    "hysteresis",
    "fuzzy",
]
ACCIDENTS = [1, 2]                              # Physical incident scenarios (1 = near A7_J2, 2 = near A7_J3)

COMPOSE_FILE = "/project/docker-compose.yml"    # Path to the Docker Compose file mounted inside the orchestrator container


def detect_host_path() -> str:
    """
    Inspects the running orchestrator container to resolve the absolute host path
    mapped to `/project`. Required for sibling Docker-out-of-Docker volume mounts.
    """
    container_id = os.environ.get("HOSTNAME", "")
    if not container_id:
        return "."
    try:
        result = subprocess.run(
            ["docker", "inspect", container_id],
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
            text=True,
            check=True,
        )
        info = json.loads(result.stdout)[0]
        for mount in info.get("Mounts", []):
            if mount.get("Destination") == "/project":
                return mount.get("Source", ".")
    except Exception:
        pass
    return "."


def build_regime_run_list() -> list[tuple[str, int]]:
    """Constructs the ordered list of 13 simulation pairs for one regime: (scenario_name, accident_number)."""
    runs = [("free_traffic", 1)]
    for acc_num in ACCIDENTS:
        for scenario in SCENARIOS:
            runs.append((scenario, acc_num))
    return runs


def run_single_docker_stack(regime: str, scenario: str, accident_num: int, host_dir: str) -> None:
    """
    Spins up an isolated 3-container Docker Compose stack (broker + digital_twin + physical_twin)
    for one scenario and traffic regime, waits for completion, and tears down the stack cleanly.
    """
    project_name = f"dt_{regime}_free" if scenario == "free_traffic" else f"dt_{regime}_acc{accident_num}_{scenario}"
    env = os.environ.copy()
    env["SCENARIO"] = scenario
    env["ACCIDENT_NUM"] = str(accident_num)
    env["TRAFFIC_REGIME"] = regime
    env["HOST_PROJECT_DIR"] = host_dir

    t0 = time.time()
    print(f"[START] {project_name} (Regime={regime.upper()} | Scenario={scenario} | Acc={accident_num})")

    cmd_up = [
        "docker", "compose", "-f", COMPOSE_FILE,
        "-p", project_name,
        "up", "--abort-on-container-exit", "--quiet-pull",
    ]
    cmd_down = [
        "docker", "compose", "-f", COMPOSE_FILE,
        "-p", project_name,
        "down", "--remove-orphans",
    ]

    try:
        result = subprocess.run(cmd_up, env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        duration_min = (time.time() - t0) / 60.0
        if result.returncode == 0:
            print(f"[DONE]  {project_name} completed successfully in {duration_min:.1f} min.")
        else:
            print(f"[ERROR] {project_name} (code {result.returncode}) after {duration_min:.1f} min:\n{result.stdout[-800:]}")
    finally:
        subprocess.run(cmd_down, env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def main() -> None:
    """Builds container images, executes all 39 simulations across 3 regimes in parallel, and generates plots."""
    host_dir = detect_host_path()
    num_threads = os.cpu_count() or 4
    max_parallel = max(1, num_threads // 2)
    regime_runs = build_regime_run_list()
    total_sims = len(REGIMES) * len(regime_runs)

    env_base = os.environ.copy()
    env_base["HOST_PROJECT_DIR"] = host_dir

    print(f" Host directory detected: {host_dir}")
    print(f" CPU detected: {num_threads} threads -> Running in parallel: {max_parallel} stacks")
    print(f" Total simulations to execute: {total_sims} ({len(regime_runs)} per regime across {REGIMES})")

    print("[BUILD] Verifying and building Docker images...")
    subprocess.run(["docker", "compose", "-f", COMPOSE_FILE, "build"], env=env_base, check=True)

    t_start_total = time.time()

    for regime in REGIMES:
        t_reg = time.time()
        print(f"\n [REGIME: {regime.upper()}] Launching {len(regime_runs)} simulations in parallel...")

        with ThreadPoolExecutor(max_workers=max_parallel) as executor:
            futures = [
                executor.submit(run_single_docker_stack, regime, sc, acc, host_dir)
                for sc, acc in regime_runs
            ]
            for future in as_completed(futures):
                future.result()

        reg_min = (time.time() - t_reg) / 60.0
        print(f"\n[REGIME DONE] All {len(regime_runs)} simulations for '{regime.upper()}' finished in {reg_min:.1f} min!")

        print(f"[PLOTS] Generating comparative diagrams in reports/{regime}/figures/ ...")
        env_plot = env_base.copy()
        env_plot["TRAFFIC_REGIME"] = regime
        subprocess.run(
            [
                "docker", "compose", "-f", COMPOSE_FILE,
                "run", "--rm", "--no-deps", "-e", f"TRAFFIC_REGIME={regime}",
                "digital_twin", "python3", "/app/evaluation/generate_plots.py",
            ],
            env=env_plot,
            check=True,
        )

    total_duration_min = (time.time() - t_start_total) / 60.0
    print(f"\n[COMPLETE] All {total_sims} simulations and plots finished in {total_duration_min:.1f} minutes!")


if __name__ == "__main__":
    main()

