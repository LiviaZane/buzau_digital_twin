# Buzău – Mizil Corridor Digital Twin (A7 / DN1B)

A closed-loop **Traffic Digital Twin** framework built with **Eclipse SUMO**, **Eclipse Mosquitto (MQTT)**, and an **Auto-Calibrated Mamdani Fuzzy Logic Controller** (`scikit-fuzzy`) for incident management and Variable Message Sign (VMS) diversion control along the A7 Motorway and DN1B National Road corridor (Mizil – Buzău, Romania).

---

## System Architecture

* **Physical Twin (`physical_twin/` & `scenarios/`):** Runs the microscopic traffic simulation in Eclipse SUMO (using high-speed C++ `libsumo` in headless mode), polls induction-loop detectors every 1s, samples Macroscopic Fundamental Diagram (MFD) metrics every 60s, and publishes aggregated telemetry every 15s via MQTT.
* **MQTT Broker (`mosquitto`):** Decouples the physical simulation from the control logic over topics `traffic/sensors/dn1b` and `traffic/vms/command` (QoS 1).
* **Digital Twin & Controller (`broker/mqtt_service.py` & `digital_twin/`):** Evaluates incoming telemetry through a 3-state Finite State Machine (`NORMAL` → `INCIDENT_ACTIVE` → `RECOVERY_STAGE`), auto-calibrates DN1B congestion thresholds from pre-incident flow at Midpoint 1 (`P1`), and computes VMS diversion and stepped speed-limit decisions (`Fuzzy`, `Threshold`, or `Always On`).
* **Evaluation & Analytics (`evaluation/plot_charts.py`):** Aggregates scenario KPIs and generates comparative summary tables (`master_summary_*.csv`) and high-resolution charts (`*.png`), including MFD congestion hysteresis loops.

---

## Project Structure

```text
buzau_digital_twin/
├── broker/
│   └── mqtt_service.py              # MQTT listener bridging SUMO and Digital Twin
├── digital_twin/
│   ├── digital_twin.py              # 3-State FSM & dynamic baseline auto-calibration
│   └── fuzzy_controller.py          # Mamdani FIS & benchmark control strategies
├── evaluation/
│   └── plot_charts.py               # KPI aggregation, MFD hysteresis & PNG chart generation
├── physical_twin/
│   └── physical_twin.py             # SUMO/libsumo engine wrapper, accident & VMS actuation
├── scenarios/
│   ├── free_traffic.py              # Unperturbed baseline (no incident)
│   ├── accident_no_vms.py           # Incident without VMS intervention
│   ├── accident_auto_reroute.py     # Self-interested GPS/Waze official-route benchmark
│   ├── accident_vms_fuzzy.py        # Proposed closed-loop Mamdani Fuzzy VMS controller
│   ├── accident_vms_threshold.py    # Adaptive hysteresis threshold benchmark
│   └── accident_vms_always_on.py    # Static open-loop diversion benchmark
├── sumo_network/
│   ├── buzau_mizil.net.xml          # Real-world A7 / DN1B / DN2 road network (UTM Zone 35N)
│   ├── routes.rou.xml               # Vehicle types, corridor routes & demand flows
│   ├── MEDIUM_routes.rou.xml        # Alternative medium-demand traffic profile
│   ├── sensors.add.xml              # Induction-loop detectors (A7 J1–J3 & DN1B P1–P2)
│   ├── vms.add.xml                  # Lane-area detectors for VMS portals (VMS_J1 & VMS_J2)
│   └── simulation.sumocfg           # Main Eclipse SUMO simulation configuration
├── bat_files/                       # Native Windows batch execution scripts
├── reports/
│   └── .gitkeep                     # Output directory for generated CSVs and PNG charts
├── .dockerignore
├── .gitignore
├── Dockerfile
├── docker-compose.yml
├── mosquitto.conf
├── run_all_scenarios.py             # Cross-platform experiment suite orchestrator
└── requirements.txt
```

---

## Quick Start with Docker (Recommended)

### Prerequisites
* [Docker Desktop](https://docker.com) (Windows / macOS) or Docker Engine + Docker Compose (Linux).

### 1. Run All 11 Scenarios & Generate Reports
From the `buzau_digital_twin/` directory, run:

```bash
docker compose up --build --abort-on-container-exit
```

All generated `.csv` summaries and `.png` charts will appear automatically in your local `./reports/` folder.

To clean up containers afterward:
```bash
docker compose down
```

### 2. Run a Specific Case or Single Scenario
You can filter by incident location (`--case J2`, `J3`, `free`, or `all`) and/or control strategy (`--scenario fuzzy`, `threshold`, `always_on`, `no_vms`, `auto_reroute`, or `all`):

```bash
# Run all scenarios for Case B (J2 Shockwave) only
docker compose run --rm digital_twin_sim python3 run_all_scenarios.py --case J2

# Run all scenarios for Case A (J3 Zero-Flow) only
docker compose run --rm digital_twin_sim python3 run_all_scenarios.py --case J3

# Run ONLY the Fuzzy controller for J2
docker compose run --rm digital_twin_sim python3 run_all_scenarios.py --case J2 --scenario fuzzy

# Run ONLY the Free Traffic baseline
docker compose run --rm digital_twin_sim python3 run_all_scenarios.py --case free
```

---

## Native Execution on Windows

If you prefer running natively on Windows (e.g., for visual inspection with `sumo-gui`):
1. Install **Eclipse SUMO** and ensure `SUMO_HOME` is set in your Environment Variables.
2. Install **Eclipse Mosquitto** and ensure the broker service is running on `localhost:1883`.
3. Install Python dependencies:
   ```cmd
   pip install -r requirements.txt
   ```
4. Double-click any script in `bat_files/` (e.g., `run_all_J2.bat` or `run_all_J3.bat`), or run `python run_all_scenarios.py --case J2 --scenario fuzzy`.

---

## Generated Outputs (`reports/`)

After execution completes, `reports/` contains:
* `master_summary_J2.csv` & `master_summary_J3.csv` — Consolidated KPIs (speed, travel time, delay, congestion %, CO₂, fuel, sensor counts).
* `corridor_comparison_A7_DN1B_*.png` — Multi-metric comparison across A7 and DN1B.
* `dn1b_sensors_P1_P2_*.png` — Mean speed and vehicle volume at DN1B midpoint sensors (`P1` & `P2`).
* `corridor_network_resilience_*.png` — System-wide delay (veh·hours) and weighted corridor speed.
* `mfd_hysteresis_*.png` — Macroscopic Fundamental Diagram trajectories and congestion hysteresis loop areas.
