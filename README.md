# Buzău Digital Twin — Intelligent Traffic Management System (ITS) on the A7 – DN1B Corridor

This project implements a fully containerized **Hardware-in-the-Loop (HIL) / Digital Twin** architecture (Docker + MQTT) for managing road incidents on the **A7 Motorway – DN1B corridor (Buzău – Mizil area)**.

The system completely decouples the **simulated physical infrastructure** (SUMO) from the **virtual decision-making brain** (Finite State Machine + Mamdani Fuzzy / Hysteresis Controller), communicating exclusively via **MQTT messaging (Eclipse Mosquitto)** and running **100% portably** on both **Linux** and **Windows**, without requiring a local installation of Python or SUMO.

---

## 1. System Architecture and Application Logic

The architecture is divided into **3 isolated containers** per run, orchestrated via Docker Compose:

```text
┌─────────────────────────────┐         MQTT (QoS 1)         ┌─────────────────────────────┐
│       PHYSICAL TWIN         │ ───────────────────────────► │        DIGITAL TWIN         │
│   (Physical World - SUMO)   │  sensors/{ID}/telemetry      │   (Virtual ITS Brain)       │
│                             │  system/sync                 │                             │
│ • Traffic simulation (Δt=1s)│  system/metrics_60s          │ • Finite State Machine (FSM)│
│ • Inductive loops A7 & DN1B │                              │ • Mamdani Fuzzy Controller  │
│ • Physical signs VMS1, VMS2 │ ◄─────────────────────────── │ • Hysteresis Controller     │
│ • Accident scenario inject  │  vms/VMS1/command (Retain)   │ • CSV/Plots Evaluation Mod. │
└─────────────────────────────┘  vms/VMS2/command (Retain)   └─────────────────────────────┘
               │                                                            │
               └───────────────────────► ┌────────┐ ◄───────────────────────┘
                                         │ BROKER │
                                         │Mosquito│
                                         └────────┘
```

### Communication and Synchronization Flow
1. **1-Second Data Acquisition (`physical_twin`):** The SUMO simulator advances at a `1s` step and collects data from inductive loops on the **A7** motorway (`A7_J1`, `A7_J2`, `A7_J3`) and the **DN1B** alternate route (`DN1B_P1`, `DN1B_P2`), along with pollutant emissions (`CO2`, `CO`, `NOx`, `HC`, `PMx`) and fuel consumption.
2. **Hybrid MQTT Transmission:**
   * **DN1B (`P1`, `P2`):** Transmits aggregated telemetry strictly periodically every **15 seconds**.
   * **A7 (`J1`, `J2`, `J3`):** Transmits periodically every **15 seconds**, but switches to **immediate transmission (`EVENT_A7`)** upon the onset of a shockwave at `J2` or when the queue resumes moving past `VMS2`.
3. **Finite State Machine — FSM (`digital_twin`):**
   * `IDLE` → `NORMAL`: Triggered once free-flowing traffic (`>= 65 km/h`) is confirmed on A7 (`J1`). Performs online self-calibration of free-flow speed thresholds for both A7 and DN1B (`P1`, `P2`).
     *Action:* Both `VMS1` and `VMS2` remain **OFF** (no rerouting); `VSL = 130 km/h`.
   * `NORMAL` → `ACCIDENT_ACTIVE`: Triggered when active demand is present at `J1` (`NORMAL_TRAFFIC`) and either:
     1. A **shockwave (`>= 20` slow vehicles `<= 15 km/h`)** or **stationary queue spillback (`occupancy >= 80%`)** is detected at `A7_J2` (guarded by downstream flow restriction `station_state["J3"] != "NORMAL_TRAFFIC"` to prevent false alarms), or
     2. **Sustained zero traffic (`180s`)** is detected at `A7_J3` after free-flowing passage.
     *Action:* **Rerouting is active on both `VMS1` and `VMS2`** (modulated by the active strategy) and VSL limits progressively step down (`90 → 60 → 30 km/h` at `60s` hold intervals).
   * `ACCIDENT_ACTIVE` → `RECOVERY1`: Triggered immediately when the head of the stationary queue begins accelerating past the cleared blockage, or as a fallback when all upstream stations drain (`IDLE`) and no queued vehicles remain downstream of `VMS2`.
     *Action:* Keeps **rerouting active on both `VMS1` and `VMS2`** (modulated by the active strategy) until sensor-confirmed clearance in `RECOVERY2`.
   * `RECOVERY1` → `RECOVERY2`: Triggered once normal traffic flow is confirmed across the affected stations — specifically when free-flowing traffic resumes over **`A7_J3`** (`>= 30` vehicles `>= 65 km/h` within `180s` after a `180s` zero-flow blockage) **or** when normal traffic resumes and the queue dissipates over **`A7_J2`** (`>= 10` free-flowing vehicles and `occupancy <= 50%` sustained for `60s`).
     *Action:* **Turns both `VMS1` and `VMS2` OFF (all rerouting stops completely)** and begins stepping VSL limits back up (`60 → 90 → 130 km/h` at `60s` hold intervals).
   * `RECOVERY2` → `NORMAL`: Triggered once `VSL` reaches `130 km/h`, `A7_J2` remains queue-free for `180s`, and both `A7_J2` and `A7_J3` confirm sustained normalized speeds (`>= 15` vehicles within `180s` at `>= 50%` of calibrated pre-incident free-flow speed).
     *Action:* No rerouting (`VMS1 = OFF`, `VMS2 = OFF`); restores normal highway monitoring with nominal speed limit (**`VSL = 130 km/h`**).
   * `NORMAL` → `IDLE`: Triggered once all inductive loop stations on A7 (`A7_J1`, `A7_J2`, `A7_J3`) remain inactive for `300s`, indicating that all vehicles have cleared the monitored highway sensors.
     *Action:* None (`VMS1 = OFF`, `VMS2 = OFF`, `VSL = 130 km/h`); the system waits in standby until the last remaining vehicles exit the network and the simulation terminates.
4. **Evaluated Control Strategies & Traffic Regimes:**
   * **Traffic Regimes (`TRAFFIC_REGIME`):** Three demand profiles (`low`, `moderate`, `peak`) automatically loaded from `routes_low.rou.xml`, `routes_moderate.rou.xml`, and `routes_peak.rou.xml`.
   * `free_traffic`: Baseline traffic without an accident.
   * `no_vms`: Incident without variable message signs or diversion.
   * `auto_reroute`: Unmodulated diversion active throughout `ACCIDENT_ACTIVE` and `RECOVERY1` (`VMS1` & `VMS2`), according to `DIVERSION_RATE_VMS`, **without VSL** and without adaptive feedback from DN1B.
   * `always_on`: Unmodulated diversion active throughout `ACCIDENT_ACTIVE` and `RECOVERY1` (`VMS1` & `VMS2`), according to `DIVERSION_RATE_VMS`, **with Variable Speed Limits (VSL)** on A7, without adaptive feedback from DN1B.
   * `waze`: Decentralized User Equilibrium navigation evaluated every `60s` during active incidents, rerouting passenger cars from A7 onto the official `J1_J3` or `J2_J3` DN1B diversion corridors whenever instantaneous travel time is lower than staying on A7 (without VSL or DN1B congestion protection).
   * `hysteresis`: Adaptive diversion (with `DIVERSION_RATE_VMS` + VSL) on `VMS1` and `VMS2` during `ACCIDENT_ACTIVE` and `RECOVERY1`, using dual speed thresholds (`v_crit * 1.30` / `1.70`) and occupancy hysteresis on DN1B.
   * `fuzzy`: **Mamdani Fuzzy** controller (`scikit-fuzzy`, 12 rules based on current speed and speed variation on DN1B) with adaptive diversion (with `DIVERSION_RATE_VMS` + VSL) on `VMS1` and `VMS2` during `ACCIDENT_ACTIVE` and `RECOVERY1`.
---

## 2. Project File Structure

```text
buzau_digital_twin/
│
├── broker/                           # Container 1: Eclipse Mosquitto MQTT Server
│   ├── mosquitto.conf                # Listener 1883 configuration, without persistence
│   └── Dockerfile
│
├── physical_twin/                    # Container 2: Simulated physical infrastructure (SUMO)
│   ├── sumo_network/                 # A7 - DN1B road network, routes, sensors, and VMS
│   │   ├── simulation.sumocfg
│   │   ├── buzau_mizil.net.xml
│   │   ├── routes.rou.xml            # Active route file populated per TRAFFIC_REGIME
│   │   ├── routes_low.rou.xml        # Low traffic demand profile
│   │   ├── routes_moderate.rou.xml   # Moderate traffic demand profile
│   │   ├── routes_peak.rou.xml       # Peak traffic demand profile
│   │   ├── sensors.add.xml
│   │   └── vms.add.xml
│   ├── physical_twin.py              # SUMO engine + MQTT transmission + VMS/VSL command execution
│   ├── requirements.txt
│   └── Dockerfile
│
├── digital_twin/                     # Container 3: Virtual ITS Brain
│   ├── digital_twin.py               # Finite State Machine (FSM) + MQTT client
│   ├── fuzzy_controller.py           # Mamdani Fuzzy Logic (scikit-fuzzy)
│   ├── hysteresis_controller.py      # Hysteresis logic on DN1B
│   ├── requirements.txt
│   └── Dockerfile
│
├── orchestrator/                     # Utility container for parallel batch execution
│   └── Dockerfile
│
├── evaluation/                       # Reporting and visualization module
│   ├── generate_csv.py               # MQTT Logger -> CSV files (60s) + VMS switching log
│   └── generate_plots.py             # Automatic generation of the 16 PNG plots per regime
│
├── accident_samples/                 # Accident scenario parameters (time, location, diversion rate)
│   ├── accident_time
│   ├── accident1_location
│   └── accident2_location
│
├── reports/                          # Local directory where results are automatically saved
│   ├── low/                          # Low traffic regime CSVs & figures/
│   ├── moderate/                     # Moderate traffic regime CSVs & figures/
│   └── peak/                         # Peak traffic regime CSVs & figures/
│
├── .env                              # Active configuration for single-scenario execution
├── docker-compose.yml                # Definition of services and isolated network
├── run_all_scenarios.py              # Parallel orchestrator (runs all 39 scenarios on nr_threads / 2)
├── run_on_linux.sh                   # Quick launcher Linux (all 39 scenarios + plots)
├── run_on_windows.bat                # Quick launcher Windows (all 39 scenarios + plots)
├── run_single_on_linux.sh            # Quick launcher Linux (single scenario from .env)
├── run_single_on_windows.bat         # Quick launcher Windows (single scenario from .env)
└── README.md                         # Project documentation and user guide
```

---

## 3. Prerequisites

The only requirement on the host system (Windows or Linux) is **Docker** (with **Docker Compose v2**):
* **Windows:** [Docker Desktop for Windows](https://docker.com) (started before running).
* **Linux:** Docker Engine + `docker-compose-plugin`.

*Local installation of Python, SUMO, or scientific libraries is not required.*

---

## 4. Cloning from GitHub

Open a terminal (Bash on Linux or PowerShell/CMD on Windows) and run:

```bash
git clone https://github.com/LiviaZane/buzau_digital_twin.git
cd buzau_digital_twin
```
---

## 5. Execution Commands

### A. Full Execution of All Scenarios Across All 3 Traffic Regimes in Parallel + Plot Generation
The orchestrator automatically detects the number of CPU threads (`nr_threads / 2`), starts isolated stacks of 3 containers in parallel across all **39 simulations** (`low` → `moderate` → `peak`, 13 runs per regime: `free_traffic`, `no_vms`, `auto_reroute`, `always_on`, `waze`, `hysteresis`, `fuzzy` for Accident 1 and Accident 2), and generates all CSV reports and 16 PNG diagrams inside `reports/<regime>/figures/` after each regime completes.

* **On Linux (foreground):**
  ```bash
  ./run_on_linux.sh
  ```
* **On Linux (background / unattended — survives terminal closure):**
  ```bash
  nohup ./run_on_linux.sh > tests.log 2>&1 &
  tail -f tests.log
  ```
  *(Press `Ctrl+C` at any time to stop watching `tests.log`; simulations continue running safely in the background.)*

* **On Windows:**
  **Double-click** the **`run_on_windows.bat`** file or run in terminal:
  ```bat
  run_on_windows.bat
  ```

### B. Running a Single Scenario (configured in `.env`)
To quickly test a single strategy and traffic regime, create/edit the `.env` file in the project root:

```env
SCENARIO=fuzzy
ACCIDENT_NUM=1
TRAFFIC_REGIME=low
```
*(Possible values for `SCENARIO`: `free_traffic`, `no_vms`, `auto_reroute`, `always_on`, `waze`, `hysteresis`, `fuzzy`. For `ACCIDENT_NUM`: `1` or `2`. For `TRAFFIC_REGIME`: `low`, `moderate`, or `peak`.)*

* **On Linux:**
  ```bash
  ./run_single_on_linux.sh
  ```
* **On Windows:**
  **Double-click** the **`run_single_on_windows.bat`** file or run in terminal:
  ```bat
  run_single_on_windows.bat
  ```

### C. Regenerating Only the Plots (without re-running simulations)
If you customize labels, colors, or layouts in `evaluation/generate_plots.py` and want to rebuild all 16 PNG diagrams for a specific traffic regime (`low`, `moderate`, or `peak`) in a few seconds using existing CSV logs:

* **On Linux:**
  ```bash
  docker compose run --rm --no-deps -e TRAFFIC_REGIME=low digital_twin python3 /app/evaluation/generate_plots.py
  ```
* **On Windows:**
  ```bat
  docker compose run --rm --no-deps -e TRAFFIC_REGIME=low digital_twin python3 /app/evaluation/generate_plots.py
  ```
  *(Replace `low` with `moderate` or `peak` as needed.)*

---

## 6. Generated Results (`reports/<regime>/`)

At the end of execution, inside each regime subfolder (**`reports/low/`**, **`reports/moderate/`**, **`reports/peak/`**) you will find:
* **`*.csv`:** Data aggregated at 60 seconds (speeds and flows on A7/DN1B, mean travel times and delays by demand group, time loss, CO₂ emissions, total pollutants `CO+NOx+HC+PMx` by demand group, fuel consumed, macroscopic MFD data).
* **`*_vms_events.csv`:** Exact log of `ON / OFF` switching for the `VMS1` and `VMS2` signs (start second, FSM state, rerouting state, and active VSL speed limit).
* **`reports/<regime>/figures/*.png` (16 comparative PNG plots per regime — 8 per accident):**
  * `acc<1|2>_01_speed_A7_J2.png` and `acc<1|2>_02_speed_A7_J3.png` (A7 upstream and downstream mean speeds).
  * `acc<1|2>_03_speed_DN1B_SN.png` and `acc<1|2>_04_speed_DN1B_NS.png` (DN1B diversion and counter-flow mean speeds).
  * `acc<1|2>_05_delay_SN.png` (cumulative South $\rightarrow$ North time loss evolution).
  * `acc<1|2>_06_MFD.png` (Macroscopic Fundamental Diagrams with hysteresis loop area in legend).
  * `acc<1|2>_07_timeline_FSM_VMS.png` (Digital Twin FSM states and VMS1/VMS2 switching timeline).
  * `acc<1|2>_08_summary_3x3.png` (the 4×2 8-panel comparative summary dashboard across diversion share, grouped speeds, clearance times, delays, travel times, fuel consumption, and group/total air pollutants).
> **Browse Pre-Computed Results Online (without cloning):** View all interactive CSV tables and all 48 evaluation plots directly on GitHub on the **[`results` branch](https://github.com/LiviaZane/buzau_digital_twin/tree/results/reports)**.

