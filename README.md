# Digital Twin for Highway Incident Management & Dynamic VMS Rerouting (3-Container Microservices Architecture)

A decoupled **Cyber-Physical Digital Twin** framework built with **SUMO (TraCI / libsumo)**, **Eclipse Mosquitto (MQTT QoS 1)**, **Mamdani Fuzzy Logic**, and a **3-State Finite State Machine (FSM)** for highway incident management along the **A7 Highway (Ploiești – Buzău)** and parallel **DN1B (E577)** corridor.

---

## 1. Architecture Overview (3 Decoupled Containers)

This implementation enforces strict **microservices decoupling** across three dedicated Docker containers with color-coded console logging:
1. **`dt_mosquitto` (Red):** Persistent Eclipse Mosquitto MQTT broker (`port 1883`, QoS 1) with event-driven logging that prints sensor telemetry (`RX`) and VMS commands (`TX`) on every FSM state transition.
2. **`dt_digital_twin` (Blue):** Lightweight Python container running `broker/mqtt_service.py --session-mode` (independent Mamdani Fuzzy controllers for DN1B sensors `P1` and `P2` + 3-State FSM `NORMAL` -> `INCIDENT_ACTIVE` -> `RECOVERY_STAGE`), persisting across scenarios via `START`/`STOP` session handshakes.
3. **`dt_physical_twin` (Green):** SUMO microscopic traffic simulator container publishing 15-second independent sensor telemetry (`traffic/sensors/dn1b/p1`, `traffic/sensors/dn1b/p2`, `traffic/sensors/a7/status`) and applying separate VMS gantry commands (`traffic/vms/vms1/command` for diversion advisory and `traffic/vms/vms2/command` for diversion + stepped speed limits `30 / 60 / 90 / 130 km/h`).

```text
+-----------------------------+          MQTT (QoS 1)          +-----------------------------+

|   PHYSICAL TWIN CONTAINER   | -----------------------------> |    DIGITAL TWIN CONTAINER   |
|      (dt_physical_twin)     |   traffic/sensors/dn1b/p1      |      (dt_digital_twin)      |
|                             |   traffic/sensors/dn1b/p2      |                             |
|  * SUMO Microscopic Engine  |   traffic/sensors/a7/status    |  * Independent Fuzzy (P1/P2)|
|  * Inductive Loop Sensors   | <----------------------------- |  * 3-State Hysteresis FSM   |
|  * Dynamic VMS1 & VMS2      |   traffic/vms/vms1/command     |  * Threshold & Always-On    |
|    Gantry Compliance        |   traffic/vms/vms2/command     |    Benchmark Controllers    |
+-----------------------------+         (dt_mosquitto)         +-----------------------------+
```

---

## 2. Project Folder Structure

```text
buzau_digital_twin_3containere/
├── broker/
│   ├── mosquitto.conf                  # Eclipse Mosquitto broker configuration (port 1883)
│   └── mqtt_service.py                 # Persistent --session-mode MQTT service for Digital Twin
├── digital_twin/
│   ├── digital_twin.py                 # 3-State FSM, adaptive speed ladder & VMS message builder
│   └── fuzzy_controller.py             # Mamdani Fuzzy Inference System (scikit-fuzzy)
├── evaluation/
│   ├── export_reports.py               # Tripinfo XML parser, MFD sampler & CSV report exporter
│   └── plot_charts.py                  # Master CSV aggregator & 300 DPI Matplotlib plot generator
├── physical_twin/
│   └── physical_twin.py                # SUMO TraCI/libsumo engine, field sensors & VMS actuators
├── reports/                            # Auto-generated CSV reports & PNG figures
├── scenarios/
│   ├── free_traffic.py                 # Baseline scenario (MQTT monitor mode)
│   ├── accident_no_vms.py              # Incident without VMS (MQTT monitor mode)
│   ├── accident_auto_reroute.py        # Selfish dynamic rerouting (MQTT monitor mode)
│   ├── accident_vms_fuzzy.py           # Proposed Fuzzy + 3-State FSM Digital Twin VMS control
│   ├── accident_vms_threshold.py       # Adaptive hysteresis threshold VMS control
│   └── accident_vms_always_on.py       # Open-loop 100% VMS activation during incident
├── sumo_network/
│   ├── MEDIUM_routes.rou.xml           # Pre-configured Moderate traffic demand profile
│   ├── network.net.xml                 # A7 Highway (45 km) + DN1B corridor + J1, J2, J3 interchanges
│   ├── routes.rou.xml                  # Active traffic demand profiles (Low, Moderate, Peak)
│   ├── sensors.add.xml                 # Inductive loop detectors (A7 & DN1B P1/P2)
│   ├── simulation.sumocfg              # SUMO master configuration (10,800s horizon, 1s step)
│   └── vms.add.xml                     # Variable Message Sign (VMS) POIs at J1 and J2
├── Dockerfile                          # Physical Twin container image (Python + SUMO + libsumo)
├── Dockerfile.digital_twin             # Lightweight Digital Twin container image (Python only)
├── docker-compose.yml                  # 3-service orchestration & FSM event MQTT logger
├── README.md                           # Project documentation
├── requirements.txt                    # Python dependencies
└── run_all_scenarios.py                # Sequential MQTT session experiment runner
```
---

## 3. How to Build & Run

### Build Images
```bash
docker compose build
```

### Run Full Experimental Suite (All 11 Scenarios + Summary CSVs & Charts)
```bash
set RUN_ARGS=--case all
docker compose up --no-log-prefix --abort-on-container-exit --exit-code-from physical_twin
```

### Run Specific Suites or Single Scenarios (with Live 3-Container Color Logs)
```bash
# Run only the free_traffic baseline (and update summary tables & charts)
set RUN_ARGS=--case free
docker compose up --no-log-prefix --abort-on-container-exit --exit-code-from physical_twin

# Run full Case B (free_traffic + all J2 scenarios + charts)
set RUN_ARGS=--case J2
docker compose up --no-log-prefix --abort-on-container-exit --exit-code-from physical_twin

# Run full Case A (free_traffic + all J3 scenarios + charts)
set RUN_ARGS=--case J3
docker compose up --no-log-prefix --abort-on-container-exit --exit-code-from physical_twin

# Run a single scenario (e.g., fuzzy on J2) and regenerate charts
set RUN_ARGS=--case J2 --scenario fuzzy
docker compose up --no-log-prefix --abort-on-container-exit --exit-code-from physical_twin
```

### Stop & Clean Up Containers
```bash
docker compose down
```
