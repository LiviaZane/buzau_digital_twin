# HYSTERESIS CONTROLLER CALIBRATION & THRESHOLD PARAMETERS (DN1B ALTERNATE ROUTE)
MAX_SPEED_DN1B_KMH = 100.0                      # Upper bound for free-flow speed samples [km/h]
FALLBACK_MEAN_SPEED_DN1B_KMH = 60.0             # Default mean free-flow speed if no samples were collected [km/h]
CRITICAL_SPEED_RATIO = 0.50                     # Critical speed ratio relative to mean free-flow speed (v_crit = 0.5 * v_mean)
NO_VEHICLE_DEFAULT_SPEED_KMH = 999.0            # High sentinel speed assigned when zero vehicles cross the loop [km/h]

DN1B_BLOCKAGE_OCCUPANCY_PCT = 30.0              # Occupancy threshold above which DN1B is considered congested [%]
HYSTERESIS_LOWER_THRESHOLD_FACTOR = 0.30        # Lower knee factor above critical speed: v_crit * (1 + 0.30) -> 39 km/h at 60 km/h
DN1B_BLOCKAGE_CONFIRMATION_SEC = 15             # Sustained congestion duration required to turn VMS OFF [s]

DN1B_CLEARANCE_OCCUPANCY_PCT = 15.0             # Occupancy threshold below which DN1B is considered clear [%]
HYSTERESIS_UPPER_THRESHOLD_FACTOR = 0.70        # Upper knee factor above critical speed: v_crit * (1 + 0.70) -> 51 km/h at 60 km/h
DN1B_CLEARANCE_CONFIRMATION_SEC = 30            # Sustained free-flow duration required to turn VMS back ON [s]

class HysteresisController:
    """
    Self-calibrating dual-threshold Hysteresis Controller for VMS1 and VMS2.
    Uses the exact same critical speed calibration factors as the Fuzzy Controller
    (v_crit * 1.30 for blockage, v_crit * 1.70 for clearance) alongside occupancy bounds.
    """

    def __init__(self, sampling_step_sec: int = 15):
        self.step_sec = sampling_step_sec
        self.is_calibrated = False
        self.free_flow_speeds = {"P1": [], "P2": []}

        default_critical_speed = FALLBACK_MEAN_SPEED_DN1B_KMH * CRITICAL_SPEED_RATIO
        default_blockage_speed = default_critical_speed * (1.0 + HYSTERESIS_LOWER_THRESHOLD_FACTOR)
        default_clearance_speed = default_critical_speed * (1.0 + HYSTERESIS_UPPER_THRESHOLD_FACTOR)

        self.state = {
            "P1": {
                "sensor": "DN1B_P1",
                "vms": "VMS1",
                "allowed": True,
                "t_blocked": 0,
                "t_clear": 0,
                "blockage_speed_kmh": default_blockage_speed,
                "clearance_speed_kmh": default_clearance_speed,
            },
            "P2": {
                "sensor": "DN1B_P2",
                "vms": "VMS2",
                "allowed": True,
                "t_blocked": 0,
                "t_clear": 0,
                "blockage_speed_kmh": default_blockage_speed,
                "clearance_speed_kmh": default_clearance_speed,
            },
        }

    def on_accident_detected(self, simulation_step: int) -> None:
        """
        Calibrates blockage/clearance speed thresholds from pre-accident free-flow samples,
        enables diversion on both VMS panels, and resets confirmation timers.
        """
        if not self.is_calibrated:
            self.is_calibrated = True
            for point, info in self.state.items():
                samples = self.free_flow_speeds[point]
                mean_speed = (sum(samples) / len(samples)) if samples else FALLBACK_MEAN_SPEED_DN1B_KMH
                critical_speed = mean_speed * CRITICAL_SPEED_RATIO
                info["blockage_speed_kmh"] = critical_speed * (1.0 + HYSTERESIS_LOWER_THRESHOLD_FACTOR)
                info["clearance_speed_kmh"] = critical_speed * (1.0 + HYSTERESIS_UPPER_THRESHOLD_FACTOR)
                print(
                    f"[t={simulation_step}s] Hysteresis Calibration DN1B_{point}: "
                    f"mean_speed={mean_speed:.1f} [off<{info['blockage_speed_kmh']:.1f}, "
                    f"on>={info['clearance_speed_kmh']:.1f} km/h]"
                )

        for info in self.state.values():
            info["allowed"] = True
            info["t_blocked"] = 0
            info["t_clear"] = 0

    def on_recovery_entered(self) -> None:
        """Disables diversion and resets confirmation timers when entering recovery."""
        for info in self.state.values():
            info["allowed"] = False
            info["t_blocked"] = 0
            info["t_clear"] = 0

    def evaluate(self, simulation_step: int, network_state: str, sensor_telemetry: dict) -> tuple[bool, bool]:
        """
        Collects free-flow baseline speeds prior to incidents, or evaluates occupancy
        and calibrated speed thresholds during active incidents.
        """
        is_incident = network_state in ("ACCIDENT_ACTIVE", "RECOVERY1")

        for point, info in self.state.items():
            data = sensor_telemetry.get(info["sensor"], {})
            occupancy = data.get("occupancy_pct", 0.0)
            speed_ms = data.get("speed_ms", -1.0)
            vehicle_count = data.get("vehicles", 0)

            if not self.is_calibrated:
                if vehicle_count > 0 and speed_ms >= 0:
                    current_v = min(speed_ms * 3.6, MAX_SPEED_DN1B_KMH)
                    self.free_flow_speeds[point].append(current_v)
                continue

            if not is_incident:
                continue

            speed_kmh = (speed_ms * 3.6) if (vehicle_count > 0 and speed_ms >= 0) else NO_VEHICLE_DEFAULT_SPEED_KMH
            is_congested = occupancy >= DN1B_BLOCKAGE_OCCUPANCY_PCT or speed_kmh < info["blockage_speed_kmh"]
            is_free_flow = occupancy <= DN1B_CLEARANCE_OCCUPANCY_PCT and speed_kmh >= info["clearance_speed_kmh"]

            if is_congested:
                info["t_blocked"] += self.step_sec
                info["t_clear"] = 0
            elif is_free_flow:
                info["t_clear"] += self.step_sec
                info["t_blocked"] = 0
            else:
                info["t_blocked"] = 0
                info["t_clear"] = 0

            if info["allowed"] and info["t_blocked"] >= DN1B_BLOCKAGE_CONFIRMATION_SEC:
                info["allowed"] = False
                info["t_blocked"] = 0
                print(
                    f"[t={simulation_step}s] HYSTERESIS: {info['vms']} OFF "
                    f"(occ={occupancy:.1f}%, speed={speed_kmh:.1f} < {info['blockage_speed_kmh']:.1f} km/h)"
                )
            elif not info["allowed"] and info["t_clear"] >= DN1B_CLEARANCE_CONFIRMATION_SEC:
                info["allowed"] = True
                info["t_clear"] = 0
                print(
                    f"[t={simulation_step}s] HYSTERESIS: {info['vms']} ON "
                    f"(occ={occupancy:.1f}%, speed={speed_kmh:.1f} >= {info['clearance_speed_kmh']:.1f} km/h)"
                )

        if not is_incident:
            return False, False
        return self.state["P1"]["allowed"], self.state["P2"]["allowed"]

