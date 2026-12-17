import numpy as np
import skfuzzy as fuzz
from skfuzzy import control as ctrl

# FUZZY CONTROLLER CONFIGURATION PARAMETERS (DN1B ALTERNATE ROUTE)
MAX_SPEED_DN1B_KMH = 100.0               # Upper bound of the speed universe of discourse [km/h]
FALLBACK_CRITICAL_SPEED_DN1B_KMH = 30.0  # Default critical speed if no free-flow data was collected [km/h]
FUZZY_LOWER_THRESHOLD_FACTOR = 0.30      # Multiplier above critical speed for the lower fuzzy knee (1 + 0.30)
FUZZY_UPPER_THRESHOLD_FACTOR = 0.70      # Multiplier above critical speed for the upper fuzzy knee (1 + 0.70)
SMALL_SPEED_VARIATION_KMH = 5.0          # Threshold for minor speed fluctuations between sampling steps [km/h]
LARGE_SPEED_VARIATION_KMH = 15.0         # Threshold for sharp speed drops/rises between sampling steps [km/h]
FUZZY_SCORE_CENTRAL_THRESHOLD = 0.50     # Midpoint defuzzified score separating ON vs OFF states [0..1]
FUZZY_DECISION_HYSTERESIS_MARGIN = 0.03  # Deadband (+/- 0.03) around 0.50 to prevent rapid VMS chattering


def _build_fuzzy_simulator(lower_threshold: float, upper_threshold: float) -> ctrl.ControlSystemSimulation:
    """
    Constructs a 2-input, 1-output Mamdani Fuzzy Inference System (FIS) for a single DN1B sensor.

    Inputs:
        - current_speed: Measured vehicle speed on DN1B [0 .. 100 km/h].
        - speed_variation: Speed delta compared to the previous active sample [-100 .. +100 km/h].
    Output:
        - availability_score: Route spare capacity score [0.0 .. 1.0].
    """
    mid_speed = (lower_threshold + upper_threshold) / 2.0
    v_max = MAX_SPEED_DN1B_KMH

    # Define fuzzy linguistic variables and universes of discourse
    current_speed = ctrl.Antecedent(np.linspace(0, v_max, 201), "current_speed")
    speed_variation = ctrl.Antecedent(np.linspace(-v_max, v_max, 401), "speed_variation")
    availability_score = ctrl.Consequent(np.linspace(0.0, 1.0, 201), "availability_score")

    # Membership functions for Current Speed
    current_speed["CONGESTED"] = fuzz.trapmf(current_speed.universe, [0.0, 0.0, lower_threshold, mid_speed])
    current_speed["MODERATE"] = fuzz.trimf(current_speed.universe, [lower_threshold, mid_speed, upper_threshold])
    current_speed["FREE_FLOW"] = fuzz.trapmf(current_speed.universe, [mid_speed, upper_threshold, v_max, v_max])

    # Membership functions for Speed Variation (dv/dt)
    speed_variation["DROPPING_FAST"] = fuzz.trapmf(
        speed_variation.universe, [-v_max, -v_max, -LARGE_SPEED_VARIATION_KMH, -SMALL_SPEED_VARIATION_KMH]
    )
    speed_variation["DROPPING_SLOWLY"] = fuzz.trimf(
        speed_variation.universe, [-LARGE_SPEED_VARIATION_KMH, -SMALL_SPEED_VARIATION_KMH, SMALL_SPEED_VARIATION_KMH]
    )
    speed_variation["RISING_SLOWLY"] = fuzz.trimf(
        speed_variation.universe, [-SMALL_SPEED_VARIATION_KMH, SMALL_SPEED_VARIATION_KMH, LARGE_SPEED_VARIATION_KMH]
    )
    speed_variation["RISING_FAST"] = fuzz.trapmf(
        speed_variation.universe, [SMALL_SPEED_VARIATION_KMH, LARGE_SPEED_VARIATION_KMH, v_max, v_max]
    )

    # Membership functions for Availability Score
    availability_score["ZERO"] = fuzz.trimf(availability_score.universe, [-0.25, 0.0, 0.25])
    availability_score["LOW"] = fuzz.trimf(availability_score.universe, [0.0, 0.25, 0.50])
    availability_score["MEDIUM"] = fuzz.trimf(availability_score.universe, [0.25, 0.50, 0.75])
    availability_score["HIGH"] = fuzz.trimf(availability_score.universe, [0.50, 0.75, 1.0])
    availability_score["MAXIMUM"] = fuzz.trimf(availability_score.universe, [0.75, 1.0, 1.25])

    # 12 Mamdani inference rules mapping traffic state & trend to diversion availability
    rules = [
        ctrl.Rule(current_speed["CONGESTED"] & speed_variation["DROPPING_FAST"], availability_score["ZERO"]),
        ctrl.Rule(current_speed["CONGESTED"] & speed_variation["DROPPING_SLOWLY"], availability_score["ZERO"]),
        ctrl.Rule(current_speed["CONGESTED"] & speed_variation["RISING_SLOWLY"], availability_score["LOW"]),
        ctrl.Rule(current_speed["CONGESTED"] & speed_variation["RISING_FAST"], availability_score["MEDIUM"]),
        ctrl.Rule(current_speed["MODERATE"] & speed_variation["DROPPING_FAST"], availability_score["ZERO"]),
        ctrl.Rule(current_speed["MODERATE"] & speed_variation["DROPPING_SLOWLY"], availability_score["LOW"]),
        ctrl.Rule(current_speed["MODERATE"] & speed_variation["RISING_SLOWLY"], availability_score["HIGH"]),
        ctrl.Rule(current_speed["MODERATE"] & speed_variation["RISING_FAST"], availability_score["MAXIMUM"]),
        ctrl.Rule(current_speed["FREE_FLOW"] & speed_variation["DROPPING_FAST"], availability_score["LOW"]),
        ctrl.Rule(current_speed["FREE_FLOW"] & speed_variation["DROPPING_SLOWLY"], availability_score["MEDIUM"]),
        ctrl.Rule(current_speed["FREE_FLOW"] & speed_variation["RISING_SLOWLY"], availability_score["MAXIMUM"]),
        ctrl.Rule(current_speed["FREE_FLOW"] & speed_variation["RISING_FAST"], availability_score["MAXIMUM"]),
    ]
    return ctrl.ControlSystemSimulation(ctrl.ControlSystem(rules))
class FuzzyController:
    """
    Adaptive Mamdani Fuzzy Controller managing diversion permissions for VMS1 and VMS2
    based on real-time inductive loop telemetry from DN1B_P1 and DN1B_P2.
    """

    def __init__(self):
        self.is_calibrated = False  # True once free-flow baseline speeds are locked in at accident detection
        self.free_flow_speeds = {"P1": [], "P2": []}  # Pre-incident speed samples [km/h] per station
        self.simulators = {"P1": None, "P2": None}    # Independent FIS instances for P1 (VMS1) and P2 (VMS2)
        self.previous_speed = {
            "P1": FALLBACK_CRITICAL_SPEED_DN1B_KMH * 2.0,
            "P2": FALLBACK_CRITICAL_SPEED_DN1B_KMH * 2.0,
        }
        self.score = {"P1": 1.0, "P2": 1.0}     # Latest computed availability scores [0..1]
        self.decision = {"P1": 1, "P2": 1}      # Binary diversion state per panel (1 = ON, 0 = OFF)

    def on_accident_detected(self, simulation_step: int) -> None:
        """
        Calibrates the fuzzy membership functions using pre-accident free-flow speeds
        and enables diversion on both VMS panels at the onset of an incident.
        """
        if not self.is_calibrated:
            self.is_calibrated = True
            for point in ("P1", "P2"):
                samples = self.free_flow_speeds[point]
                mean_speed = (sum(samples) / len(samples)) if samples else (FALLBACK_CRITICAL_SPEED_DN1B_KMH * 2.0)
                critical_speed = mean_speed / 2.0
                lower_thresh = critical_speed * (1.0 + FUZZY_LOWER_THRESHOLD_FACTOR)
                upper_thresh = critical_speed * (1.0 + FUZZY_UPPER_THRESHOLD_FACTOR)

                self.previous_speed[point] = mean_speed
                self.simulators[point] = _build_fuzzy_simulator(lower_thresh, upper_thresh)
                print(
                    f"[t={simulation_step}s] Fuzzy Calibration DN1B_{point}: "
                    f"mean_speed={mean_speed:.1f} [{lower_thresh:.1f}..{upper_thresh:.1f} km/h]"
                )
        self.score = {"P1": 1.0, "P2": 1.0}
        self.decision = {"P1": 1, "P2": 1}

    def on_recovery_entered(self) -> None:
        """Resets fuzzy scores and disables diversion when entering the recovery phase."""
        self.score = {"P1": 0.0, "P2": 0.0}
        self.decision = {"P1": 0, "P2": 0}

    def evaluate(self, simulation_step: int, network_state: str, sensor_telemetry: dict) -> tuple[bool, bool]:
        """
        Evaluates DN1B sensor telemetry and returns updated (vms1_active, vms2_active) flags.
        """
        is_incident = network_state in ("ACCIDENT_ACTIVE", "RECOVERY1")
        threshold_off = FUZZY_SCORE_CENTRAL_THRESHOLD - FUZZY_DECISION_HYSTERESIS_MARGIN
        threshold_on = FUZZY_SCORE_CENTRAL_THRESHOLD + FUZZY_DECISION_HYSTERESIS_MARGIN

        for point, sensor_id, panel_name in [("P1", "DN1B_P1", "VMS1"), ("P2", "DN1B_P2", "VMS2")]:
            data = sensor_telemetry.get(sensor_id, {})
            speed_ms = data.get("speed_ms", -1.0)
            vehicle_count = data.get("vehicles", 0)

            if vehicle_count > 0 and speed_ms >= 0:
                current_v = min(speed_ms * 3.6, MAX_SPEED_DN1B_KMH)
                if not self.is_calibrated:
                    self.free_flow_speeds[point].append(current_v)
                elif is_incident:
                    delta_v = np.clip(current_v - self.previous_speed[point], -MAX_SPEED_DN1B_KMH, MAX_SPEED_DN1B_KMH)
                    self.previous_speed[point] = current_v

                    sim = self.simulators[point]
                    sim.input["current_speed"] = current_v
                    sim.input["speed_variation"] = delta_v
                    try:
                        sim.compute()
                        computed_score = float(sim.output["availability_score"])
                        self.score[point] = computed_score
                    except Exception as err:
                        computed_score = self.score[point]
                        print(f"[t={simulation_step}s] Fuzzy Warning DN1B_{point}: fallback to score={computed_score:.2f} ({err})")

                    if self.decision[point] == 1 and computed_score < threshold_off:
                        self.decision[point] = 0
                        print(
                            f"[t={simulation_step}s] Fuzzy DN1B_{point}: v={current_v:.1f}, dv={delta_v:+.1f} "
                            f"-> score={computed_score:.2f} -> {panel_name} OFF (0)"
                        )
                    elif self.decision[point] == 0 and computed_score >= threshold_on:
                        self.decision[point] = 1
                        print(
                            f"[t={simulation_step}s] Fuzzy DN1B_{point}: v={current_v:.1f}, dv={delta_v:+.1f} "
                            f"-> score={computed_score:.2f} -> {panel_name} ON (1)"
                        )

        vms1_active = is_incident and self.decision["P1"] == 1
        vms2_active = is_incident and self.decision["P2"] == 1
        return vms1_active, vms2_active

