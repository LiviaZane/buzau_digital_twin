import numpy as np
import skfuzzy as fuzz
from skfuzzy import control as ctrl

# Physical constants and calibration parameters aligned with the SUMO network
DN1B_MAX_SPEED_KMH = 100.0        # Statutory speed limit on DN1B (27.78 m/s in SUMO)
CAR_MAX_DECEL_MS2 = 4.5           # Maximum passenger car deceleration from routes.rou.xml
SAMPLE_INTERVAL_S = 15.0          # Telemetry polling interval between Physical and Digital Twin
DELTA_V_MAX_KMH = round(CAR_MAX_DECEL_MS2 * SAMPLE_INTERVAL_S * 3.6 / 3.0, 0)  # Max expected speed variation (~80 km/h)

FALLBACK_BASE_SPEED_KMH = 37.5    # Default baseline speed if pre-incident data is unavailable
LOW_FACTOR = 1.30                 # Lower hysteresis factor: 0.65 * base_speed_kmh (diversion OFF threshold)
HIGH_FACTOR = 1.70                # Upper hysteresis factor: 0.85 * base_speed_kmh (diversion ON threshold)

# Relative percentages of base_speed_kmh used to scale speed variation (delta_v) membership functions
DV_NOISE_PCT = 0.05               # +/- 5% of base speed represents normal traffic fluctuations
DV_SLOW_PCT = 0.20                # -20% of base speed represents gradual speed degradation
DV_FAST_PCT = 0.30                # -30% of base speed represents abrupt deceleration (shockwave)
DV_RISE_PCT = 0.12                # +12% of base speed represents queue dissipation and acceleration

# Normalized fuzzy output score thresholds [0..1]
NEUTRAL_SCORE = 0.50
DEADBAND_HALF = 0.03              # Deadband interval [0.47, 0.53] to prevent rapid VMS switching


def build_fuzzy_sim(base_speed_kmh=FALLBACK_BASE_SPEED_KMH):
    """
    Constructs and returns a Mamdani Fuzzy Inference System (FIS) simulation instance.
    Both the 'speed' and 'delta_v' membership functions are dynamically calibrated using
    the pre-incident baseline speed (base_speed_kmh) measured on DN1B Midpoint 1.
    """
    v_mid = 0.5 * base_speed_kmh
    v_low = v_mid * LOW_FACTOR
    v_high = v_mid * HIGH_FACTOR
    v_center = (v_low + v_high) / 2.0
    margin = max(1.5, (v_high - v_low) * 0.4)

    speed_max = int(DN1B_MAX_SPEED_KMH)
    dv_max = int(DELTA_V_MAX_KMH)

    # Define fuzzy input variables (antecedents) and output decision variable (consequent)
    speed = ctrl.Antecedent(np.arange(0, speed_max + 1, 1), "speed")
    delta_v = ctrl.Antecedent(np.arange(-dv_max, dv_max + 1, 1), "delta_v")
    vms_action = ctrl.Consequent(np.arange(0, 1.01, 0.01), "vms_action")

    # Membership functions for current corridor speed
    speed["low"] = fuzz.trapmf(speed.universe, [0, 0, max(0.0, v_low - margin), v_low + margin])
    speed["medium"] = fuzz.trimf(speed.universe, [v_low, v_center, v_high])
    speed["high"] = fuzz.trapmf(speed.universe, [v_high - margin, v_high + margin, speed_max, speed_max])

    # Membership functions for speed variation between consecutive 15s intervals
    dv_noise = round(base_speed_kmh * DV_NOISE_PCT, 2)
    dv_slow = round(base_speed_kmh * DV_SLOW_PCT, 2)
    dv_fast = round(base_speed_kmh * DV_FAST_PCT, 2)
    dv_rise = round(base_speed_kmh * DV_RISE_PCT, 2)

    delta_v["dropping_fast"] = fuzz.trapmf(delta_v.universe, [-dv_max, -dv_max, -dv_fast, -dv_slow * 0.7])
    delta_v["dropping_slow"] = fuzz.trimf(delta_v.universe, [-dv_slow, -dv_slow * 0.4, 0.0])
    delta_v["stable"] = fuzz.trimf(delta_v.universe, [-dv_noise, 0.0, dv_noise])
    delta_v["rising"] = fuzz.trapmf(delta_v.universe, [0.0, dv_rise, dv_max, dv_max])

    # Membership functions for the defuzzified VMS activation score
    vms_action["turn_off"] = fuzz.trapmf(
        vms_action.universe, [0.0, 0.0, NEUTRAL_SCORE / 2.0, NEUTRAL_SCORE - 1.5 * DEADBAND_HALF]
    )
    vms_action["hold"] = fuzz.trimf(
        vms_action.universe, [NEUTRAL_SCORE - 5 * DEADBAND_HALF, NEUTRAL_SCORE, NEUTRAL_SCORE + 5 * DEADBAND_HALF]
    )
    vms_action["turn_on"] = fuzz.trapmf(
        vms_action.universe, [NEUTRAL_SCORE + 1.5 * DEADBAND_HALF, 1.0 - NEUTRAL_SCORE / 2.0, 1.0, 1.0]
    )

    # 12 Mamdani inference rules mapping (speed, delta_v) -> vms_action
    rules = [
        ctrl.Rule(speed["low"] & delta_v["dropping_fast"], vms_action["turn_off"]),
        ctrl.Rule(speed["low"] & delta_v["dropping_slow"], vms_action["turn_off"]),
        ctrl.Rule(speed["low"] & delta_v["stable"], vms_action["turn_off"]),
        ctrl.Rule(speed["low"] & delta_v["rising"], vms_action["hold"]),

        ctrl.Rule(speed["medium"] & delta_v["dropping_fast"], vms_action["turn_off"]),
        ctrl.Rule(speed["medium"] & delta_v["dropping_slow"], vms_action["hold"]),
        ctrl.Rule(speed["medium"] & delta_v["stable"], vms_action["turn_on"]),
        ctrl.Rule(speed["medium"] & delta_v["rising"], vms_action["turn_on"]),

        ctrl.Rule(speed["high"] & delta_v["dropping_fast"], vms_action["hold"]),
        ctrl.Rule(speed["high"] & delta_v["dropping_slow"], vms_action["turn_on"]),
        ctrl.Rule(speed["high"] & delta_v["stable"], vms_action["turn_on"]),
        ctrl.Rule(speed["high"] & delta_v["rising"], vms_action["turn_on"]),
    ]
    return ctrl.ControlSystemSimulation(ctrl.ControlSystem(rules))


def eval_controller(mode, fuzzy_sim, current_speed_kmh, delta_speed_kmh, prev_activation, v_low=24.38, v_high=31.88):
    """
    Evaluates the active VMS diversion strategy for a single DN1B midpoint sensor
    and returns a tuple (activation_threshold, decision_score):
      - 'always_on': keeps diversion permanently enabled (1) during an incident.
      - 'threshold': disables diversion (0) below v_low, enables (1) above v_high,
        and preserves prev_activation inside the hysteresis window [v_low, v_high].
      - 'fuzzy': computes the Mamdani defuzzified score and applies a deadband around 0.50.
    """
    if mode == "always_on":
        return 1, 1.0

    if mode == "threshold":
        score = round(current_speed_kmh / DN1B_MAX_SPEED_KMH, 3)
        if current_speed_kmh < v_low:
            return 0, score
        elif current_speed_kmh > v_high:
            return 1, score
        return prev_activation, score

    fuzzy_sim.input["speed"] = float(np.clip(current_speed_kmh, 0.0, DN1B_MAX_SPEED_KMH))
    fuzzy_sim.input["delta_v"] = float(np.clip(delta_speed_kmh, -DELTA_V_MAX_KMH, DELTA_V_MAX_KMH))
    fuzzy_sim.compute()

    score = round(float(fuzzy_sim.output["vms_action"]), 3)
    if score < (NEUTRAL_SCORE - DEADBAND_HALF):
        return 0, score
    elif score > (NEUTRAL_SCORE + DEADBAND_HALF):
        return 1, score
    return prev_activation, score
