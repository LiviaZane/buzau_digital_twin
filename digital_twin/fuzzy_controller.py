import numpy as np
import skfuzzy as fuzz
from skfuzzy import control as ctrl

# ==============================================================================
# 1. SYSTEM & PHYSICAL CONSTANTS (Aligned with SUMO network & routes.rou.xml)
# ==============================================================================
DN1B_MAX_SPEED_KMH = 100.0        # Statutory speed limit on DN1B (27.78 m/s in SUMO)
CAR_MAX_DECEL_MS2 = 4.5           # From routes.rou.xml (vType passenger_car decel)
SAMPLE_INTERVAL_S = 15.0          # MQTT telemetry polling interval (dt = 15s)
DELTA_V_MAX_KMH = round(CAR_MAX_DECEL_MS2 * SAMPLE_INTERVAL_S * 3.6 / 3.0, 0)  # ~80 km/h

FALLBACK_BASE_SPEED_KMH = 37.5    # Fallback baseline speed if pre-incident data is missing
LOW_FACTOR = 1.30                 # +30% above 0.5 * V_base -> 0.65 * V_base (OFF threshold)
HIGH_FACTOR = 1.70                # +70% above 0.5 * V_base -> 0.85 * V_base (ON threshold)

# Relative percentages of V_base for speed variation dynamics (delta_v)
DV_NOISE_PCT = 0.05               # +/- 5% of V_base = steady flow (normal traffic noise)
DV_SLOW_PCT = 0.20                # -20% of V_base = gradual speed drop
DV_FAST_PCT = 0.30                # -30% of V_base = abrupt deceleration (shockwave)
DV_RISE_PCT = 0.12                # +12% of V_base = queue dissipation / acceleration

# Normalized decision score parameters [0..1]
NEUTRAL_SCORE = 0.50
DEADBAND_HALF = 0.03              # Hysteresis deadband [0.47, 0.53]


# ==============================================================================
# 2. DYNAMIC MAMDANI FUZZY INFERENCE SYSTEM (FIS) BUILDER
# ==============================================================================
def build_fuzzy_sim(v_base=FALLBACK_BASE_SPEED_KMH):
    """
    Builds the Mamdani Fuzzy Inference System (FIS) with both speed and delta_v
    membership functions dynamically scaled from the baseline speed V_base.
    """
    v_mid = 0.5 * v_base
    v_low = v_mid * LOW_FACTOR
    v_high = v_mid * HIGH_FACTOR
    v_center = (v_low + v_high) / 2.0
    margin = max(1.5, (v_high - v_low) * 0.4)

    speed_max = int(DN1B_MAX_SPEED_KMH)
    dv_max = int(DELTA_V_MAX_KMH)

    speed = ctrl.Antecedent(np.arange(0, speed_max + 1, 1), "speed")
    delta_v = ctrl.Antecedent(np.arange(-dv_max, dv_max + 1, 1), "delta_v")
    vms_action = ctrl.Consequent(np.arange(0, 1.01, 0.01), "vms_action")

    # Speed membership functions (dynamically anchored to V_base)
    speed["low"] = fuzz.trapmf(speed.universe, [0, 0, max(0.0, v_low - margin), v_low + margin])
    speed["medium"] = fuzz.trimf(speed.universe, [v_low, v_center, v_high])
    speed["high"] = fuzz.trapmf(speed.universe, [v_high - margin, v_high + margin, speed_max, speed_max])

    # Delta-V membership functions (proportionally scaled to V_base)
    dv_noise = round(v_base * DV_NOISE_PCT, 2)
    dv_slow = round(v_base * DV_SLOW_PCT, 2)
    dv_fast = round(v_base * DV_FAST_PCT, 2)
    dv_rise = round(v_base * DV_RISE_PCT, 2)

    delta_v["dropping_fast"] = fuzz.trapmf(delta_v.universe, [-dv_max, -dv_max, -dv_fast, -dv_slow * 0.7])
    delta_v["dropping_slow"] = fuzz.trimf(delta_v.universe, [-dv_slow, -dv_slow * 0.4, 0.0])
    delta_v["stable"] = fuzz.trimf(delta_v.universe, [-dv_noise, 0.0, dv_noise])
    delta_v["rising"] = fuzz.trapmf(delta_v.universe, [0.0, dv_rise, dv_max, dv_max])

    # Output decision membership functions (symmetric around NEUTRAL_SCORE)
    vms_action["turn_off"] = fuzz.trapmf(vms_action.universe, [0.0, 0.0, NEUTRAL_SCORE / 2.0, NEUTRAL_SCORE - 1.5 * DEADBAND_HALF])
    vms_action["hold"] = fuzz.trimf(vms_action.universe, [NEUTRAL_SCORE - 5 * DEADBAND_HALF, NEUTRAL_SCORE, NEUTRAL_SCORE + 5 * DEADBAND_HALF])
    vms_action["turn_on"] = fuzz.trapmf(vms_action.universe, [NEUTRAL_SCORE + 1.5 * DEADBAND_HALF, 1.0 - NEUTRAL_SCORE / 2.0, 1.0, 1.0])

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


# ==============================================================================
# 3. CONTROLLER STRATEGY EVALUATOR (Fuzzy / Threshold / Always On)
# ==============================================================================
def eval_controller(mode, sim, v_curr, delta_v, prev_state, v_low=24.38, v_high=31.88):
    """
    Evaluates the selected VMS control strategy for one DN1B midpoint sensor:
      - 'always_on': static open-loop controller (diversion always enabled)
      - 'threshold': adaptive hysteresis benchmark (OFF < v_low, ON > v_high)
      - 'fuzzy': Mamdani FIS calibrated on [v_low, v_high] with deadband around 0.50
    """
    if mode == "always_on":
        return 1, 1.0

    if mode == "threshold":
        score = round(v_curr / DN1B_MAX_SPEED_KMH, 3)
        if v_curr < v_low:
            return 0, score
        elif v_curr > v_high:
            return 1, score
        return prev_state, score

    sim.input["speed"] = float(np.clip(v_curr, 0.0, DN1B_MAX_SPEED_KMH))
    sim.input["delta_v"] = float(np.clip(delta_v, -DELTA_V_MAX_KMH, DELTA_V_MAX_KMH))
    sim.compute()

    score = round(float(sim.output["vms_action"]), 3)
    if score < (NEUTRAL_SCORE - DEADBAND_HALF):
        return 0, score
    elif score > (NEUTRAL_SCORE + DEADBAND_HALF):
        return 1, score
    return prev_state, score
