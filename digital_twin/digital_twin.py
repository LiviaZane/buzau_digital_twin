import os
import sys

_CURRENT_DIR = os.path.dirname(os.path.abspath(__file__))
if _CURRENT_DIR not in sys.path:
    sys.path.insert(0, _CURRENT_DIR)

from fuzzy_controller import (
    SAMPLE_INTERVAL_S, FALLBACK_BASE_SPEED_KMH,
    LOW_FACTOR, HIGH_FACTOR, NEUTRAL_SCORE,
    build_fuzzy_sim, eval_controller
)


# ==============================================================================
# 1. DIGITAL TWIN VIRTUAL STATE INITIALIZER
# ==============================================================================
def create_twin_state(controller_mode="fuzzy"):
    """Initializes the Digital Twin virtual state dictionary and controller instances."""
    v_mid = 0.5 * FALLBACK_BASE_SPEED_KMH
    return {
        "mode": controller_mode,
        "sim_p1": build_fuzzy_sim(FALLBACK_BASE_SPEED_KMH) if controller_mode == "fuzzy" else None,
        "sim_p2": build_fuzzy_sim(FALLBACK_BASE_SPEED_KMH) if controller_mode == "fuzzy" else None,
        "fsm": "NORMAL",
        "cause": "NONE",
        "speed": 130.0,
        "target": 130.0,
        "rec_stopped": False,
        "vms1_div": 1,
        "vms2_div": 1,
        "prev_vp1": None,
        "prev_vp2": None,
        "vp1_sum": 0.0,
        "vp1_cnt": 0,
        "v_low": round(v_mid * LOW_FACTOR, 2),
        "v_high": round(v_mid * HIGH_FACTOR, 2),
    }


# ==============================================================================
# 2. 3-STATE FSM & TELEMETRY PROCESSOR
# ==============================================================================
def process_telemetry(state, data):
    """
    Processes a 15-second telemetry packet through the 3-State FSM
    (NORMAL -> INCIDENT_ACTIVE -> RECOVERY_STAGE) and auto-calibrates
    DN1B protection thresholds from Midpoint 1 pre-incident baseline speed.
    """
    step = data["step"]
    speed_ladder = [60.0, 90.0, 130.0]

    def step_speed():
        if state["speed"] == state["target"]:
            return
        ci = speed_ladder.index(state["speed"])
        ti = speed_ladder.index(state["target"])
        state["speed"] = speed_ladder[ci - 1] if ci > ti else speed_ladder[ci + 1]

    def calibrate_thresholds():
        v_base = (state["vp1_sum"] / state["vp1_cnt"]) if state["vp1_cnt"] > 0 else FALLBACK_BASE_SPEED_KMH
        v_mid = 0.5 * v_base
        state["v_low"] = round(v_mid * LOW_FACTOR, 2)
        state["v_high"] = round(v_mid * HIGH_FACTOR, 2)
        if state["mode"] == "fuzzy":
            state["sim_p1"] = build_fuzzy_sim(v_base)
            state["sim_p2"] = build_fuzzy_sim(v_base)
        print(f"[Digital Twin] Auto-calibrated from P1 ({v_base:.1f} km/h): LOW={state['v_low']} km/h, HIGH={state['v_high']} km/h")

    if step <= SAMPLE_INTERVAL_S:
        v_mid = 0.5 * FALLBACK_BASE_SPEED_KMH
        state.update({
            "fsm": "NORMAL", "cause": "NONE", "speed": 130.0, "target": 130.0,
            "rec_stopped": False, "vms1_div": 1, "vms2_div": 1,
            "prev_vp1": None, "prev_vp2": None,
            "vp1_sum": 0.0, "vp1_cnt": 0,
            "v_low": round(v_mid * LOW_FACTOR, 2), "v_high": round(v_mid * HIGH_FACTOR, 2),
        })

    # Accumulate pre-incident baseline speed on Midpoint 1
    if state["fsm"] == "NORMAL" and data.get("vP1") is not None:
        state["vp1_sum"] += data["vP1"]
        state["vp1_cnt"] += 1

    # 1. Finite State Machine (FSM) transitions
    if state["fsm"] == "NORMAL" and data.get("accident_active"):
        if data.get("j3_zero_flow_sec", 0) >= 30:
            calibrate_thresholds()
            state.update({"fsm": "INCIDENT_ACTIVE", "cause": "ZERO_FLOW_J3", "target": 60.0})
            step_speed()
        elif data.get("j2_shockwave_sec", 0) >= 15:
            calibrate_thresholds()
            state.update({"fsm": "INCIDENT_ACTIVE", "cause": "SHOCKWAVE_J2", "target": 60.0})
            step_speed()
    elif state["fsm"] == "INCIDENT_ACTIVE":
        if data.get("accident_cleared"):
            state["fsm"] = "RECOVERY_STAGE"
            if data.get("j3_has_vehicle"):
                state.update({"rec_stopped": True, "target": 130.0})
                step_speed()
        else:
            step_speed()
    elif state["fsm"] == "RECOVERY_STAGE":
        if not state["rec_stopped"]:
            if data.get("j3_has_vehicle"):
                state.update({"rec_stopped": True, "target": 130.0})
                step_speed()
        else:
            step_speed()
            if state["speed"] >= 130.0:
                state.update({"fsm": "NORMAL", "cause": "NONE", "rec_stopped": False})

    v1_act = state["fsm"] in ("INCIDENT_ACTIVE", "RECOVERY_STAGE") and not (
        state["fsm"] == "RECOVERY_STAGE" and state["rec_stopped"]
    )
    v2_act = state["fsm"] in ("INCIDENT_ACTIVE", "RECOVERY_STAGE")
    allow_div = v1_act

    # 2. Controller evaluation on DN1B sensors P1 & P2
    sc1, sc2 = NEUTRAL_SCORE, NEUTRAL_SCORE
    if data.get("vP1") is not None:
        dv1 = (data["vP1"] - state["prev_vp1"]) if state["prev_vp1"] is not None else 0.0
        state["prev_vp1"] = data["vP1"]
        state["vms1_div"], sc1 = eval_controller(
            state["mode"], state["sim_p1"], data["vP1"], dv1, state["vms1_div"], state["v_low"], state["v_high"]
        )

    if data.get("vP2") is not None:
        dv2 = (data["vP2"] - state["prev_vp2"]) if state["prev_vp2"] is not None else 0.0
        state["prev_vp2"] = data["vP2"]
        state["vms2_div"], sc2 = eval_controller(
            state["mode"], state["sim_p2"], data["vP2"], dv2, state["vms2_div"], state["v_low"], state["v_high"]
        )

    return {
        "step": step,
        "fsm_state": state["fsm"],
        "trigger_cause": state["cause"],
        "vms1_active": v1_act,
        "vms2_active": v2_act,
        "vms1_enable": state["vms1_div"] if allow_div else 0,
        "vms2_enable": state["vms2_div"] if allow_div else 0,
        "vms2_speed_kmh": state["speed"],
        "score_p1": sc1,
        "score_p2": sc2,
    }
