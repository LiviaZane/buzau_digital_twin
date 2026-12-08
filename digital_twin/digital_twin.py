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


def create_twin_state(controller_mode="fuzzy"):
    """
    Initializes and returns the virtual state dictionary for the Digital Twin.
    Creates independent Mamdani fuzzy inference instances for DN1B sensors P1 and P2,
    along with initial parameters for the 3-state FSM and variable speed limits.
    """
    v_mid = 0.5 * FALLBACK_BASE_SPEED_KMH
    return {
        "mode": controller_mode,
        "sim_p1": build_fuzzy_sim(FALLBACK_BASE_SPEED_KMH) if controller_mode == "fuzzy" else None,
        "sim_p2": build_fuzzy_sim(FALLBACK_BASE_SPEED_KMH) if controller_mode == "fuzzy" else None,
        "alert_state_fsm": "NORMAL",
        "cause": "NONE",
        "speed": 130.0,
        "target": 130.0,
        "rec_stopped": False,
        "activation_threshold_p1": 1,
        "activation_threshold_p2": 1,
        "prev_speed_P1": None,
        "prev_speed_P2": None,
        "speed_P1_sum": 0.0,
        "speed_P1_count": 0,
        "v_low": round(v_mid * LOW_FACTOR, 2),
        "v_high": round(v_mid * HIGH_FACTOR, 2),
    }


def build_vms1_message(step, alert_state_fsm, vms1_active, activation_threshold_p1, score_P1):
    """
    Builds the MQTT command payload for VMS1 (located upstream of Junction 1).
    VMS1 provides route diversion advisory only (no speed limit reduction) and
    displays two text lines when active.
    """
    if not vms1_active:
        line_1 = ""
        line_2 = ""
    else:
        line_1 = "INCIDENT BETWEEN J2 AND J3"
        line_2 = "DIVERT ON ROUTE DN1B" if activation_threshold_p1 == 1 else "CONTINUE ON ROUTE A7"

    return {
        "step": step,
        "vms_id": "VMS1",
        "alert_state_fsm": alert_state_fsm,
        "vms1_active": vms1_active,
        "activation_threshold_p1": activation_threshold_p1,
        "score_P1": score_P1,
        "text_line_1": line_1,
        "text_line_2": line_2,
    }


def build_vms2_message(
    step, alert_state_fsm, vms1_active, vms2_active,
    activation_threshold_p2, vms2_speed_kmh, score_P2
):
    """
    Builds the MQTT command payload for VMS2 (located upstream of Junction 2).
    VMS2 provides both route diversion advisory and stepped variable speed limits
    (30, 60, 90, 130 km/h), displaying three text lines when active.
    """
    effective_diversion = activation_threshold_p2 if (vms1_active and vms2_active) else 0
    speed_int = int(round(vms2_speed_kmh))

    if not vms2_active:
        line_1 = ""
        line_2 = ""
        line_3 = ""
    else:
        line_1 = "INCIDENT BETWEEN J2 AND J3"
        line_2 = "DIVERT ON ROUTE DN1B" if effective_diversion == 1 else "CONTINUE ON ROUTE A7"
        line_3 = f"SPEED LIMIT {speed_int} KM/H"

    return {
        "step": step,
        "vms_id": "VMS2",
        "alert_state_fsm": alert_state_fsm,
        "vms2_active": vms2_active,
        "activation_threshold_p2": effective_diversion,
        "vms2_speed_kmh": float(speed_int),
        "score_P2": score_P2,
        "text_line_1": line_1,
        "text_line_2": line_2,
        "text_line_3": line_3,
    }

def process_telemetry(state, data):
    """
    Processes a synchronized 15-second telemetry snapshot from the field sensors:
      1. Accumulates pre-incident baseline speed on DN1B sensor P1 during NORMAL state.
      2. Evaluates 3-state FSM transitions (NORMAL -> INCIDENT_ACTIVE -> RECOVERY_STAGE)
         and logs state transitions and significant VMS updates to the console.
      3. Adapts VMS2 target speed based on J2 shockwave presence (90 km/h initially,
         stepping down to 60 and 30 km/h only when J2 speed drops below 75 km/h).
      4. Evaluates independent diversion permissions (activation_threshold_p1 and
         activation_threshold_p2) and returns separate payloads for VMS1 and VMS2.
    """
    step = data["step"]
    speed_ladder = [30.0, 60.0, 90.0, 130.0]

    prev_fsm = state["alert_state_fsm"]
    prev_speed = state["speed"]
    prev_th_p1 = state["activation_threshold_p1"]
    prev_th_p2 = state["activation_threshold_p2"]

    def step_speed():
        """Moves the VMS2 speed limit one step toward the target speed every 15 seconds."""
        if state["speed"] == state["target"]:
            return
        current_speed_idx = speed_ladder.index(state["speed"])
        target_speed_idx = speed_ladder.index(state["target"])
        if current_speed_idx > target_speed_idx:
            state["speed"] = speed_ladder[current_speed_idx - 1]
        else:
            state["speed"] = speed_ladder[current_speed_idx + 1]

    def calibrate_thresholds():
        """Calibrates DN1B protection thresholds and fuzzy sets from pre-incident P1 speed."""
        if state["speed_P1_count"] > 0:
            base_speed = state["speed_P1_sum"] / state["speed_P1_count"]
        else:
            base_speed = FALLBACK_BASE_SPEED_KMH

        v_mid = 0.5 * base_speed
        state["v_low"] = round(v_mid * LOW_FACTOR, 2)
        state["v_high"] = round(v_mid * HIGH_FACTOR, 2)
        if state["mode"] == "fuzzy":
            state["sim_p1"] = build_fuzzy_sim(base_speed)
            state["sim_p2"] = build_fuzzy_sim(base_speed)
        print(
            f"\033[94m[dt_digital_twin]\033[0m [Sec {step:4d}] Auto-calibrated from P1 ({base_speed:.1f} km/h): "
            f"v_low={state['v_low']} km/h, v_high={state['v_high']} km/h"
        )

    if step <= SAMPLE_INTERVAL_S:
        v_mid = 0.5 * FALLBACK_BASE_SPEED_KMH
        state.update({
            "alert_state_fsm": "NORMAL",
            "cause": "NONE",
            "speed": 130.0,
            "target": 130.0,
            "rec_stopped": False,
            "activation_threshold_p1": 1,
            "activation_threshold_p2": 1,
            "prev_speed_P1": None,
            "prev_speed_P2": None,
            "speed_P1_sum": 0.0,
            "speed_P1_count": 0,
            "v_low": round(v_mid * LOW_FACTOR, 2),
            "v_high": round(v_mid * HIGH_FACTOR, 2),
        })

    if state["alert_state_fsm"] == "NORMAL" and data.get("speed_P1") is not None:
        state["speed_P1_sum"] += data["speed_P1"]
        state["speed_P1_count"] += 1

    j2_speed = data.get("j2_speed_kmh")
    j2_congested = (j2_speed is not None and j2_speed < 75.0)

    # 3-State Finite State Machine (FSM) transitions
    if state["alert_state_fsm"] == "NORMAL" and data.get("accident_active"):
        if data.get("j3_zero_flow_sec", 0) >= 30:
            calibrate_thresholds()
            target_spd = 30.0 if j2_congested else 90.0
            state.update({"alert_state_fsm": "INCIDENT_ACTIVE", "cause": "ZERO_FLOW_J3", "target": target_spd})
            step_speed()
        elif data.get("j2_shockwave_sec", 0) >= 15:
            calibrate_thresholds()
            state.update({"alert_state_fsm": "INCIDENT_ACTIVE", "cause": "SHOCKWAVE_J2", "target": 30.0})
            step_speed()
    elif state["alert_state_fsm"] == "INCIDENT_ACTIVE":
        if data.get("accident_cleared"):
            state["alert_state_fsm"] = "RECOVERY_STAGE"
            if data.get("j3_has_vehicle"):
                state.update({"rec_stopped": True, "target": 130.0})
                step_speed()
        else:
            state["target"] = 30.0 if j2_congested else 90.0
            step_speed()
    elif state["alert_state_fsm"] == "RECOVERY_STAGE":
        if not state["rec_stopped"]:
            if data.get("j3_has_vehicle"):
                state.update({"rec_stopped": True, "target": 130.0})
                step_speed()
        else:
            step_speed()
            if state["speed"] >= 130.0:
                state.update({"alert_state_fsm": "NORMAL", "cause": "NONE", "rec_stopped": False})

    vms1_active = state["alert_state_fsm"] in ("INCIDENT_ACTIVE", "RECOVERY_STAGE") and not (
        state["alert_state_fsm"] == "RECOVERY_STAGE" and state["rec_stopped"]
    )
    vms2_active = state["alert_state_fsm"] in ("INCIDENT_ACTIVE", "RECOVERY_STAGE")

    # Independent evaluation of DN1B sensors P1 and P2
    score_P1, score_P2 = NEUTRAL_SCORE, NEUTRAL_SCORE
    if data.get("speed_P1") is not None:
        delta_speed_P1 = (data["speed_P1"] - state["prev_speed_P1"]) if state["prev_speed_P1"] is not None else 0.0
        state["prev_speed_P1"] = data["speed_P1"]
        state["activation_threshold_p1"], score_P1 = eval_controller(
            state["mode"], state["sim_p1"], data["speed_P1"], delta_speed_P1,
            state["activation_threshold_p1"], state["v_low"], state["v_high"]
        )

    if data.get("speed_P2") is not None:
        delta_speed_P2 = (data["speed_P2"] - state["prev_speed_P2"]) if state["prev_speed_P2"] is not None else 0.0
        state["prev_speed_P2"] = data["speed_P2"]
        state["activation_threshold_p2"], score_P2 = eval_controller(
            state["mode"], state["sim_p2"], data["speed_P2"], delta_speed_P2,
            state["activation_threshold_p2"], state["v_low"], state["v_high"]
        )

    # Log only significant state transitions and VMS control updates
    eff_p1 = state["activation_threshold_p1"] if vms1_active else 0
    eff_p2 = state["activation_threshold_p2"] if vms1_active else 0
    if state["alert_state_fsm"] != prev_fsm:
        print(
            f"\033[94m[dt_digital_twin]\033[0m [Sec {step:4d}] FSM TRANSITION: {prev_fsm} -> {state['alert_state_fsm']} "
            f"(Cause: {state['cause']})"
        )

    if state["speed"] != prev_speed:
        print(
            f"\033[94m[dt_digital_twin]\033[0m [Sec {step:4d}] VMS2 SPEED LIMIT UPDATE: "
            f"{int(prev_speed)} km/h -> {int(state['speed'])} km/h (J2 speed={j2_speed} km/h)"
        )

    if vms1_active and state["activation_threshold_p1"] != prev_th_p1:
        print(
            f"\033[94m[dt_digital_twin]\033[0m [Sec {step:4d}] DN1B P1 DIVERSION SWITCH: "
            f"activation_threshold_p1={state['activation_threshold_p1']} "
            f"(speed_P1={data.get('speed_P1')} km/h, score={score_P1})"
        )

    if vms1_active and vms2_active and state["activation_threshold_p2"] != prev_th_p2:
        print(
            f"\033[94m[dt_digital_twin]\033[0m [Sec {step:4d}] DN1B P2 DIVERSION SWITCH: "
            f"activation_threshold_p2={state['activation_threshold_p2']} "
            f"(speed_P2={data.get('speed_P2')} km/h, score={score_P2})"
        )

 

    vms1_cmd = build_vms1_message(step, state["alert_state_fsm"], vms1_active, eff_p1, score_P1)
    vms2_cmd = build_vms2_message(
        step, state["alert_state_fsm"], vms1_active, vms2_active, eff_p2, state["speed"], score_P2
    )

    return {
        "trigger_cause": state["cause"],
        "vms1": vms1_cmd,
        "vms2": vms2_cmd,
    }
