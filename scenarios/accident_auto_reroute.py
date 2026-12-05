import os
import sys

# Ensure project root is in sys.path so 'physical_twin' can be imported cleanly
PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if PROJECT_ROOT not in sys.path:
    sys.path.insert(0, PROJECT_ROOT)

from physical_twin.physical_twin import (
    REPORTS_DIR, ACCIDENT_PRESETS, ACCIDENT_START, ACCIDENT_END,
    start_sumo, get_corridor_length_km, init_sensors,
    spawn_accident, clear_accident, poll_induction_loops,
    sample_mfd, export_reports
)

# ==============================================================================
# 1. SCENARIO CONFIGURATION (Select LOC = "J2" or "J3" | Waze Official Routes)
# ==============================================================================
LOC = os.environ.get("TWIN_LOC", "J2").upper()
USE_GUI = False

LOC_TAG = LOC.lower()
PRESET = ACCIDENT_PRESETS[LOC]
OUT_CSV = os.path.join(REPORTS_DIR, f"accident_{LOC_TAG}_auto_reroute.csv")
MFD_CSV = os.path.join(REPORTS_DIR, f"mfd_{LOC_TAG}_auto_reroute.csv")
TRIPINFO_XML = os.path.join(REPORTS_DIR, f"temp_tripinfo_{LOC_TAG}_auto_reroute.xml")


# ==============================================================================
# 2. SCENARIO-SPECIFIC WAZE / GPS REROUTING LOGIC (Official Corridor Only)
# ==============================================================================
def evaluate_waze_official_routes(traci, vehicles_rerouted):
    """
    Compares live adapted travel times across ONLY the 3 official corridor routes
    (route_A7_South_North, route_diversion_J1_J3, route_diversion_J2_J3) and
    switches passenger cars to the fastest official diversion route if faster than A7.
    """
    e_a7 = traci.route.getEdges("route_A7_South_North")
    e_j1 = traci.route.getEdges("route_diversion_J1_J3")
    e_j2 = traci.route.getEdges("route_diversion_J2_J3")

    t_a7 = sum(traci.edge.getTraveltime(e) for e in e_a7)
    t_j1 = sum(traci.edge.getTraveltime(e) for e in e_j1)
    t_j2 = sum(traci.edge.getTraveltime(e) for e in e_j2)

    s_j1 = next((e for e in e_j1 if e not in e_a7), None)
    before_j1 = set(e_j1[:e_j1.index(s_j1)]) if s_j1 else set()

    s_j2 = next((e for e in e_j2 if e not in e_a7), None)
    before_j2 = set(e_j2[:e_j2.index(s_j2)]) if s_j2 else set()

    for vid in traci.vehicle.getIDList():
        if (
            vid.startswith("A7_South_North")
            and traci.vehicle.getTypeID(vid) == "passenger_car"
            and traci.vehicle.getRouteID(vid) == "route_A7_South_North"
        ):
            curr_edge = traci.vehicle.getRoadID(vid)
            if curr_edge in before_j1 and t_j1 < t_a7:
                traci.vehicle.setRouteID(vid, "route_diversion_J1_J3")
                traci.vehicle.setColor(vid, (180, 0, 255, 255))
                vehicles_rerouted.add(vid)
            elif curr_edge in before_j2 and t_j2 < t_a7:
                traci.vehicle.setRouteID(vid, "route_diversion_J2_J3")
                traci.vehicle.setColor(vid, (180, 0, 255, 255))
                vehicles_rerouted.add(vid)


# ==============================================================================
# 3. MAIN SIMULATION LOOP
# ==============================================================================
def main():
    """Executes the self-interested Waze/GPS benchmark restricted to official routes."""
    print(f"\n>>> STARTING SCENARIO: ACCIDENT_{LOC}_AUTO_REROUTE <<<")
    extra_args = [
        "--device.rerouting.probability", "0",
        "--device.rerouting.adaptation-interval", "15",
        "--device.rerouting.adaptation-steps", "18",
    ]
    traci = start_sumo(TRIPINFO_XML, use_gui=USE_GUI, extra_args=extra_args)

    edge_len = traci.lane.getLength(f"{PRESET['edge']}_0")
    stop_pos = max(20.0, edge_len - PRESET["meters_from_end"])
    spawn_pos = max(5.0, stop_pos - PRESET["offset_vms"])

    corridor_km = get_corridor_length_km(traci)
    sensor_groups = init_sensors()
    mfd_rows = []
    vehicles_rerouted = set()

    step = 0
    while traci.simulation.getMinExpectedNumber() > 0:
        traci.simulationStep()
        step = int(traci.simulation.getTime())

        if step == ACCIDENT_START:
            spawn_accident(traci, PRESET, stop_pos, spawn_pos)
        elif step == ACCIDENT_END:
            clear_accident(traci)

        poll_induction_loops(traci, sensor_groups)
        sample_mfd(traci, step, corridor_km, mfd_rows)

        if ACCIDENT_START <= step <= ACCIDENT_END and step % 60 == 0:
            evaluate_waze_official_routes(traci, vehicles_rerouted)

    traci.close()
    export_reports(TRIPINFO_XML, OUT_CSV, MFD_CSV, mfd_rows, sensor_groups, vehicles_rerouted)


if __name__ == "__main__":
    main()
