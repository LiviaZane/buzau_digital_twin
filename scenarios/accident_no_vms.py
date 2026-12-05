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
# 1. SCENARIO CONFIGURATION (Select LOC = "J2" or "J3" | Open-Loop No VMS)
# ==============================================================================
LOC = os.environ.get("TWIN_LOC", "J2").upper()
USE_GUI = False

LOC_TAG = LOC.lower()
PRESET = ACCIDENT_PRESETS[LOC]
OUT_CSV = os.path.join(REPORTS_DIR, f"accident_{LOC_TAG}_no_vms.csv")
MFD_CSV = os.path.join(REPORTS_DIR, f"mfd_{LOC_TAG}_no_vms.csv")
TRIPINFO_XML = os.path.join(REPORTS_DIR, f"temp_tripinfo_{LOC_TAG}_no_vms.xml")


# ==============================================================================
# 2. MAIN SIMULATION LOOP
# ==============================================================================
def main():
    """Executes the unmitigated incident benchmark (No VMS) and exports results."""
    print(f"\n>>> STARTING SCENARIO: ACCIDENT_{LOC}_NO_VMS <<<")
    traci = start_sumo(TRIPINFO_XML, use_gui=USE_GUI)

    edge_len = traci.lane.getLength(f"{PRESET['edge']}_0")
    stop_pos = max(20.0, edge_len - PRESET["meters_from_end"])
    spawn_pos = max(5.0, stop_pos - PRESET["offset_no_vms"])

    corridor_km = get_corridor_length_km(traci)
    sensor_groups = init_sensors()
    mfd_rows = []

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

    traci.close()
    export_reports(TRIPINFO_XML, OUT_CSV, MFD_CSV, mfd_rows, sensor_groups, set())


if __name__ == "__main__":
    main()
