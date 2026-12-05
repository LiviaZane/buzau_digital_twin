import os
import sys

# Ensure project root is in sys.path so 'physical_twin' can be imported cleanly
PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if PROJECT_ROOT not in sys.path:
    sys.path.insert(0, PROJECT_ROOT)

from physical_twin.physical_twin import (
    REPORTS_DIR, start_sumo, get_corridor_length_km,
    init_sensors, poll_induction_loops, sample_mfd, export_reports
)

# ==============================================================================
# 1. SCENARIO CONFIGURATION (Free Traffic Baseline — No Accident, No VMS)
# ==============================================================================
USE_GUI = False
OUT_CSV = os.path.join(REPORTS_DIR, "free_traffic.csv")
MFD_CSV = os.path.join(REPORTS_DIR, "mfd_free_traffic.csv")
TRIPINFO_XML = os.path.join(REPORTS_DIR, "temp_tripinfo_free.xml")


# ==============================================================================
# 2. MAIN SIMULATION LOOP
# ==============================================================================
def main():
    """Executes the unperturbed baseline simulation and exports KPIs & MFD data."""
    print("\n>>> STARTING SCENARIO: FREE TRAFFIC (BASELINE) <<<")
    traci = start_sumo(TRIPINFO_XML, use_gui=USE_GUI)

    corridor_km = get_corridor_length_km(traci)
    sensor_groups = init_sensors()
    mfd_rows = []

    step = 0
    while traci.simulation.getMinExpectedNumber() > 0:
        traci.simulationStep()
        step = int(traci.simulation.getTime())

        poll_induction_loops(traci, sensor_groups)
        sample_mfd(traci, step, corridor_km, mfd_rows)

    traci.close()
    export_reports(TRIPINFO_XML, OUT_CSV, MFD_CSV, mfd_rows, sensor_groups, set())


if __name__ == "__main__":
    main()
