import os
import csv
import xml.etree.ElementTree as ET


def sample_mfd(traci, step, corridor_km, mfd_rows):
    """
    Samples network-wide density k (veh/km) and flow q (veh/h) every 60 seconds
    along the South -> North corridor (A7 + DN1B) for MFD hysteresis analysis.
    """
    if step > 0 and step % 60 == 0 and corridor_km > 0:
        sn_vehicles = [
            v for v in traci.vehicle.getIDList()
            if not v.startswith("accident_veh_")
            and (v.startswith("A7_South_North") or v.startswith("DN1B_South_North"))
        ]
        vehicle_count = len(sn_vehicles)
        density_k = vehicle_count / corridor_km
        mean_speed = (
            (sum(traci.vehicle.getSpeed(v) * 3.6 for v in sn_vehicles) / vehicle_count)
            if vehicle_count > 0
            else 0.0
        )
        mfd_rows.append([step, round(density_k, 3), round(density_k * mean_speed, 2)])


def export_reports(
    tripinfo_xml,
    out_csv,
    mfd_csv,
    mfd_rows,
    sensor_groups,
    vehicles_rerouted,
    sensors_15s_csv=None,
    dn1b_15s_rows=None,
):
    """
    Parses SUMO tripinfo XML outputs, prints corridor summary metrics and last-vehicle
    exit timestamps, converts fuel mass (mg) to Liters, and exports all scenario CSVs
    (summary report, MFD trajectory, and optional 15-second DN1B sensor time series).
    """
    if mfd_rows:
        with open(mfd_csv, "w", newline="", encoding="utf-8") as f:
            csv.writer(f).writerows([["Time_s", "Density_k_veh_km", "Flow_q_veh_h"]] + mfd_rows)

    if sensors_15s_csv and dn1b_15s_rows is not None:
        with open(sensors_15s_csv, "w", newline="", encoding="utf-8") as f:
            csv.writer(f).writerows(
                [["Time_Interval_s", "DN1B_P1_Speed_kmh", "DN1B_P2_Speed_kmh"]] + dn1b_15s_rows
            )

    buckets = {
        key: {
            "name": name, "dir": direction, "cnt": 0,
            "spd": [], "dur": [], "loss": [],
            "nox": 0.0, "co2": 0.0, "fuel": 0.0,
        }
        for key, name, direction in [
            ("A7_SN", "A7", "South -> North"),
            ("A7_ONLY", "A7_Only", "South -> North"),
            ("A7_RER", "A7_Rerouted", "South -> North"),
            ("A7_NS", "A7", "North -> South"),
            ("DN1B_SN", "DN1B", "South -> North"),
            ("DN1B_NS", "DN1B", "North -> South"),
        ]
    }

    last_a7_only_exit = None
    last_rerouted_exit = None
    last_dn1b_sn_exit = None
    last_dn1b_ns_exit = None

    for _, elem in ET.iterparse(tripinfo_xml, events=("end",)):
        if elem.tag == "tripinfo":
            vid = elem.get("id", "")
            if vid and not vid.startswith("accident_veh_"):
                duration_s = float(elem.get("duration"))
                distance_m = float(elem.get("routeLength"))
                time_loss_s = float(elem.get("timeLoss"))
                arrival = float(elem.get("arrival"))
                speed_kmh = (distance_m / duration_s) * 3.6 if duration_s > 0 else 0.0

                emissions_elem = elem.find("emissions")
                if emissions_elem is not None:
                    pollutants_mg = sum(
                        float(emissions_elem.get(x, 0.0)) for x in ("CO_abs", "NOx_abs", "HC_abs", "PMx_abs")
                    )
                    co2_mg = float(emissions_elem.get("CO2_abs", 0.0))
                    fuel_mg = float(emissions_elem.get("fuel_abs", 0.0))
                else:
                    pollutants_mg = 0.0
                    co2_mg = 0.0
                    fuel_mg = 0.0

                if vid.startswith("A7_South_North"):
                    if vid in vehicles_rerouted:
                        keys = ["A7_SN", "A7_RER"]
                        if last_rerouted_exit is None or arrival > last_rerouted_exit[0]:
                            last_rerouted_exit = (arrival, vid)
                    else:
                        keys = ["A7_SN", "A7_ONLY"]
                        if last_a7_only_exit is None or arrival > last_a7_only_exit[0]:
                            last_a7_only_exit = (arrival, vid)
                elif vid.startswith("A7_North_South"):
                    keys = ["A7_NS"]
                elif vid.startswith("DN1B_South_North"):
                    keys = ["DN1B_SN"]
                    if last_dn1b_sn_exit is None or arrival > last_dn1b_sn_exit[0]:
                        last_dn1b_sn_exit = (arrival, vid)
                elif vid.startswith("DN1B_North_South"):
                    keys = ["DN1B_NS"]
                    if last_dn1b_ns_exit is None or arrival > last_dn1b_ns_exit[0]:
                        last_dn1b_ns_exit = (arrival, vid)
                else:
                    keys = []

                for key in keys:
                    bucket = buckets[key]
                    bucket["cnt"] += 1
                    bucket["spd"].append(speed_kmh)
                    bucket["dur"].append(duration_s)
                    bucket["loss"].append(time_loss_s)
                    bucket["nox"] += pollutants_mg
                    bucket["co2"] += co2_mg
                    bucket["fuel"] += fuel_mg
            elem.clear()

    if os.path.exists(tripinfo_xml):
        os.remove(tripinfo_xml)

    print("\n" + "=" * 120)
    print(f"{'Group':<12} | {'Direction':<15} | {'Veh.':<6} | {'Avg.V':<8} | {'Time':<9} | {'Loss':<9} | {'Cong.':<7} | {'CO2(kg)':<9} | {'Fuel(L)'}")
    print("-" * 120)

    csv_rows = []
    for key in ("A7_SN", "A7_ONLY", "A7_RER", "A7_NS", "DN1B_SN", "DN1B_NS"):
        bucket = buckets[key]
        if bucket["cnt"] > 0:
            avg_speed = sum(bucket["spd"]) / bucket["cnt"]
            min_speed = min(bucket["spd"])
            avg_time_min = (sum(bucket["dur"]) / bucket["cnt"]) / 60.0
            avg_loss_min = (sum(bucket["loss"]) / bucket["cnt"]) / 60.0
            congestion_pct = (avg_loss_min / avg_time_min) * 100.0 if avg_time_min > 0 else 0.0
            pollutants_kg = bucket["nox"] / 1e6
            co2_kg = bucket["co2"] / 1e6
            fuel_liters = bucket["fuel"] / 740000.0
            print(
                f"{bucket['name']:<12} | {bucket['dir']:<15} | {bucket['cnt']:<6} | "
                f"{avg_speed:5.1f}km/h | {avg_time_min:5.1f}min | {avg_loss_min:5.1f}min | "
                f"{congestion_pct:5.1f}% | {co2_kg:8.1f} | {fuel_liters:7.1f}"
            )
            csv_rows.append([
                "General", bucket["name"], bucket["dir"], bucket["cnt"],
                round(avg_speed, 1), round(min_speed, 1), round(avg_time_min, 1),
                round(avg_loss_min, 1), round(congestion_pct, 1),
                round(pollutants_kg, 2), round(co2_kg, 1), round(fuel_liters, 1),
            ])

    for sensor_data in sensor_groups.values():
        veh_count = len(sensor_data["veh_ids"])
        avg_speed = sum(sensor_data["speeds"]) / len(sensor_data["speeds"]) if sensor_data["speeds"] else 0.0
        csv_rows.append([
            "Sensor", sensor_data["name"], "South -> North", veh_count, round(avg_speed, 1),
            "", "", "", "", "", "", ""
        ])

    print("-" * 120)
    print("LAST VEHICLE EXIT TIMESTAMPS:")
    if last_a7_only_exit is not None:
        sec_val = int(last_a7_only_exit[0])
        print(f"  Last vehicle ONLY on A7 (S->N)   : Sec {sec_val} (ID: {last_a7_only_exit[1]})")
        csv_rows.append(["Exit_Timestamp", "Last Vehicle - A7 Only", "South -> North", sec_val, "", "", round(sec_val / 60.0, 1), "", "", "", "", ""])
    if last_rerouted_exit is not None:
        sec_val = int(last_rerouted_exit[0])
        print(f"  Last REROUTED vehicle (S->N)     : Sec {sec_val} (ID: {last_rerouted_exit[1]})")
        csv_rows.append(["Exit_Timestamp", "Last Vehicle - A7 Rerouted", "South -> North", sec_val, "", "", round(sec_val / 60.0, 1), "", "", "", "", ""])
    if last_dn1b_sn_exit is not None:
        sec_val = int(last_dn1b_sn_exit[0])
        print(f"  Last local DN1B vehicle (S->N)   : Sec {sec_val} (ID: {last_dn1b_sn_exit[1]})")
        csv_rows.append(["Exit_Timestamp", "Last Vehicle - DN1B Local", "South -> North", sec_val, "", "", round(sec_val / 60.0, 1), "", "", "", "", ""])
    if last_dn1b_ns_exit is not None:
        sec_val = int(last_dn1b_ns_exit[0])
        print(f"  Last local DN1B vehicle (N->S)   : Sec {sec_val} (ID: {last_dn1b_ns_exit[1]})")
        csv_rows.append(["Exit_Timestamp", "Last Vehicle - DN1B Local", "North -> South", sec_val, "", "", round(sec_val / 60.0, 1), "", "", "", "", ""])
    print("=" * 120)

    with open(out_csv, "w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow([
            "Category", "Road_or_Sensor", "Direction", "Vehicles", "Avg_Speed_kmh", "Min_Speed_kmh",
            "Avg_Time_min", "Time_Loss_min", "Congestion_pct", "Pollutants_kg", "CO2_kg", "Fuel_L",
        ])
        writer.writerows(csv_rows)
    print(f"\n")
    print(f"\033[92m[dt_physical_twin]\033[0m Report saved to '{out_csv}' (Rerouted: {len(vehicles_rerouted)} cars).\n")
