#!/usr/bin/env python3

from __future__ import annotations

import argparse
import pathlib
import sys
import time
import math

PROJECT_PYTHON_ROOT = pathlib.Path(__file__).resolve().parents[1]
if str(PROJECT_PYTHON_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_PYTHON_ROOT))

import ifoc
import ifoc.vofa_server as vofa

try:
    from rich.live import Live
    from rich.table import Table
except ModuleNotFoundError as exc:
    raise SystemExit("rich is required to run this demo. Install it with: python3 -m pip install rich") from exc


LOW_PASS_CUTOFF_HZ = 100.0


def build_motor_table(system: ifoc.System) -> Table:
    table = Table(title="iFOC Motors", expand=True)
    table.add_column("ID", justify="right")
    table.add_column("Name")
    table.add_column("Single Round [rad]", justify="right")
    table.add_column("Velocity [rpm]", justify="right")
    table.add_column("Q Axis [A]", justify="right")

    motors = sorted(system.motors, key=lambda item: item.node_id)
    if not motors:
        table.add_row("-", "No motors", "-", "-", "-")
        return table

    for motor in motors:
        table.add_row(
            str(motor.node_id),
            motor.name,
            f"{motor.state.output_multi_round_rad:.6f}",
            f"{motor.state.output_velocity_rpm:.3f}",
            f"{motor.state.q_axis_current:.3f}",
        )

    return table


def main() -> int:
    parser = argparse.ArgumentParser(description="Minimal iFOC backend client demo")
    parser.add_argument("--node-id", type=int, default=None)
    parser.add_argument("--set-vel-target", type=float, default=None)
    parser.add_argument("--set-ref-frame", action="store_true")
    args = parser.parse_args()

    system = ifoc.connect()
    vofa.start()

    try:
        system.list_motors()

        motor = system.get_motor_by_node_id(10)
        if motor:
            while True:
                vofa.set(0, math.degrees(motor.state.output_multi_round_rad))
                vofa.set(1, math.degrees(motor.state.output_single_round_rad))
                vofa.set(2, motor.state.output_torque_nm)
                vofa.send()
                time.sleep(0.001)

        # master = system.get_motor_by_node_id(10)
        # slave_1 = system.get_motor_by_node_id(1)
        # slave_2 = system.get_motor_by_node_id(2)
        # slave_3 = system.get_motor_by_node_id(3)
        # slave_4 = system.get_motor_by_node_id(4)

        # if master and slave_1 and slave_2 and slave_3 and slave_4:

        #     master.set_ref_frame(ifoc.Ref.OUTPUT, ifoc.TorqueUnit.AMP, ifoc.SpeedUnit.RPM, ifoc.PosUnit.DEG)
        #     slave_1.set_ref_frame(ifoc.Ref.OUTPUT, ifoc.TorqueUnit.AMP, ifoc.SpeedUnit.RPM, ifoc.PosUnit.DEG)
        #     slave_2.set_ref_frame(ifoc.Ref.OUTPUT, ifoc.TorqueUnit.AMP, ifoc.SpeedUnit.RPM, ifoc.PosUnit.DEG)
        #     slave_3.set_ref_frame(ifoc.Ref.OUTPUT, ifoc.TorqueUnit.AMP, ifoc.SpeedUnit.RPM, ifoc.PosUnit.DEG)
        #     slave_4.set_ref_frame(ifoc.Ref.OUTPUT, ifoc.TorqueUnit.AMP, ifoc.SpeedUnit.RPM, ifoc.PosUnit.DEG)
        #     master.set_motor_state(6)
        #     slave_1.set_motor_state(6)
        #     slave_2.set_motor_state(6)
        #     slave_3.set_motor_state(6)
        #     slave_4.set_motor_state(6)
        #     time.sleep(0.01)
        #     tau = 1.0 / (2.0 * math.pi * LOW_PASS_CUTOFF_HZ)
        #     filtered_master_multi_round = master.state.output_multi_round_rad
        #     last_filtered_master_multi_round = filtered_master_multi_round
        #     last_filter_time = time.monotonic()
        #     master.set_torque_target(0.0)
        #     time.sleep(0.01)
        #     while True:
        #         now = time.monotonic()
        #         dt = now - last_filter_time
        #         last_filter_time = now
        #         if dt < 0.0:
        #             dt = 0.0

        #         raw_master_multi_round = master.state.output_multi_round_rad
        #         alpha = dt / (tau + dt) if dt > 0.0 else 0.0
        #         filtered_master_multi_round += alpha * (
        #             raw_master_multi_round - filtered_master_multi_round
        #         )

        #         diff = filtered_master_multi_round - last_filtered_master_multi_round
        #         last_filtered_master_multi_round = filtered_master_multi_round
        #         vofa.set(0, filtered_master_multi_round)
        #         vofa.send()
        #         slave_1.set_pos_target(math.degrees(diff), 0, 0, True, False, False)
        #         slave_2.set_pos_target(math.degrees(diff) * 6, 0, 0, True, False, False)
        #         slave_3.set_pos_target(math.degrees(diff) * 6, 0, 0, True, False, False)
        #         slave_4.set_pos_target(math.degrees(diff), 0, 0, True, False, False)
        #         time.sleep(0.002)

        # if args.node_id is not None:
        #     motor = system.get_motor_by_node_id(args.node_id)
        #     if motor is None:
        #         raise RuntimeError(f"node {args.node_id} not found")

        #     if args.set_ref_frame:
        #         ok = motor.set_ref_frame(reference=2, torque_unit=True, speed_unit=3, pos_unit=0)
        #         if not ok:
        #             raise RuntimeError("set_ref_frame failed")

        #     if args.set_vel_target is not None:
        #         motor.set_vel_target(target=args.set_vel_target, torque_pu=0, torque_ff=False)

        # refresh_rate = 100.0
        # with Live(build_motor_table(system), refresh_per_second=refresh_rate, screen=False) as live:
        #     while True:
        #         live.update(build_motor_table(system))
        #         time.sleep(1.0 / refresh_rate)
    except KeyboardInterrupt:
        pass
    finally:
        # master = system.get_motor_by_node_id(10)
        # slave_1 = system.get_motor_by_node_id(1)
        # slave_2 = system.get_motor_by_node_id(2)
        # slave_3 = system.get_motor_by_node_id(3)
        # slave_4 = system.get_motor_by_node_id(4)

        # if master and slave_1 and slave_2 and slave_3 and slave_4:
        #     master.set_motor_state(0)
        #     slave_1.set_motor_state(0)
        #     slave_2.set_motor_state(0)
        #     slave_3.set_motor_state(0)
        #     slave_4.set_motor_state(0)
        system.close()
        vofa.stop()

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
