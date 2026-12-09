"""Run Chris's production flight (experiments/run_flight.py) through Crazyswarm2.

Same controller, configuration, references, safety checks, runner and logger as
``python -m experiments.run_flight``; only the backend changes:

    --backend sim    Crazyswarm2 simulator (patched; numpy or MuJoCo physics)
    --backend cpp    real drone through Crazyswarm2's C++ server
    --backend cflib  real drone or CrazySim through Crazyswarm2's cflib server

Copy into drone-control-framework/experiments/ and run from the repository root
with ROS's Python (not the .venv), with the Crazyswarm2 server running
(config: testbed_rate.yaml):

    python3 -m experiments.run_flight_crazyswarm2 --backend sim --reference circular \
        --equilibrium-thrust 0.663 --execute
    python3 -m experiments.run_flight_crazyswarm2 --backend cpp --reference fixed-hover --execute

Without --execute, it only prints the selected setup.
"""
from __future__ import annotations

import argparse
from dataclasses import asdict, replace

from experiments.run_flight import (
    CIRCULAR_REFERENCE,
    CONFIGURATION_NAME,
    CONTROLLER_NAME,
    FIXED_HOVER_REFERENCE,
    ProductionFlightProgram,
    _log_step,
    _print_selection,
    select_configuration,
)
from velocity_control_framework.controllers import OuterLoopPIDController
from velocity_control_framework.interfaces import BodyRateThrustCommand, DroneState, Reference
from velocity_control_framework.logger import FlightLogger, RunConfiguration
from velocity_control_framework.runner import UniversalRunner, UniversalRunnerConfig

from velocity_control_framework.backends.crazyswarm2_command_adapter import Crazyswarm2CommandAdapter
from velocity_control_framework.backends.crazyswarm2_connection import Crazyswarm2Connection
from velocity_control_framework.backends.crazyswarm2_state_provider import Crazyswarm2StateProvider


def build_program(reference: str, backend: str, equilibrium_thrust: float | None):
    config = select_configuration(CONFIGURATION_NAME)
    if equilibrium_thrust is not None:
        # Only the hover point moves; the thrust band keeps the hardware width.
        lo = config.equilibrium_thrust - config.min_thrust
        hi = config.max_thrust - config.equilibrium_thrust
        config = replace(config, equilibrium_thrust=equilibrium_thrust,
                         min_thrust=max(0.0, equilibrium_thrust - lo),
                         max_thrust=min(1.0, equilibrium_thrust + hi))
    controller = OuterLoopPIDController(config)
    program = ProductionFlightProgram(controller, reference)
    return config, program


def build_runner(conn: Crazyswarm2Connection, program: ProductionFlightProgram,
                 run_logger: FlightLogger | None) -> UniversalRunner:
    if conn.backend != 'sim':
        program.supervisor_status = conn.supervisor_status
    adapter = Crazyswarm2CommandAdapter(conn)

    def disarm() -> None:
        adapter.stop()
        conn.arm(False)

    def emergency() -> None:
        adapter.stop()
        conn.emergency()

    return UniversalRunner[DroneState, Reference, BodyRateThrustCommand](
        state_provider=Crazyswarm2StateProvider(conn),
        command_adapter=adapter,
        flight_program=program,
        arm=conn.request_arming,
        disarm=disarm,
        emergency_stop=emergency,
        config=UniversalRunnerConfig(),
        log_callback=_log_step,
        run_logger=run_logger,
    )


def run_configuration(program: ProductionFlightProgram, conn: Crazyswarm2Connection) -> RunConfiguration:
    where = 'simulator' if conn.backend == 'sim' else 'real drone'
    return RunConfiguration(
        experiment_name='production-flight-crazyswarm2',
        reference_type=program.reference_name,
        reference_configuration={'safety': asdict(program.safety)},
        controller_type=CONTROLLER_NAME,
        parameter_set=CONFIGURATION_NAME,
        controller_configuration=asdict(program.controller.config),
        target_control_frequency_hz=UniversalRunnerConfig().control_frequency_hz,
        hardware=f'Crazyswarm2 {conn.backend} backend ({where}, {conn.cf_name})',
        state_estimation_source=('simulator exact state via /odom' if conn.backend == 'sim'
                                 else 'Crazyflie onboard estimate via Crazyswarm2 /odom + /rates'),
    )


def main(argv: list[str] | None = None) -> None:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--backend', choices=('sim', 'cpp', 'cflib'), required=True)
    ap.add_argument('--cf', default='cf231')
    ap.add_argument('--reference', choices=(FIXED_HOVER_REFERENCE, CIRCULAR_REFERENCE),
                    default=FIXED_HOVER_REFERENCE)
    ap.add_argument('--equilibrium-thrust', type=float, default=None,
                    help='override the hover thrust (normalized). Needed in simulation: '
                         'numpy physics 0.788, MuJoCo 0.663. Leave unset on the real drone.')
    ap.add_argument('--execute', action='store_true')
    args = ap.parse_args(argv)

    if args.backend != 'sim' and args.equilibrium_thrust is not None:
        print('[WARN] --equilibrium-thrust overrides the hardware-tuned value on a real drone')
    config, program = build_program(args.reference, args.backend, args.equilibrium_thrust)
    _print_selection(config, args.reference, program.safety)
    print(f'[BACKEND] Crazyswarm2 {args.backend} ({args.cf})')
    if not args.execute:
        print('[STATUS] inspection_only; nothing was sent')
        return

    conn = Crazyswarm2Connection(args.cf, backend=args.backend)
    try:
        run_logger = FlightLogger(run_configuration(program, conn))
        print(f'[LOG] {run_logger.directory.resolve()}')
        build_runner(conn, program, run_logger).run()
    finally:
        conn.close()
    if program.estimated_landing_confirmed:
        print('[STATUS] SUCCESS; estimated landing criteria satisfied')


if __name__ == '__main__':
    main()
