"""One console session: a connected backend and at most one flight at a time.

A flight is Chris's production flight program (experiments/run_flight.py):
his takeoff from the ground, the chosen reference (fixed hover or circle),
landing, safety envelope and landing check, run by his UniversalRunner and
logged by his FlightLogger. Only the controller (the student's file) and the
backend change.
"""
from __future__ import annotations

import contextlib
import dataclasses
import importlib.util
import io
import sys
import threading
import time
import traceback
from collections import deque
from pathlib import Path

from .backends import BACKENDS, make_backend, state_to_dict

REFERENCES = {
    'fixed-hover': 'Fixed hover: take off to 0.3 m, hover, land',
    'circular': 'Circle: take off, fly a circle, land',
}
BUILTIN_CONTROLLER = 'chris_pid'


class _LineSink(io.TextIOBase):
    """Collects print() output of the flight thread for the console's log panel."""

    def __init__(self, session):
        self._session = session
        self._buf = ''

    def write(self, text):
        sys.__stdout__.write(text)
        self._buf += text
        while '\n' in self._buf:
            line, self._buf = self._buf.split('\n', 1)
            if line.strip():
                self._session.log(line.strip())
        return len(text)


class _LandableProgram:
    """Wraps the flight program: records reference/command and ends the run on request."""

    def __init__(self, program):
        self._program = program
        self.land_requested = False
        self.abort_reason = None
        self.last_reference = None
        self.last_command = None
        self.phase = 'WAITING'

    def __getattr__(self, name):          # report_initialization_states, diagnostics, ...
        return getattr(self._program, name)

    def initialize(self, initial_state, start_time):
        self._program.initialize(initial_state, start_time)

    def is_complete(self, current_time):
        if self.abort_reason:
            raise RuntimeError(self.abort_reason)
        if self.land_requested:
            return True
        return self._program.is_complete(current_time)

    def get_phase_name(self, current_time):
        if self.land_requested:
            self.phase = 'LAND_REQUESTED'
        else:
            self.phase = self._program.get_phase_name(current_time)
        return self.phase

    def update(self, state, current_time, dt):
        reference, command = self._program.update(state, current_time, dt)
        self.last_reference, self.last_command = reference, command
        return reference, command


class _SessionAdapter:
    """Command adapter wrapper: 'land now' hands control to the built-in commander."""

    def __init__(self, adapter, backend, program):
        self._adapter, self._backend, self._program = adapter, backend, program

    def send(self, command):
        self._adapter.send(command)

    def stop(self):
        if self._program.land_requested and not self._program.abort_reason:
            self._backend.hand_back()
            time.sleep(0.2)
            self._backend.land()
            # wait until the built-in landing is done before cutting thrust
            ground_z = None
            initial = getattr(self._program, '_initial_state', None)
            if initial is not None:
                ground_z = float(initial.position[2])
            deadline = time.monotonic() + 8.0
            time.sleep(1.0)
            while time.monotonic() < deadline:
                try:
                    state, _ = self._backend.telemetry()
                except Exception:
                    break
                height = float(state.position[2]) - (ground_z if ground_z is not None else 0.0)
                if height < 0.03 and abs(float(state.velocity[2])) < 0.05:
                    break
                time.sleep(0.1)
            time.sleep(0.5)
        self._adapter.stop()


class FlightSession:
    def __init__(self, framework_root: Path, controllers_dir: Path, runs_dir: Path,
                 cf_name: str = 'cf231'):
        self.framework_root = framework_root
        self.controllers_dir = controllers_dir
        self.runs_dir = runs_dir
        self.cf_name = cf_name
        self.backend = None
        self._lock = threading.RLock()
        self._events = deque(maxlen=300)
        self._event_seq = 0
        self._flight_thread = None
        self._program = None
        self.flight = {'status': 'idle', 'message': '', 'run_dir': None, 'controller': None,
                       'reference': None, 'started': None}

    # ---- log ----------------------------------------------------------------
    def log(self, line: str) -> None:
        with self._lock:
            self._event_seq += 1
            self._events.append((self._event_seq, time.strftime('%H:%M:%S'), line))

    def events_since(self, seq: int):
        with self._lock:
            return [e for e in self._events if e[0] > seq]

    # ---- options --------------------------------------------------------------
    def list_controllers(self):
        items = [{'id': BUILTIN_CONTROLLER, 'label': "Chris's cascaded PID (stage 5 gains)",
                  'file': None}]
        for path in sorted(self.controllers_dir.glob('*.py')):
            if path.name.startswith('_'):
                continue
            first = ''
            try:
                text = path.read_text(encoding='utf-8')
                if text.lstrip().startswith(('"""', "'''")):
                    first = text.lstrip()[3:].split('\n', 1)[0].strip().rstrip('"\'.')
            except OSError:
                pass
            items.append({'id': path.stem, 'label': first or path.stem, 'file': str(path)})
        return items

    def options(self):
        return {
            'backends': [{'id': k, **v} for k, v in BACKENDS.items()],
            'controllers': self.list_controllers(),
            'references': [{'id': k, 'label': v} for k, v in REFERENCES.items()],
            'controllers_dir': str(self.controllers_dir),
        }

    # ---- connection ---------------------------------------------------------
    def connect(self, name: str) -> None:
        with self._lock:
            if self.is_flying():
                raise RuntimeError('a flight is running')
            self.disconnect()
            backend = make_backend(name, self.cf_name)
            backend.connect()
            self.backend = backend
        self.log(f'Connected: {BACKENDS[name]["label"]}')

    def disconnect(self) -> None:
        with self._lock:
            if self.backend is not None:
                if self.is_flying():
                    raise RuntimeError('a flight is running')
                try:
                    self.backend.close()
                finally:
                    self.log(f'Disconnected: {self.backend.name}')
                    self.backend = None

    def is_flying(self) -> bool:
        return self._flight_thread is not None and self._flight_thread.is_alive()

    # ---- controllers --------------------------------------------------------
    def load_controller(self, controller_id: str, hover_thrust: float):
        if controller_id == BUILTIN_CONTROLLER:
            from velocity_control_framework.controllers import (
                OuterLoopPIDConfig, OuterLoopPIDController)
            base = OuterLoopPIDConfig.stage5_hardware_candidate()
            lo = base.equilibrium_thrust - base.min_thrust
            hi = base.max_thrust - base.equilibrium_thrust
            config = dataclasses.replace(base, equilibrium_thrust=hover_thrust,
                                         min_thrust=max(0.0, hover_thrust - lo),
                                         max_thrust=min(1.0, hover_thrust + hi))
            return OuterLoopPIDController(config)
        path = self.controllers_dir / f'{controller_id}.py'
        if not path.is_file():
            raise FileNotFoundError(f'controller file not found: {path}')
        spec = importlib.util.spec_from_file_location(f'student_controller_{controller_id}_{time.time_ns()}', path)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)          # fresh load: picks up the student's latest edits
        if not hasattr(module, 'make_controller'):
            raise AttributeError(f'{path.name} must define make_controller(hover_thrust)')
        controller = module.make_controller(hover_thrust=hover_thrust)
        for method in ('reset', 'update'):
            if not callable(getattr(controller, method, None)):
                raise TypeError(f'the controller from {path.name} has no {method}() method')
        return controller

    def check_controller(self, controller_id: str, hover_thrust: float):
        """Load the controller and run one update on a hovering state, without flying."""
        import numpy as np
        from velocity_control_framework.interfaces import BodyRateThrustCommand, DroneState, Reference
        controller = self.load_controller(controller_id, hover_thrust)
        controller.reset()
        state = DroneState(position=np.array([0.0, 0.0, 0.3]), velocity=np.zeros(3), roll=0.0,
                           pitch=0.0, yaw=0.0, timestamp=time.monotonic(), p=0.0, q=0.0, r=0.0)
        reference = Reference(position=np.array([0.0, 0.0, 0.3]), velocity=np.zeros(3),
                              yaw=0.0, yaw_rate=0.0, timestamp=time.monotonic())
        command = controller.update(state, reference, 0.02)
        if not isinstance(command, BodyRateThrustCommand):
            raise TypeError(f'update() must return BodyRateThrustCommand, got {type(command).__name__}')
        return {'roll_rate': command.roll_rate, 'pitch_rate': command.pitch_rate,
                'yaw_rate': command.yaw_rate, 'thrust': command.thrust}

    # ---- flight -------------------------------------------------------------
    def fly(self, controller_id: str, reference: str, hover_thrust: float) -> None:
        with self._lock:
            if self.backend is None:
                raise RuntimeError('connect first')
            if self.is_flying():
                raise RuntimeError('a flight is already running')
            if reference not in REFERENCES:
                raise ValueError(f'unknown reference {reference!r}')
            if not 0.05 <= hover_thrust <= 0.95:
                raise ValueError('hover thrust must be between 0.05 and 0.95')
            controller = self.load_controller(controller_id, hover_thrust)
            self.flight = {'status': 'starting', 'message': '', 'run_dir': None,
                           'controller': controller_id, 'reference': reference,
                           'started': time.time()}
            self._flight_thread = threading.Thread(
                target=self._run_flight, args=(controller, controller_id, reference, hover_thrust),
                name='flight', daemon=True)
            self._flight_thread.start()

    def _run_flight(self, controller, controller_id, reference, hover_thrust):
        from experiments.run_flight import ProductionFlightProgram
        from velocity_control_framework.logger import FlightLogger, RunConfiguration
        from velocity_control_framework.runner import UniversalRunner, UniversalRunnerConfig
        backend = self.backend
        program = ProductionFlightProgram(controller, reference)
        if backend.supervisor_status is not None:
            program.supervisor_status = backend.supervisor_status
        wrapped = _LandableProgram(program)
        self._program = wrapped
        config = getattr(controller, 'config', None)
        logger = FlightLogger(RunConfiguration(
            experiment_name='testbed-console',
            reference_type=reference,
            reference_configuration={'safety': dataclasses.asdict(program.safety)},
            controller_type=controller_id,
            parameter_set=f'hover_thrust_{hover_thrust:.3f}',
            controller_configuration=(dataclasses.asdict(config)
                                      if dataclasses.is_dataclass(config) else {}),
            target_control_frequency_hz=UniversalRunnerConfig().control_frequency_hz,
            hardware=f'{BACKENDS[backend.name]["label"]} ({self.cf_name})',
            state_estimation_source=('demo drone exact state' if backend.name == 'demo' else
                                     'Crazyswarm2 /odom' + ('' if backend.name == 'sim' else ' + /rates')),
        ), root=self.runs_dir)
        self.flight.update(run_dir=logger.directory.name, status='flying')
        self.log(f'Flight started: {controller_id}, {reference}, hover thrust {hover_thrust:.3f}')

        def disarm():
            backend.disarm()

        def emergency():
            backend.emergency()

        runner = UniversalRunner(
            state_provider=backend.make_provider(),
            command_adapter=_SessionAdapter(backend.make_adapter(), backend, wrapped),
            flight_program=wrapped,
            arm=backend.request_arming, disarm=disarm, emergency_stop=emergency,
            config=UniversalRunnerConfig(), log_callback=None, run_logger=logger)
        status, message = 'completed', ''
        try:
            with contextlib.redirect_stdout(_LineSink(self)):
                runner.run()
            if wrapped.land_requested:
                status, message = 'landed', 'Landed on request (built-in landing)'
            elif program.estimated_landing_confirmed:
                status, message = 'completed', 'Flight complete, landing check passed'
        except BaseException as error:            # noqa: BLE001 - report every failure to the UI
            status = 'aborted' if wrapped.abort_reason else 'failed'
            message = wrapped.abort_reason or f'{type(error).__name__}: {error}'
            self.log('Flight ended: ' + message)
            sys.__stdout__.write(traceback.format_exc())
        self.flight.update(status=status, message=message)
        self.log(f'Flight {status}. Log: {logger.directory.name}')

    def land_now(self) -> None:
        if not self.is_flying() or self._program is None:
            if self.backend is not None:
                self.backend.land()
                self.log('Land requested (built-in commander)')
            return
        self._program.land_requested = True
        self.flight['status'] = 'landing'
        self.log('Land requested: handing control to the built-in commander')

    def emergency(self) -> None:
        if self._program is not None and self.is_flying():
            self._program.abort_reason = 'Emergency stop pressed'
        if self.backend is not None:
            self.backend.emergency()
        self.log('EMERGENCY STOP: motors off')

    def reset_demo(self) -> None:
        if self.backend is not None and self.backend.name == 'demo' and not self.is_flying():
            self.backend.reset()
            self.log('Demo drone reset to the ground')

    # ---- telemetry ----------------------------------------------------------
    def telemetry(self):
        out = {'t': time.time(), 'backend': self.backend.name if self.backend else None,
               'flight': dict(self.flight), 'flying': self.is_flying()}
        if self.backend is None:
            return out
        try:
            state, extra = self.backend.telemetry()
            out['state'] = state_to_dict(state)
            out.update(extra)
        except Exception as error:               # noqa: BLE001
            out['state_error'] = str(error)
        program = self._program
        if program is not None and self.is_flying():
            out['phase'] = program.phase
            ref, cmd = program.last_reference, program.last_command
            if ref is not None:
                out['ref'] = [float(v) for v in ref.position]
            if cmd is not None:
                import math
                out['cmd'] = {'rates_deg': [math.degrees(cmd.roll_rate), math.degrees(cmd.pitch_rate),
                                            math.degrees(cmd.yaw_rate)], 'thrust': float(cmd.thrust)}
        return out
