"""Local web server for the console. Python standard library only."""
from __future__ import annotations

import csv
import json
import math
import mimetypes
import traceback
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

WEB = Path(__file__).parent / 'web'
PLOT_COLUMNS = ['elapsed_s', 'phase',
                'estimated_position_x_m', 'estimated_position_y_m', 'estimated_position_z_m',
                'reference_position_x_m', 'reference_position_y_m', 'reference_position_z_m',
                'estimated_roll_rad', 'estimated_pitch_rad', 'estimated_yaw_rad', 'command_thrust_normalized']


def _float(v):
    try:
        f = float(v)
        return f if math.isfinite(f) else None
    except (TypeError, ValueError):
        return None


def list_runs(runs_dir: Path):
    runs = []
    if runs_dir.is_dir():
        for d in sorted(runs_dir.iterdir(), reverse=True):
            meta_path = d / 'metadata.json'
            if not meta_path.is_file():
                continue
            try:
                meta = json.loads(meta_path.read_text())
            except (OSError, json.JSONDecodeError):
                continue
            runs.append({'name': d.name, 'started_at': meta.get('started_at'),
                         'status': meta.get('status'), 'reason': meta.get('termination_reason'),
                         'controller': meta.get('controller_type'),
                         'reference': (meta.get('reference') or {}).get('type'),
                         'hardware': meta.get('hardware')})
    return runs[:100]


def read_run(runs_dir: Path, name: str):
    d = (runs_dir / name).resolve()
    if d.parent != runs_dir.resolve() or not (d / 'flight.csv').is_file():
        raise FileNotFoundError(name)
    meta = json.loads((d / 'metadata.json').read_text())
    rows = list(csv.DictReader((d / 'flight.csv').open()))
    stride = max(1, len(rows) // 1500)
    series = {c: [] for c in PLOT_COLUMNS}
    for r in rows[::stride]:
        for c in PLOT_COLUMNS:
            series[c].append(r.get(c) if c == 'phase' else _float(r.get(c)))
    err = []
    for r in rows:
        e = [_float(r.get(f'estimated_position_{a}_m')) for a in 'xyz']
        f = [_float(r.get(f'reference_position_{a}_m')) for a in 'xyz']
        if None not in e and None not in f:
            err.append(math.dist(e, f))
    stats = {'samples': len(rows),
             'duration_s': _float(rows[-1]['elapsed_s']) if rows else 0,
             'rms_error_m': math.sqrt(sum(x * x for x in err) / len(err)) if err else None,
             'max_error_m': max(err) if err else None}
    return {'name': name, 'metadata': meta, 'series': series, 'stats': stats}


def make_handler(session, launcher):
    class Handler(BaseHTTPRequestHandler):
        server_version = 'TestbedConsole/1.0'

        def log_message(self, fmt, *args):      # keep the terminal quiet
            pass

        def _send(self, code, body, ctype='application/json'):
            data = body if isinstance(body, bytes) else json.dumps(body).encode()
            self.send_response(code)
            self.send_header('Content-Type', ctype)
            self.send_header('Content-Length', str(len(data)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(data)

        def _body(self):
            n = int(self.headers.get('Content-Length') or 0)
            return json.loads(self.rfile.read(n) or b'{}') if n else {}

        def do_GET(self):
            url = urlparse(self.path)
            try:
                if url.path in ('/', '/index.html'):
                    return self._send(200, (WEB / 'index.html').read_bytes(), 'text/html; charset=utf-8')
                if url.path.startswith(('/vendor/', '/app/')):
                    f = (WEB / url.path.lstrip('/')).resolve()
                    if WEB.resolve() not in f.parents or not f.is_file():
                        raise FileNotFoundError(url.path)
                    ctype = 'text/javascript' if f.suffix in ('.js', '.mjs') else (
                        mimetypes.guess_type(f.name)[0] or 'application/octet-stream')
                    return self._send(200, f.read_bytes(), ctype)
                if url.path == '/api/options':
                    return self._send(200, {**session.options(), 'crazyswarm2': launcher.status()})
                if url.path == '/api/telemetry':
                    since = int(parse_qs(url.query).get('since', ['0'])[0])
                    out = session.telemetry()
                    out['crazyswarm2'] = launcher.status()
                    out['events'] = session.events_since(since)
                    return self._send(200, out)
                if url.path.startswith('/api/source/'):
                    _, _, _, kind, file_id = url.path.split('/', 4)
                    return self._send(200, session.read_source(kind, file_id))
                if url.path == '/api/runs':
                    return self._send(200, list_runs(session.runs_dir))
                if url.path.startswith('/api/runs/'):
                    rest = url.path[len('/api/runs/'):]
                    if rest.endswith('/flight.csv'):
                        name = rest[:-len('/flight.csv')]
                        d = (session.runs_dir / name).resolve()
                        if d.parent != session.runs_dir.resolve():
                            raise FileNotFoundError(name)
                        return self._send(200, (d / 'flight.csv').read_bytes(), 'text/csv')
                    return self._send(200, read_run(session.runs_dir, rest))
                return self._send(404, {'error': 'not found'})
            except FileNotFoundError as error:
                return self._send(404, {'error': f'not found: {error}'})
            except Exception as error:                # noqa: BLE001
                traceback.print_exc()
                return self._send(500, {'error': f'{type(error).__name__}: {error}'})

        def do_POST(self):
            url = urlparse(self.path)
            try:
                body = self._body()
                if url.path == '/api/connect':
                    session.connect(body['backend'])
                elif url.path == '/api/disconnect':
                    session.disconnect()
                elif url.path == '/api/check':
                    return self._send(200, {'ok': True, 'command': session.check_controller(
                        body['controller'], float(body['hover_thrust']))})
                elif url.path == '/api/path/preview':
                    return self._send(200, session.preview_path(body['path'], body.get('waypoints')))
                elif url.path == '/api/files/save':
                    # Saved files are run as Python, so only accept them from this computer,
                    # even when the console is opened to the network with --lan.
                    if self.client_address[0] not in ('127.0.0.1', '::1'):
                        return self._send(403, {'error': 'Files can only be saved from the computer '
                                                         'running the console.'})
                    return self._send(200, session.save_file(
                        str(body.get('kind', 'controller')), str(body['name']), str(body['code']),
                        bool(body.get('overwrite'))))
                elif url.path == '/api/fly':
                    session.fly(body['controller'], body['path'], float(body['hover_thrust']),
                                body.get('waypoints'))
                elif url.path == '/api/land':
                    session.land_now()
                elif url.path == '/api/emergency':
                    session.emergency()
                elif url.path == '/api/demo/reset':
                    session.reset_demo()
                elif url.path == '/api/crazyswarm2/start':
                    launcher.start(body['backend'], bool(body.get('mujoco_viewer')))
                elif url.path == '/api/crazyswarm2/stop':
                    if session.backend is not None and session.backend.name != 'demo':
                        session.disconnect()
                    launcher.stop()
                else:
                    return self._send(404, {'error': 'not found'})
                return self._send(200, {'ok': True})
            except Exception as error:                # noqa: BLE001
                text = str(error) if isinstance(error, ValueError) else f'{type(error).__name__}: {error}'
                session.log(f'Error: {text}')
                return self._send(400, {'error': text})

    return Handler


def serve(session, launcher, host: str, port: int):
    httpd = ThreadingHTTPServer((host, port), make_handler(session, launcher))
    httpd.daemon_threads = True
    return httpd
