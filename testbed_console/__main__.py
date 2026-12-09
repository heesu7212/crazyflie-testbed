"""Testbed console: python3 -m testbed_console  (from the crazyflie-testbed folder)."""
from __future__ import annotations

import argparse
import sys
import webbrowser
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent


def main(argv=None) -> None:
    home = Path.home()
    ap = argparse.ArgumentParser(prog='python3 -m testbed_console', description=__doc__)
    ap.add_argument('--framework', type=Path, default=home / 'drone-control-framework',
                    help="Chris's drone-control-framework folder")
    ap.add_argument('--controllers', type=Path, default=REPO / 'student_controllers',
                    help='folder with student controller files')
    ap.add_argument('--paths', type=Path, default=REPO / 'student_paths',
                    help='folder with path files (DURATION + path(t))')
    ap.add_argument('--runs', type=Path, default=REPO / 'runs', help='where flight logs go')
    ap.add_argument('--config', type=Path, default=home / 'testbed' / 'testbed_rate.yaml',
                    help='Crazyswarm2 crazyflies.yaml used when the console starts Crazyswarm2')
    ap.add_argument('--mujoco-scene', type=Path,
                    default=home / 'mujoco_menagerie' / 'bitcraze_crazyflie_2' / 'scene.xml')
    ap.add_argument('--cf', default='cf231', help='drone name in crazyflies.yaml')
    ap.add_argument('--port', type=int, default=8080)
    ap.add_argument('--lan', action='store_true',
                    help='accept connections from other devices on the network (default: this computer only)')
    ap.add_argument('--no-browser', action='store_true')
    args = ap.parse_args(argv)

    if not (args.framework / 'velocity_control_framework').is_dir():
        sys.exit(f"Chris's framework not found at {args.framework}. Use --framework PATH.")
    sys.path[:0] = [str(args.framework), str(REPO)]
    args.controllers.mkdir(parents=True, exist_ok=True)
    args.runs.mkdir(parents=True, exist_ok=True)

    from .launcher import Crazyswarm2Launcher
    from .server import serve
    from .session import FlightSession

    session = FlightSession(args.framework, args.controllers, args.runs, args.cf, args.paths)
    launcher = Crazyswarm2Launcher(session.log, args.config, args.mujoco_scene)
    host = '0.0.0.0' if args.lan else '127.0.0.1'
    httpd = serve(session, launcher, host, args.port)
    url = f'http://localhost:{args.port}'
    print(f'Testbed console: {url}   (Ctrl+C to quit)')
    session.log('Console started. Pick a backend and connect.')
    if not args.no_browser:
        try:
            webbrowser.open(url)
        except Exception:
            pass
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        print('\nStopping...')
    finally:
        try:
            if session.is_flying():
                session.emergency()
            session.disconnect()
        except Exception:
            pass
        launcher.stop()
        httpd.server_close()


if __name__ == '__main__':
    main()
