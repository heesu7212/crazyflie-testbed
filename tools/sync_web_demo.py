#!/usr/bin/env python3
"""Copy the files the in-browser demo (docs/try/) shares with the console.

Run after changing any of them, then commit docs/try/:
    python3 tools/sync_web_demo.py
"""
import shutil
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
TRY = REPO / 'docs' / 'try'

COPIES = {
    'testbed_console/paths.py': 'py/paths.py',
    'student_controllers/my_controller.py': 'py/my_controller.py',
    'testbed_console/web/app/scene3d.js': 'app/scene3d.js',
    'testbed_console/web/vendor/three.module.min.js': 'vendor/three.module.min.js',
    'testbed_console/web/vendor/addons/controls/OrbitControls.js': 'vendor/addons/controls/OrbitControls.js',
    'testbed_console/web/vendor/THREE_LICENSE': 'vendor/THREE_LICENSE',
}

for src, dst in COPIES.items():
    (TRY / dst).parent.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(REPO / src, TRY / dst)
paths_dir = TRY / 'py' / 'paths'
paths_dir.mkdir(parents=True, exist_ok=True)
names = []
for f in sorted((REPO / 'student_paths').glob('*.py')):
    shutil.copyfile(f, paths_dir / f.name)
    names.append(f.stem)
(TRY / 'py' / 'paths' / 'index.txt').write_text('\n'.join(names) + '\n')
print(f'copied {len(COPIES)} files and {len(names)} example paths into {TRY.relative_to(REPO)}')
