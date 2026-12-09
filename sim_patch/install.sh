#!/usr/bin/env bash
# Installs the testbed patch into the apt-installed Crazyswarm2 1.0.7 simulator.
#   bash install.sh            install (keeps a backup of the original files)
#   bash install.sh --undo     restore the original files
set -e

SIM=/opt/ros/humble/local/lib/python3.10/dist-packages/crazyflie_sim
CFG=/opt/ros/humble/share/crazyflie/config/server.yaml
HERE="$(cd "$(dirname "$0")" && pwd)"

if [ ! -f "$SIM/crazyflie_server.py" ] || [ ! -f "$CFG" ]; then
  echo "Crazyswarm2 simulator not found under /opt/ros/humble. Is it installed?"
  exit 1
fi

if [ "$1" = "--undo" ]; then
  for f in crazyflie_server.py crazyflie_sil.py; do
    [ -f "$SIM/$f.orig" ] && sudo cp "$SIM/$f.orig" "$SIM/$f"
  done
  [ -f "$CFG.orig" ] && sudo cp "$CFG.orig" "$CFG"
  echo "Restored the original simulator files."
  exit 0
fi

if ! grep -q "crazyflie-sim==1.0.7" /opt/ros/humble/lib/crazyflie_sim/crazyflie_server 2>/dev/null; then
  echo "WARNING: this patch was made for crazyflie_sim 1.0.7; your version looks different."
  read -r -p "Continue anyway? [y/N] " ans
  [ "$ans" = "y" ] || exit 1
fi

# 1. back up the originals once
for f in crazyflie_server.py crazyflie_sil.py; do
  [ -f "$SIM/$f.orig" ] || sudo cp "$SIM/$f" "$SIM/$f.orig"
done
[ -f "$CFG.orig" ] || sudo cp "$CFG" "$CFG.orig"

# 2. patched simulator files
sudo cp "$HERE/crazyflie_server.py" "$HERE/crazyflie_sil.py" "$SIM/"

# 3. simulator uses the firmware PID controller (handles angle and rate mode)
sudo sed -i 's/^\(\s*controller:\s*\)mellinger/\1pid/' "$CFG"

# 4. config files and demo script into ~/testbed
mkdir -p "$HOME/testbed"
cp "$HERE/testbed_angle.yaml" "$HERE/testbed_rate.yaml" "$HERE/../demo/testbed_demo.py" "$HERE/../demo/bag_check.py" "$HOME/testbed/"

echo
echo "Done."
echo "  simulator controller: $(grep -E '^\s*controller:' "$CFG" | head -1 | xargs)"
echo "  files in ~/testbed:   $(ls "$HOME/testbed" | tr '\n' ' ')"
echo "To undo: bash install.sh --undo"
