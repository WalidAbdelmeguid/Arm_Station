#!/bin/sh
# Wiggle the given PCA9685 channels together 3 times with raw pulses, then switch them off.
# Usage: sh tools/diagnostics/wiggle.sh 2 5 10
cd "$(dirname "$0")/../.." || exit 1
run() { venv/Scripts/python.exe -m robotics_arm.cli.send "$@" | grep -v -E "^R .*OK$"; }
for p in 1500 1800 1500 1800 1500 1800 1500; do
  for c in "$@"; do run "R $c $p"; done
  sleep 1.2
done
for c in "$@"; do run "R $c 0"; done
