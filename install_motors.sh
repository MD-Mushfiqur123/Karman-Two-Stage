#!/usr/bin/env bash
# Karman-Two-Stage: one-time custom motor installer for OpenRocket.
#
# OpenRocket 24.12 cannot read thrust curves embedded inside a .ork zip
# (that is a 26.11+ feature). It DOES automatically load every .rse file
# placed in its user "ThrustCurves" directory at startup. Running this
# script once copies our Q7900-P / P6300-P curves there, so opening
# Karman-Two-Stage.ork produces ZERO warnings and auto-bound motors.
#
# Usage:  bash install_motors.sh
set -e
DIR="$(cd "$(dirname "$0")" && pwd)/motor"

case "$(uname -s)" in
  Darwin) DEST="$HOME/Library/Application Support/OpenRocket/ThrustCurves" ;;
  *)      DEST="$HOME/.openrocket/ThrustCurves" ;;
esac

mkdir -p "$DEST"
cp -v "$DIR"/*.rse "$DEST"/

echo
echo "[ok] Motor curves installed to: $DEST"
echo "     Restart OpenRocket and open Karman-Two-Stage.ork -"
echo "     the motors will bind automatically with no warnings."
