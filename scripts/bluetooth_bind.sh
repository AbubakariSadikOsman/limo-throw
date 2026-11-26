#!/usr/bin/env bash
# Pair the myCobot over Bluetooth and expose it as /dev/rfcomm0.
# Usage:  bash scripts/bluetooth_bind.sh AA:BB:CC:DD:EE:FF [rfcomm-channel]
# Find the MAC with:  bluetoothctl  ->  scan on  (look for the arm's name)
set -euo pipefail

MAC="${1:?usage: $0 <MAC address> [channel]}"
CHANNEL="${2:-1}"
DEV=0

rfkill unblock bluetooth || true
bluetoothctl power on
bluetoothctl agent on
echo "Pairing with $MAC (accept any PIN prompt on the arm / try 1234 or 0000)..."
bluetoothctl pair "$MAC" || echo "pair returned non-zero (may already be paired)"
bluetoothctl trust "$MAC"

sudo rfcomm release "$DEV" 2>/dev/null || true
sudo rfcomm bind "$DEV" "$MAC" "$CHANNEL"
sleep 1
ls -l "/dev/rfcomm$DEV"
sudo chmod 666 "/dev/rfcomm$DEV" || true   # quick fix; the dialout group is the proper way
echo "Bound. Test with:  python3 scripts/test_connection.py --port /dev/rfcomm$DEV"
