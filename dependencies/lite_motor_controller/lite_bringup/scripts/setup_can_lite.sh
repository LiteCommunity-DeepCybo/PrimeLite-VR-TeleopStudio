#!/usr/bin/env bash
# Bring up Lite dual-bus SocketCAN. Defaults match lite_hardware.yaml
# (can0 + can1); override with IFACES="can2 can3" for local setups.
# Requires sudo. Robstride default bus rate is 1 Mbps.
set -euo pipefail
BITRATE="${BITRATE:-1000000}"
IFACES="${IFACES:-can0 can1}"
for iface in ${IFACES}; do
  sudo ip link set "$iface" down 2>/dev/null || true
  sudo ip link set "$iface" up type can bitrate "$BITRATE"
  echo "$iface: $(ip -br link show "$iface")"
done
