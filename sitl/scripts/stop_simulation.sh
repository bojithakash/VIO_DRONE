#!/usr/bin/env bash
# Stop the simulation started by run_simulation.sh: signals exactly the process groups recorded in run/sim.pids
# (never pattern-matches process names, so it cannot hit other users' or other projects' processes).
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
F="$ROOT/run/sim.pids"
[ -s "$F" ] || { echo "no recorded simulation (run/sim.pids empty/missing)"; exit 0; }
mapfile -t P < "$F"
for ((i=${#P[@]}-1; i>=0; i--)); do kill -INT -- "-${P[$i]}" 2>/dev/null; done
for _ in $(seq 10); do a=0; for p in "${P[@]}"; do kill -0 -- "-$p" 2>/dev/null && a=1; done; [ $a = 0 ] && break; sleep 1; done
for p in "${P[@]}"; do kill -KILL -- "-$p" 2>/dev/null; done
rm -f "$F"
for _ in $(seq 20); do ss -ulnp 2>/dev/null | grep -q ":88[89][0-9] .*MicroXRCEAgent.*vio_drone_three\|:8888 " || break; sleep 0.5; done   # wait until the agent socket is released
left=$(ss -ulnp 2>/dev/null | grep ":8888 " | head -1); [ -n "$left" ] && echo "WARNING: UDP 8888 still held: $left" || echo "simulation stopped (port 8888 free)"
