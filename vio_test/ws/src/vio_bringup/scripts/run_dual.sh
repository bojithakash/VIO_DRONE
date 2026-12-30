#!/usr/bin/env bash
# D435i (USB3, VIO, sync master) + D435 (USB2, sync slave), colour/depth/point cloud of both, RViz.
# Extra args pass through, e.g. auto_exposure:=false exposure_us:=4000
exec "$(dirname "$(readlink -f "$0")")/run_vio.sh" dual:=true rviz:=true "$@"
