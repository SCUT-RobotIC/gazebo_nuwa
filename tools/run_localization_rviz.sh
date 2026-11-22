#!/usr/bin/env bash
set -e
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
ROOT=$(cd "$HERE/.." && pwd)
export NUWA_POSE_TOPIC=/localization/pose
export NUWA_RVIZ_CONFIG="$ROOT/glim/localization.rviz"
exec bash "$HERE/run_tracking_rviz.sh" map "${1:-$ROOT/field/worlds/nuwa_field.sdf}"
