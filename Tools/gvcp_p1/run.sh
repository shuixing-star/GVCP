#!/bin/bash
set -eu
cd "$(dirname "$0")/../.."
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
for h in AP_HAL/AP_HAL AP_Param/AP_Param AP_Math/AP_Math GCS_MAVLink/GCS AP_CANManager/AP_CANManager AP_CANManager/AP_CANDriver; do
    mkdir -p "$tmp/${h%/*}"
    touch "$tmp/$h.h"
done
g++ -std=c++14 -Wall -Wextra -Werror -I"$tmp" -I. -Ilibraries Tools/gvcp_p1/p1.cpp -o "$tmp/run"
"$tmp/run"

sed -n -e "/void gvcp_cancel_restart()/p" -e "/enum class GVCPRequest/,/_gvcp_notice_ms/p" Rover/AP_Arming.h > "$tmp/request.inc"
sed -n "/^void AP_Arming_Rover::gvcp_monitor()/,/^bool AP_Arming_Rover::gvcp_output_enabled()/{ /^bool AP_Arming_Rover::gvcp_output_enabled()/!p; }" Rover/AP_Arming.cpp > "$tmp/monitor.inc"
sed -n '/^    if (rover.g2.gvcp.pedal_trip() &&$/,/^    }$/p' Rover/AP_Arming.cpp | sed 's/AP_Arming::Method/Method/g' > "$tmp/jump_check.inc"
sed -n '/^    if (method == Method::MAVLINK && rover.g2.gvcp.pedal_trip()) {$/,/^    }$/p' Rover/AP_Arming.cpp > "$tmp/jump_clear.inc"
test -s "$tmp/jump_check.inc" && test -s "$tmp/jump_clear.inc"
g++ -std=c++14 -Wall -Wextra -Werror -I"$tmp" -I. -Ilibraries Tools/gvcp_p1/curve.cpp -o "$tmp/curve"
"$tmp/curve"
"$tmp/curve" rear
