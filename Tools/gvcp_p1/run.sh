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
