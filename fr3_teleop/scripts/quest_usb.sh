#!/usr/bin/env bash
# Copyright 2026 Kaan Ural
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

# Connect a Quest 2 over USB for teleop: check the headset is attached and
# authorised, and map its localhost ports to this PC (adb reverse), so the
# Quest Browser loads the page from localhost (a secure context, which WebXR
# needs) and its WebSocket reaches xr_bridge.
#
#   ros2 run fr3_teleop quest_usb.sh           # page 8080 and WebSocket 8765
#   ros2 run fr3_teleop quest_usb.sh --awake   # also keep it running on its stand
#   ros2 run fr3_teleop quest_usb.sh --off     # remove the port maps, sensor back on
#
# --awake tells the headset it is being worn (Meta's scriptable-testing
# broadcast), so the XR session keeps running with nobody wearing it. Forum
# reports say it fails on some firmware: if the page still pauses when the
# headset is put down, cover the proximity sensor instead. Either way,
# teleop_node holds the arm when frames stop.
#
# Ports follow PAGE_PORT and WS_PORT if set; they must match xr_bridge's
# http_port and ws_port. Not yet run against a headset.

set -euo pipefail
PAGE_PORT="${PAGE_PORT:-8080}"
WS_PORT="${WS_PORT:-8765}"

if ! command -v adb >/dev/null; then
    echo "adb not found - install it: sudo apt install android-tools-adb" >&2
    exit 2
fi
if [ "$(adb get-state 2>/dev/null)" != "device" ]; then
    echo "no authorised headset. Plug in the USB cable, put the Quest in developer mode," >&2
    echo "and accept 'Allow USB debugging' inside the headset. adb sees:" >&2
    adb devices >&2
    exit 1
fi

case "${1:-}" in
    --off)
        adb reverse --remove "tcp:${PAGE_PORT}"
        adb reverse --remove "tcp:${WS_PORT}"
        adb shell am broadcast -a com.oculus.vrpowermanager.automation_disable >/dev/null
        echo "port maps removed, proximity sensor back to normal"
        exit 0
        ;;
    --awake | "")
        ;;
    *)
        echo "usage: $0 [--awake | --off]" >&2
        exit 2
        ;;
esac

adb reverse "tcp:${PAGE_PORT}" "tcp:${PAGE_PORT}"
adb reverse "tcp:${WS_PORT}" "tcp:${WS_PORT}"
echo "headset localhost:${PAGE_PORT} and :${WS_PORT} now reach this PC:"
adb reverse --list
if [ "${1:-}" = "--awake" ]; then
    adb shell am broadcast -a com.oculus.vrpowermanager.prox_close >/dev/null
    echo "proximity sensor overridden: the headset stays awake on its stand"
fi
echo "start xr_bridge, then open http://localhost:${PAGE_PORT} in the Quest Browser"
