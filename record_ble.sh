#!/bin/bash
# Record over Bluetooth: no ports needed, the boards are found by name.
# Usage: ./record_ble.sh [label]      (label defaults to good_form)
cd "$(dirname "$0")"
exec .venv/bin/python imu_logger_timesync.py --ble --label "${1:-good_form}"
