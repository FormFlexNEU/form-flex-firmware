#!/bin/bash
cd "$(dirname "$0")"
exec .venv/bin/python imu_logger_timesync.py /dev/cu.usbmodem101 /dev/cu.usbmodem1101 /dev/cu.usbmodem3101 --label good_form
