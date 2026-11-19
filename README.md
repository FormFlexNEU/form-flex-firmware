Firmware

# Bicep Curl Form Tracker

## One-time setup

**1. Flash the boards (Arduino IDE) -> you guys don't have to do this. already done and labeled**

- Install **esp32 by Espressif** (Boards Manager) and the **ICM42670P** and **NimBLE-Arduino** (2.x) libraries (Library Manager).
- Open `imu_usb_timesync.ino`.
- Tools → Board: **ESP32C3 Dev Module**, Tools → USB CDC On Boot: **Enabled**.
- Set `#define BODY_PART "fore"` and upload. Repeat with `"bicep"` and `"waist"` on the other two boards.

**2. Install Python packages**

Run this command in your terminal once:
```
pip install pyserial bleak numpy pandas matplotlib
```
(`bleak` is only needed for Bluetooth.)

## Gather Baseline Standing Data

**1. Strap on sensors** with the Y arrow pointing down (toward the hand on the arm, toward the feet on the waist).

**2. Find ports** (close Arduino Serial Monitor/Plotter first):

```
python imu_logger_timesync.py --list
```

**3. Record:**
Sub out your ports with the output of the prior command:

```
python imu_logger_timesync.py COM5 COM6 COM7 --label good_form
```

Stand still for at least 1 minute with all IMUs completely pointed down in y axis, press **Ctrl+C**.

**4. Save file:**

Rename file to name_baseline.csv and push to git so we have everyone's standing baseline data.

## Recording over Bluetooth instead of USB

The boards do USB and Bluetooth at the same time, so nothing needs to be reflashed to switch. Power them from batteries (or any USB charger), then:

**1. Check all three boards are visible:**

```
python imu_logger_timesync.py --ble --list
```

You should see `FormFlex-fore`, `FormFlex-bicep` and `FormFlex-waist`. On a Mac, the first time, allow your terminal app to use Bluetooth (System Settings > Privacy & Security > Bluetooth).

**2. Record** (no ports needed; boards are found by name):

```
./record_ble.sh good_form
```

(Same as `python imu_logger_timesync.py --ble --label good_form`. `record_ble.sh` uses the `.venv` in this folder; create it once with `python3 -m venv .venv && .venv/bin/pip install pyserial bleak numpy pandas matplotlib`.)

Same CSV format, same Ctrl+C to stop. Things that differ from USB:

- The clock sync is coarser: a few ms instead of under 1 ms. The `sync +/-` number in the live readout is a cautious upper bound and will typically show 10-20 ms over Bluetooth.
- If a board drops out, the script prints a message and reconnects by itself. Rows from the time it was gone are left out of the CSV (you'll see a jump in `t_s`), never filled in with guessed values.
- Only one laptop can be connected to a board at a time.
