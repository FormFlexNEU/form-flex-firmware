Firmware

# Bicep Curl Form Tracker

## One-time setup

**1. Flash the boards (Arduino IDE) -> you guys don't have to do this. already done and labeled**

- Install **esp32 by Espressif** (Boards Manager) and the **ICM42670P** library (Library Manager).
- Open `imu_usb_timesync.ino`.
- Tools → Board: **ESP32C3 Dev Module**, Tools → USB CDC On Boot: **Enabled**.
- Set `#define BODY_PART "fore"` and upload. Repeat with `"bicep"` and `"waist"` on the other two boards.

**2. Install Python packages**

Run this command in your terminal once:
```
pip install pyserial numpy pandas matplotlib
```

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