AFE GUI — adapted from the inverter GUI to talk to afe_dyn0_mayhem (STM32H723)

FIRST TIME SETUP (needs Python 3.11+ installed from python.org, "Add to PATH" checked):
  1. Double-click setup.bat   (creates .venv and installs packages, one-time)
  2. Double-click launcher.bat

EVERY TIME AFTER: just launcher.bat.

CONNECTING:
  - Flash the firmware, plug in the USB (the CDC/VCP port, not ST-LINK).
  - It shows up as a COM port. Pick it in the GUI and connect.
  - "Monitor data request" checkbox polls the live monitor (CMD_REQUEST_DATA).
  - "LOG DATA" starts the high-rate 16-channel batch logger -> CSV in data\.

WHAT WAS ADAPTED (matches the firmware exactly):
  - LOG_TABLE_VARIABLES: 49 AFE signals (pll, cc/vc, pwm, sense V/I, supplies,
    temps, startup state, faults, limiters) — same order as LOG_TABLE in log_data.c
  - DIAG monitor struct: 12 status bytes + 27 floats (120 bytes)
  - Settings: AFE thresholds/gains + logger config (483 bytes)
  - Status decode: AFE error/severity/startup-state/fault enums
  - Control frame unchanged (14 bytes); firmware uses the
    "Enable inverter (GD)" checkbox as afe_enable_cmd, other fields ignored.

NOTES:
  - Control tab still shows torque/velocity spinboxes from the motor GUI.
    They are sent but the AFE firmware ignores them. Safe to leave as-is.
  - Log channel scales: GUI value = (int16 << 8) / scale. Firmware defaults:
    volts x50 (scale 12800), amps/temps x100 (25600), 3V3/5V rails x1000 (256000),
    pll theta x5000. Leave scale 0 in the GUI to keep firmware defaults.
