# VBT Collar Firmware

Smart barbell collar: Arduino Nano + MPU-6050 (GY-521).

## Layout

```
libraries/
  VbtCore/            shared code: imu, calibration (EEPROM)
  MPU6050/            Electronic Cats library, copied in (see setup)
firmware/
  mpu6050/            main firmware: mpu6050.ino + config, kalman, integrator, output
tools/
  mpu6050_calibrate/     measures baseline, ideal, R and saves them to EEPROM
  mpu6050_health_check/  checks a new chip for defects (no libraries needed)
```

## One-time setup

1. Arduino IDE: **File > Preferences > Sketchbook location** = this repo's folder. Restart the IDE.
2. Copy `Documents\Arduino\libraries\MPU6050` (Electronic Cats) into `libraries\MPU6050` here,
   or install it with Library Manager while the sketchbook points at this repo.
3. Switch the sketchbook location back whenever you work on other Arduino projects.

## Workflow

1. New chip: run `tools/mpu6050_health_check`.
2. Run `tools/mpu6050_calibrate` (Z up, then flip Z down, then send `y` to save).
   Rerun it after swapping the sensor; the firmware detects a swap and refuses to start.
3. Upload `firmware/mpu6050`.

## Output modes

In `firmware/mpu6050/config.h`:
- default: status line every 100 ms at 115200 baud
- uncomment `#define LOG_MODE`: CSV `raw_a,filt_a,v,dt_ms,ax,ay` every sample at 500000 baud
  (ax, ay at nominal scale, for tilt analysis). Capture with a terminal that logs to a file,
  such as PuTTY or CoolTerm, since the Serial Monitor may not keep a whole run.