# References used

- [PCB review, A1/A2 pin maps, motor/IMU choices](../../../kicad/robo_car_3/PCB_REVIEW.md) (`~/kicad/robo_car_3/`).
  Camera pins match the old example; ToF INT moved **GP21 → GP20**, and the old
  GP20 LPn output was removed. SPI remains GP16–GP19.
- [HM0360 V04 datasheet](../../hm0360/doc/HM0360-datasheet_v4.pdf), especially §§3.3,
  6.6 and 10.6–10.11; [local summary](../../hm0360/doc/HM0360-datasheet.md) omits some
  diagram details—prefer the PDF.
- [HM0360 V01 datasheet (preliminary, April 2019)](https://www.welectron.com/mediafiles/productimg/arducam/Datasheet/HM0360-image-sensor-datasheet.pdf)
  ([local copy](../../hm0360/doc/HM0360-datasheet_v01.pdf), [extracted text](../../hm0360/doc/HM0360-datasheet_v01.txt),
  searchable, figures missing): the copy on this Mac. Rolling shutter (p. 2), motion
  detection §4.1, CMU timing §9.1, gains §9.2, exposure and flicker §9.3, frame rate
  §9.4, registers §10. Himax marks it confidential: not in the repo.
- [VL53L8CX datasheet (ST)](https://www.st.com/resource/en/datasheet/vl53l8cx.pdf)
  ([local copy](../../vl53l8cx/spec/vl53l8cx.pdf)).
- [ST UM3109 ULD guide](https://www.st.com/resource/en/user_manual/um3109-a-guide-for-using-the-vl53l8cx-lowpower-highperformance-timeofflight-multizone-ranging-sensor-stmicroelectronics.pdf)
  ([local copy](../../vl53l8cx/spec/um3109-a-guide-for-using-the-vl53l8cx-lowpower-highperformance-timeofflight-multizone-ranging-sensor-stmicroelectronics.pdf)):
  initialization, SPI/LPn, ranging settings, multiple targets and validity statuses.
- [ISM330DHCX datasheet (ST DS13012)](../../../kicad/robo_car_3/specs/ism330dhcx.pdf),
  §§9.11–9.33 (registers) and the initialization procedure (p. 37);
  [Adafruit #4502 notes](../../../kicad/robo_car_3/specs/adafruit_4502_ISM330DHCX.txt).
- [OPT4048 datasheet (TI SBOSA84)](https://www.ti.com/lit/ds/symlink/opt4048.pdf),
  especially §§8.3.4.5 (CRC) and 9.2.4 (XYZ / lux conversion).
- Source examples: [camera project](../../arducam_b0319/arducam_b0319.c),
  [camera experiment history](../../arducam_b0319/SESSION_LOG.md),
  [HM0360 tone curves / exposure controls](../../hm0360/hm0360.c),
  [ToF project](../../vl53l8cx/vl53l8cx.c),
  [OPT4048 project](../../opt-4048/main.c) and [notes](../../opt-4048/OPT4048_NOTES.md). ST's driver license is retained in
  [`picoA/drivers/lib/vl53l8cx/LICENSE.txt`](../picoA/drivers/lib/vl53l8cx/LICENSE.txt).

Local reference links assume this layout (this repo is `~/code/robo_car_3`):

- `~/kicad/robo_car_3/` — KiCad project and PCB review
- `~/code/hm0360/`, `~/code/vl53l8cx/`, `~/code/arducam_b0319/`, `~/code/opt-4048/` —
  sibling example projects (not yet copied to this Mac)
