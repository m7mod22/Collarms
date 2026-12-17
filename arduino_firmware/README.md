# Collarms_Firmware_V1 (PCB v2 — `arm_controller_24v`)

Production dual-MCU firmware for the **Collarms** 6-DOF robotic arm controller carrier PCB (`arm_controller_24v` v2).

## Folder Layout
* `mega_arm/` — Arduino Mega 2560 sketch (`mega_arm.ino` + `src/` modules). Set `ARM_ID` `'A'` or `'B'` in `src/config.h` (or `-DARM_ID='B'`) before flashing each arm.
* `stm32_current_monitor/` — STM32F103C8T6 Blue Pill sketch (`PA0..PA5` `0.2 Ω` shunt ADC, `PB12` `OC_ALERT` → Mega `D2`, `USART1` `PA9/PA10` → Mega `Serial1`).
* `pc_protocol_reference/protocol.py` — Updated Unified Protocol 2.1 encoder/decoder for the Ubuntu Collarms desktop app.
* `tests/` — Automated Python (`test_protocol_v2_1.py`) and native C++ (`test_firmware_math.cpp`) test suites.
* `PROTOCOL_2_1.md` — Full wire specification.

## Critical PCB v2 Safety Rules
1. **ALWAYS pull `JP_5V_MEGA` before plugging USB into the Arduino Mega 2560.**
2. **Keep `JP_GND` installed during operation** so `MOT_RTN` (STM32 reference) and `Logic GND` (Mega reference) share `0 V`.
3. **Keep `V_SERVO` (`J_SERVO_PWR`, 5–6 V ≥ 2 A) isolated** from `+5V` and `+24V`.
4. **Never hot-plug stepper motors** while `24 V` is energized; keep `DRV8825` Pin 1 `NC`.
5. **Timer5 notice:** `D46` (`MG996R`) uses direct `Timer5` Channel A (`OC5A`) hardware 50 Hz PWM (no `Servo.h` interrupt conflict with `Timer1`). `D44` (`TCA_RST`) and `D45` (active buzzer) are strictly `digitalWrite()` only.

## Building & Running Tests
* **Arduino Mega 2560:** Open `mega_arm/mega_arm.ino` in Arduino IDE (Board: `Arduino Mega or Mega 2560`, Processor: `ATmega2560`), verify `ARM_ID` in `src/config.h` (`'A'` or `'B'`), remove `JP_5V_MEGA`, and upload.
* **STM32 Blue Pill:** Open `stm32_current_monitor/stm32_current_monitor.ino` with STM32duino (`Generic STM32F1 series`, `BluePill F103C8`), `BOOT0=0, BOOT1=0`, flash via top 4-pin SWD header with ST-Link V2.
* **Host Unit Tests:**
  ```powershell
  python -m unittest discover -s Collarms_Firmware_V1/tests -p "test_*.py" -v
  g++ -std=c++17 -Wall -Wextra -I Collarms_Firmware_V1/mega_arm/src -I Collarms_Firmware_V1/stm32_current_monitor Collarms_Firmware_V1/tests/test_firmware_math.cpp -o test_firmware_math.exe
  ./test_firmware_math.exe
  ```
