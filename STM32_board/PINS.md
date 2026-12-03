# Pin assignments: ICAV custom FC (STM32F407VET6)

Sources: `ICAV_UAS_custom_FC.ioc`, `Core/Src/stm32f4xx_hal_msp.c`, `Core/Src/main.c`,
`CustomFC/actuators/motorOutput.h`, `CustomFC/controllers/mixer.h`, `CustomFC/receiver/rcInput.h`.
If you change a pin in CubeMX, update this file.

## Motors (plus frame)

Seen from above, nose up the page:

```
                 M1 (front)  CW
                  |
   CCW  M4 (left) + M2 (right)  CCW
                  |
                 M3 (back)   CW
```

| Motor | Position | Spin (from above) | STM32 pin | Timer channel | Code index |
|---|---|---|---|---|---|
| M1 | Front | CW  | **PE9**  | TIM1_CH1 | `motorCmd[0]` |
| M2 | Right | CCW | **PE11** | TIM1_CH2 | `motorCmd[1]` |
| M3 | Back  | CW  | **PE13** | TIM1_CH3 | `motorCmd[2]` |
| M4 | Left  | CCW | **PE14** | TIM1_CH4 | `motorCmd[3]` |

- Signal: standard PWM, 400 Hz, 1000 µs = stop, 1070 µs = armed idle, 2000 µs = full.
- Wire each ESC's **signal** to its pin and its **signal ground** to the board GND.
- Don't connect an ESC's BEC 5 V to the board if the board is already powered from somewhere else.
- Props: CW props on M1/M3, CCW props on M2/M4. Swap any two of the three motor wires to reverse a motor.

## ELRS receiver (CRSF, USART2, 420000 baud)

| Receiver pin | Board pin | Function |
|---|---|---|
| TX  | **PA3** | USART2_RX (pull-up on) |
| RX  | **PA2** | USART2_TX (not used yet, telemetry later) |
| 5V  | 5V | Receiver power |
| GND | GND | |

TX and RX cross over. Receiver RX DMA: DMA1 Stream 5 Ch 4, set up in `rcInput.c` (no interrupt).

Channel map, AETR, in `rcInput.h`:

| Channel | Function |
|---|---|
| CH1 | Roll (aileron) |
| CH2 | Pitch (elevator) |
| CH3 | Throttle |
| CH4 | Yaw (rudder) |
| CH5 | Arm switch (on above 1700 µs) |

## IMU: ICM42688P (SPI3, mode 0, 21 MHz)

| ICM42688P pin | Board pin | Function |
|---|---|---|
| SCLK | **PB3** | SPI3_SCK, AF6 |
| SDO | **PB4** | SPI3_MISO, AF6 |
| SDI | **PB5** | SPI3_MOSI, AF6 |
| CS | **PB6** | SPI3 chip select (GPIO, active low) |
| VDD / VDDIO | 3V3 | Keep both within the sensor's 1.71–3.6 V supply range |
| GND | GND | Common ground |

These signal assignments are valid for the STM32F407VET6. SPI3 runs at 21 MHz
(APB1 42 MHz / prescaler 2), below the ICM42688P's 24 MHz SPI limit and the
fastest SPI3 rate available with this clock tree. PB3/PB4 are also JTAG pins;
using them for SPI3 keeps the board's SWD programming pins PA13/PA14 available,
but JTAG debugging/trace on PB3/PB4 is unavailable. The HAL SPI setup is in
`Core/Src/main.c`; transfers and chip select are handled by
`CustomFC/sensors/spiBus.c`, and the sensor driver is
`CustomFC/sensors/SPI_IMU.c`.

Driver API: `spiImuInit()` checks WHO_AM_I, resets/configures the sensor for
±2000 dps, ±16 g and 1 kHz ODR; `spiImuRead()` returns sensor-axis data in
rad/s, m/s² and °C. The flight loop, startup gyro calibration, accelerometer
calibration, level trim and SD logging test use the SPI driver. Set the package
orientation with `IMU_AXIS_*` in `CustomFC/sensors/SPI_IMU.h`.

## Legacy MPU6050 wiring (not used by the current firmware)

| MPU6050 pin | Board pin | Function |
|---|---|---|
| SCL | **PB8** | I2C1_SCL |
| SDA | **PB9** | I2C1_SDA |
| VCC | 3V3 (or 5V on a GY-521 module) | |
| GND | GND | |
| AD0 | GND / open | Keeps the address at 0x68 |

Mounting: chip x arrow pointing **forward**, components facing **up**, near the centre of the frame.
The active driver is SPI3. I2C1 is no longer initialized by the application.

## Terminal output: board's own USB port (USB_OTG_FS, CDC virtual COM port)

| Board pin | Function |
|---|---|
| **PA11** | USB_OTG_FS_DM (D-) |
| **PA12** | USB_OTG_FS_DP (D+) |

Plug the board's micro-USB into the PC: it appears as a COM port ("ICAV FC Virtual ComPort",
Windows 10/11 has the driver built in). Open it in any serial terminal; the baud rate doesn't matter.
All startup, calibration and status text goes here. Code: `USB_DEVICE/`, `CustomFC/system/usbSerial.c`.
VBUS sensing is off (PA9 is the UART below).

## Debug UART (USART1, 115200 baud, 8N1), optional

The same text also goes out here, for a USB-serial adapter if you ever have one.

| Board pin | Function | Connect to USB-serial adapter |
|---|---|---|
| **PA9**  | USART1_TX | RX |
| **PA10** | USART1_RX | TX |
| GND | | GND |

TX uses DMA2 Stream 7 Ch 4 (`debugUart.c`). Prints a 10 Hz status line.

## SD card (SDIO, 4-bit), onboard microSD slot

| Board pin | Function |
|---|---|
| **PC8**  | SDIO_D0 |
| **PC9**  | SDIO_D1 |
| **PC10** | SDIO_D2 |
| **PC11** | SDIO_D3 |
| **PC12** | SDIO_CK |
| **PD2**  | SDIO_CMD |

DMA2 Stream 3 (RX) / Stream 6 (TX). Log files are `LOGxxxx.BIN`. Convert them with
`python decode_sd_log.py LOG0001.BIN`.

## Other

| Board pin | Function |
|---|---|
| **PA6** | Status LED (active low). Slow blink = disarmed, solid = armed, fast blink = startup fault |
| PA7 | Second onboard LED, unused |
| PA13 / PA14 | SWDIO / SWCLK (ST-Link programming) |
| PH0 / PH1 | 8 MHz crystal (HSE). Clocks: 168 MHz CPU, 48 MHz USB |

## Peripherals not available for new wiring

TIM1 (motors), USART1 (debug), USART2 (receiver), SPI3 (ICM42688P), SDIO (SD), USB_OTG_FS (terminal),
DMA1 Stream 5, DMA2 Streams 3/6/7, IWDG (100 ms watchdog in flight).

## First-flight checklist (props OFF until step 7)

1. `fcConfig.h`: `RUN_TESTS 0` and `RUN_STARTUP_CALIBRATIONS true` (the flight build).
2. Receiver: ELRS failsafe set to **No Pulses** (the default), so a lost link stops the frames.
3. USB terminal: the `stk` values must read roll right / pitch forward / yaw right = **+**,
   throttle 0..100, `A` with the arm switch on. Otherwise flip `RC_SIGN_*` in `rcInput.h`.
4. Tilt the frame by hand: `att` roll + when the right side is down, pitch + with the nose up,
   yaw + when turned nose-right. Otherwise fix `IMU_AXIS_*`.
5. Level trim (and ideally the accel calibration), see `imuCalibration.h`. The boot message says if they're done.
6. ESC calibration (see `escCalibrationCheck` in `main.c`). Then arm and check each motor spins in the
   direction in the table above, in the right position (`m` values on the debug line).
7. Props on, drone tied down or held: tilt it right, and the right motor (M2) must speed up.
   Tilt the nose up, and the front motor (M1) must slow down and the back (M3) speed up.
8. Find the real hover throttle and set `HOVER_THROTTLE`.
