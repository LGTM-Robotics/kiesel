# Firmware

MicroPython for the Pico 2. Drives two motors through a TB6612FNG breakout and takes commands over UART0 (GP16 TX, GP17 RX, 115200 baud).

## Setup

1. Flash [MicroPython for the Pico 2](https://micropython.org/download/RPI_PICO2/) once: hold BOOTSEL, plug in USB, copy the `.uf2` onto the drive.
2. Upload the program:
   ```
   python3 firmware/tools/uart_console.py --put firmware/micropython/main.py /dev/ttyACM0
   ```

After every change to `main.py`, run step 2 again. MicroPython runs `main.py` on every boot.

`python3 firmware/tools/uart_console.py` without arguments opens a serial console on `/dev/ttyTHS1`.

## Wiring

| Pico | TB6612FNG |
|---|---|
| GP13 / GP11 / GP12 | PWMB / BIN1 / BIN2 (left motor) |
| GP8 / GP7 / GP9 | PWMA / AIN1 / AIN2 (right motor) |
| GP10 | STBY |
| 3V3 OUT, GND | VCC, GND |

| Pico | LSM6DSV16X module (address 0x6A) |
|---|---|
| GP2 / GP3 | SCL / SDA |
| GP5 | CS (high: I2C) |
| GP6 | INT1 (sensor output, unused) |
| 3V3 OUT, GND | VCC, GND and SA0 |

## UART protocol

| | |
|---|---|
| `d <l> <r>` | drive, -100 to 100 % per motor; brakes after 0.3 s without a new command |
| `l`, `r`, `b <p>` | left, right or both motors for 3 s |
| `s` | brake |
| `test` | each motor forward and back |
| `e` | encoder counts `enc <left> <right>` (PIO, x4 quadrature, left GP14/15, right GP0/1) |
| `i` | IMU `imu <qw> <qx> <qy> <qz> <gx> <gy> <gz> <ax> <ay> <az>`: orientation from the chip's own fusion, deg/s, g; in the axes of the chip (mounting: `imu_link` in `kiesel_description`) |
| `ping`, `?` | answer `pong` / status |
