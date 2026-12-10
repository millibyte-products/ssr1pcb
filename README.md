# SSR1PCB
An ESP32 Motor Control board for the TMAx SR1.
Integrates USB Power Delivery at 100W (use appropriate cabling)

:warning: **This device can use dangerous amounts of power**: Device may become very hot in use and may present a fire hazard. Operate at own risk.
Device can draw up to 100W from a compatible power supply. Ensure all cabling and any power devices are rated for 100W (20V at 5A).
Device may present a shock hazard. Device may present a burn hazard.

## Hardware V2.0
![hardware v2.0 pinout](hardware/v2.0/SSR1PCB_v2.0_pinout.png "SSR1PCB HW v2.0 pinout")

HW v2.0 (silkscreen `HWv2.0a`) is a redesign around an **ESP32-S3-WROOM-1** with native USB. The board outline, the two motor cut-outs and the encoder position are unchanged from v1.x, so it drops into the same SSR1 mount.

| | HW v1.7 | HW v2.0 |
| --- | --- | --- |
| MCU | ESP32-WROOM-32E + CP2102 USB-UART | ESP32-S3-WROOM-1-N4 (4 MB flash, no PSRAM), native USB |
| Motor driver | DRV8313 | MS8313 (DRV8313-compatible), nSLEEP/nRESET/nFAULT wired to the ESP |
| Encoder | MT6701QT-STD (QFN) | MT6701CT-STD-R (SOP-8), SSI, same sensing centre |
| USB-PD sink | CH224K | CH224A, 20 V / 5 A (100 W) |
| Rails | 20 V, 12 V, 5 V, 3.3 V | 20 V, 5 V, 3.3 V (12 V rail removed) |
| Fan | 5 V / 12 V switchable | 4-pin PWM fan header, **5 V only**, PWM + tach |
| Expansion | 6 user IO + I2C header | USR1 (3 GPIO), hall header, JST-SH 1.0 I2C (Qwiic/STEMMA QT pin order) |
| Indicators | — | SYS LED (GPIO1), V20STAT LED (20 V rail present) |

### Board shape
* Outline: 38.1 × 76.2 mm, 2.54 mm corner radius (x ±19.05, y −6.35 … 69.85 mm, origin at the encoder sensing centre).
* Motor cut-outs: 2 × Ø7.0 mm at (±13.44, 13.44) mm.
* Mounting: 4 × M2 plated holes (Ø2.2 mm, Ø4.4 mm pad) at (±14.99, 0) and (±14.99, 65.79) mm.
* The ESP32-S3 antenna overhangs the right-hand edge (keep metal clear of it), and the MOT right-angle header pins overhang the left-hand edge.
* Outline DXF: [hardware/v2.0/SSR1PCB_v2.0_outline.dxf](hardware/v2.0/SSR1PCB_v2.0_outline.dxf) (layers `OUTLINE`, `CUTOUT`, `MOUNT_HOLE_2.2`, `MOUNT_PAD_4.4`, `ENCODER_CENTRE`).

| Top | Bottom |
| --- | --- |
| ![v2.0 top](hardware/v2.0/SSR1PCB_v2.0_top.png "HW v2.0 top") | ![v2.0 bottom](hardware/v2.0/SSR1PCB_v2.0_bottom.png "HW v2.0 bottom") |

### Pinout (HW v2.0)
Pin 1 is the square pad. GPIO numbers are ESP32-S3 GPIOs (Arduino pin numbers).

| Connector | Pin | Signal | GPIO | Notes |
| --- | --- | --- | --- | --- |
| MOT | 1 / 2 / 3 | Motor phase M1 / M2 / M3 | — | MS8313 outputs, right-angle 2.54 mm header |
| HALL | 1 | GND | — | |
| HALL | 2 | 3V3 | — | |
| HALL | 3 | Hall / home sensor | GPIO14 | |
| USR1 | 1 | User IO | GPIO11 | no power pins on this header |
| USR1 | 2 | User IO | GPIO10 | |
| USR1 | 3 | User IO | GPIO9 | |
| I2C (JST-SH 1.0) | 1 | GND | — | Qwiic / STEMMA QT order, 4.7 k pull-ups on board |
| I2C | 2 | 3V3 | — | |
| I2C | 3 | SDA | GPIO4 | |
| I2C | 4 | SCL | GPIO5 | |
| FAN (Molex 47053) | 1 | GND | — | standard 4-pin PC fan pinout |
| FAN | 2 | 5V | — | |
| FAN | 3 | Tach | GPIO18 | |
| FAN | 4 | PWM | GPIO8 | |
| BOOT button | | GPIO0 | GPIO0 | hold while powering up for download mode |
| RST button | | EN | — | |
| SYS LED | | Status | GPIO1 | |

On-board peripherals:

| Function | GPIO |
| --- | --- |
| MS8313 enable (EN1/2/3 tied) | GPIO35 |
| MS8313 IN1 / IN2 / IN3 | GPIO36 / GPIO37 / GPIO38 |
| MS8313 nSLEEP / nRESET / nFAULT | GPIO21 / GPIO47 / GPIO48 |
| MT6701 SSI CSN / CLK / DATA | GPIO39 / GPIO40 / GPIO41 |
| Native USB D− / D+ | GPIO19 / GPIO20 |
| UART0 TX / RX | GPIO43 / GPIO44 (no connector) |
| SENSE_3V3 / SENSE_5V / SENSE_VPD | GPIO6 / GPIO2 / GPIO7 — **not wired on v2.0** |

### USB ports (HW v2.0)
* **USB-PD** negotiates 20 V for the motor and powers the whole board. Use a 100 W (5 A) cable and supply.
* **USB-DATA** connects to the ESP32-S3's native USB (programming, serial console). A TS3USB221 mux routes the ESP's USB to this port whenever it is powered. Otherwise the ESP's USB goes to the PD port's data lines.
* :warning: The v2.0 USB-DATA port has no CC pull-down resistors. **Use a USB-A to USB-C cable** on the DATA port. A USB-C to USB-C cable from a USB-C host will neither power nor enumerate the board.
* The board enumerates as Espressif USB-Serial/JTAG (`303a:1001`) and needs no driver.

### Firmware (HW v2.0)
Use the `ssr1_pcb_v2` build from the [Millibyte TCodeESP32 releases](https://github.com/millibyte-products/TCodeESP32/releases). The Millibyte Flasher in each release has a `ssr1_pcb_v2` bundle. Pick it explicitly (`--board ssr1_pcb_v2`), because the SR6PCB has the same USB id.
For manual setup over serial, the v2.0 board type is `10`:
```
#board-type 10
$save
#restart
```

### Design files (HW v2.0)
[hardware/v2.0](hardware/v2.0): Gerbers, BOM (`.xlsx` and `.csv`), netlist, Altium-format schematic export, renders and pinout source (`.svg`).

## Hardware V1.7
![hardware v1.7 pcb](hardware/HW_Front_1.7.jpg "Hardware Version 1.7")
### USB PD
USB power delivery port can sink up to 5A at 20V, meeting the maximum 100W USB PD standard.
When operated at maximum power, a cable rated for 100W should be used and power supply rated for 100W should be used.
Device does not operate as a power source.

It may be possible to use a 65W power delivery device, or any other supporting 20V delivery, however this may result in degraded performance.

### USB Data
A second usb port is used for data and low voltage programming.
When using this port without the PD port, any motors or other high draw loads should be disconnected from the board.
PD operation will energize the 5V power domain, but is disconnected from the 5V rail of the port.
### External power
The power regulators are exposed through user accessable pins.
A 12V, 5V, 3.3V and PD rail (20V) are exposed.
20V total draw should not exceed 5A.

Note: most 2.54mm headers are not rated for more than 1A per pin. Excercise caution when drawing current from the power rails.
:warning: The 12V power supply is limited to 3A internally, but may be limited by the maximum power of the PD interface during operation.
:warning: The 5V power supply is limited to 3A internally, but may be limited by the maximum power of the PD interface during operation. The 3V3 supply depends on the 5V rail, and may be adversely effected by excessive current draw.
:warning: The 3.3V total draw should not exceed 500mA. Using the 3.3V power rail may adversely effect the operation of the ESP32.

Fan voltage may be selected by using the on board switch. Voltage is switchable between 5V and 12V. Do not use a 5V rated fan with a selected voltage of 12V.
## Pinout
![hwv1.7 pinouts](hardware/SR1PCB_v1.7_pinout.png "Pinouts")
1) ESP32 uses multiplexed peripherals, hardware assignments are recomended
2) SPI (vspi) Pins required to access encoder
:warning: The labels on the PCB do not correspond to GPIOs

| Pin | Board Label | Arduino GPIO | Function/Description |
| --- | ----------- | ------------ | -------------------- |
|   7 |           - |       GPIO35 | FAN TACH             |
|   8 |           - |       GPIO32 | FAN PWM              |
|   9 |         IO4 |       GPIO33 | User IO 4            |
|  10 |         IO3 |       GPIO25 | User IO 3            |
|  11 |         IO2 |       GPIO26 | User IO 2            |
|  12 |         IO1 |       GPIO27 | User IO 1            |
|  13 |        HALL |       GPIO14 | User / Hall Effect   |
|  14 |         IO0 |       GPIO12 | User IO 0            |
|  13 |         IO5 |       GPIO13 | User IO 5            |
|  23 |           - |       GPIO15 | FOC N_FAULT          |
|  24 |           - |        GPIO2 | FOC IN1              |
|  25 |        BOOT |         BOOT | BOOT                 |
|  26 |           - |        GPIO4 | FOC Enable           |
|  27 |           - |       GPIO16 | FOC IN2              |
|  28 |           - |       GPIO17 | FOC IN3              |
|  29 |           - |        GPIO5 | SSI/SPI CS           |
|  30 |           - |       GPIO18 | SSI/SPI CLK          |
|  31 |           - |       GPIO19 | SSI DATA/SPI MISO    |
|  33 |         SCL |       GPIO21 | I2C SCL              |
|  34 |           - |       RXD0   | UART (usb reserved)  |
|  35 |           - |       TXD0   | UART (usb reserved)  |
|  36 |         SDA |       GPIO22 | I2C SDA              |

## Peripherals
Onboard peripherals include
* MT6701QT-STD rotary encoder in SSI mode, wired to vpsi interface (GPIO5,18,19)
* DRV8313PWPR FOC controller (GPIO2,4,16,17)
* CP2102-GMR USB-UART transcoder/controller (TX,RX)
* I2C for user peripherals (GPIO21,22)

## Software
Millibyte firmware is available for the SSR1PCB, see [the github repository](https://github.com/millibyte-products/TCodeESP32)

### Browser-based Configuration
After flashing the device and configuring the wifi, navigate to the settings page (tcode.local or via the device IP) and select SSR1PCB from the device type dropdown. The device must be restarted before settings will apply.

HW v2.0 boards ship with the `ssr1_pcb_v2` firmware and lock the board type to `SSR1PCB V2.0` (see [Firmware (HW v2.0)](#firmware-hw-v20)).

### Manual (serial) Configuration
For manual setup, connect to the device with a serial terminal program (`PuTTY`, `screen`, or other application), the default baud rate is 115200.
To setup wifi:
```
#wifi-ssid <your wifi name>
#wifi-pass <yor wifi password>
$save
#restart
```
To set SSR1 board configuration
```
#board-type 5
$save
#restart
```

### Troubleshooting/FAQ
:warning:
#### My motor wont spin
Check that the 20V rail is powered (USB PC) with a source that is 100W certified.
Ensure cable used is 100W certified.
#### My motor wont spin/vibrates
Check that you have not screwed too far into the motor and damaged the coils.
Replace motor if so.
#### My motor spins initially, then just vibrates
Check encoder magnet orientation. Incorrect orientation will cause unpredictable motor behavior. N/S poles must be orthogonal to encoder.
A cube magnet is recommended for ease of alignment. Rotate your magnet until a configuration works. Disk magnets may be oriented long-ways (in this case, it is recommended to replace the magnet with a cube magnet)
#### (HWv1.3) My device is stuck in bootloader when connected to PD only
This is a hardware bug. It is fixed in HWv1.4 or later. Do not follow these insructions for HWv1.4+
Pressing the reset (EN) button should reboot the device into normal operation.
Users may remove C8 (on the underside, near the usb ports) at their own risk. Desolder the cap, or cut it, being careful not to damage the pads or traces.
#### My device is getting very hot with only USB data connected
Some USB power supplies can overdrive the 3v3 rail. This can be mitigated by cutting the 3v3 line that supplies the CP2102. This does not impact the function of the device.
#### (HWv2.0) My computer doesn't see the board
Use a USB-A to USB-C cable on the **USB-DATA** port. v2.0 has no CC pull-downs on that port, so a USB-C to USB-C cable won't power or enumerate it. If the board is stuck in download mode after flashing, press RST.
#### (HWv2.0) Where are the 12V rail and the fan voltage switch?
Both were removed in v2.0. The fan header is 5V only, with PWM (GPIO8) and tach (GPIO18).
