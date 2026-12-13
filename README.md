# DIY Fuel Level Gauge (STM32F411 + ST7789V2)

Fuel level gauge with a 100 Ω float sensor. Level is shown in liters.
Buttons: MODE, +, - (setup and calibration).

## Hardware
- STM32F411CE (Black Pill)
- ST7789V2 display, 240×280
- 100 Ω resistive float sensor
- 3 push buttons

## Display wiring
| Display | STM32 |
|---------|-------|
| CS      | PA6   |
| DC      | PB0   |
| MOSI    | PA7   |
| SCK     | PA5   |
| RST     | PB1   |

## Build
Open in PlatformIO and upload with ST-Link V2.

Hobby project, not a certified automotive part. Use a fuse and install at your own risk.
## Sensor wiring
```
3.3V --[R1 220R]--+--[1k]--+-- ADC (PAx)
                  |        |
           [sensor 100R] [100nF]
                  |        |
GND --------------+--------+
```
