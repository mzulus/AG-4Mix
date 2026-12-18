# AG 4Mix — mapa połączeń / Wiring map

**„Potwierdzone kodem” oznacza przypisanie w źródłach, nie oględziny lub pomiar przewodu.**

| ID | Sekcja | Źródło / pin | Cel / pin | Status |
|---|---|---|---|---|
| A1 | Power | PSU 12 V DC: `+12 V` | DC/DC A: `IN+` | User confirmed |
| A2 | Power | PSU 12 V DC: `+12 V` | DC/DC B: `IN+` | User confirmed |
| A3 | Power | PSU 12 V DC: `+12 V` | DC/DC C: `IN+` | User confirmed |
| A4 | Power | DC/DC A: `5 V output` | DSP/CS42448 section: `5 V rated input` | User confirmed, terminal unverified |
| A5 | Power | DC/DC B: `5 V output` | ESP32 #1/#2 + DAC: `5 V rated inputs` | User confirmed, terminal unverified |
| A6 | Power | DC/DC C: `5 V output` | DUE/shield/TFT: `5 V rated input` | User confirmed, terminal unverified |
| A7 | Power | Module return: `GND` | Main PSU: `single STAR GND point` | User confirmed |
| S01 | UART | Arduino DUE: `D16 / TX2` | ESP32 #1: `GPIO16 / RX2` | Code DUE+ESP32 |
| S02 | UART | ESP32 #1: `GPIO17 / TX2` | Arduino DUE: `D17 / RX2` | Code DUE+ESP32 |
| S03 | I2C | ESP32 #1: `GPIO21 / SDA` | ADAU1452 module: `SDA` | Code ESP32 |
| S04 | I2C | ESP32 #1: `GPIO22 / SCL` | ADAU1452 module: `SCL` | Code ESP32 |
| S05 | MUTE | ESP32 #1: `GPIO26` | BS170: `Gate through 1 kOhm` | Code ESP32 |
| S06 | Joystick | Joystick: `VRx` | Arduino DUE: `A8` | Code DUE |
| S07 | Joystick | Joystick: `VRy` | Arduino DUE: `A9` | Code DUE |
| S08 | Joystick | Joystick: `SW` | Arduino DUE: `D34` | Code DUE |
| S09 | Touch | Arduino DUE: `D20/SDA` | GT9271: `SDA` | Code DUE |
| S10 | Touch | Arduino DUE: `D21/SCL` | GT9271: `SCL` | Code DUE |
| S11 | Touch | Arduino DUE: `D6` | GT9271: `RST` | Code DUE |
| S12 | Touch | Arduino DUE: `D7` | GT9271: `INT` | Code DUE |
| S13 | SD | Arduino DUE: `D5` | TFT shield microSD: `CS` | Code DUE |
| B01 | I2S | ESP32 #2: `GPIO3 / MCLK` | DAC (reported PCM5102): `SCLK / MCLK` | Code BT |
| B02 | I2S | ESP32 #2: `GPIO26 / BCLK` | DAC (reported PCM5102): `BCLK` | Code BT |
| B03 | I2S | ESP32 #2: `GPIO25 / LRCK` | DAC (reported PCM5102): `LRCK` | Code BT |
| B04 | I2S | ESP32 #2: `GPIO22 / DOUT` | DAC (reported PCM5102): `DIN` | Code BT |
| B05 | Audio | DAC: `analog L/R` | CS42448: `analog input L/R` | User confirmed; terminal unverified |
| B06 | Audio | CS42448: `digital TDM/I2S` | ADAU1452: `digital input` | System description, pinout unverified |
| U01 | UART legacy | Arduino DUE: `Serial1 @ 57600` | Unknown: `Unknown` | Code only; hardware unverified |
| U02 | TFT | BuyDisplay shield: `parallel TFT bus` | Arduino DUE: `shield connectors` | Module physically present; pinout unverified |

Szczegóły znajdują się w [PIN_MAP.csv](PIN_MAP.csv), w którym zachowano kolumny Uwagi / Notes.
