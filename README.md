# `codebase_remoter` — Professional RC Remote Controller

> **Companion project to `codebase`.**  
> Component-based architecture remote controller — ESP32-S3 + NRF24L01+ + joystick + OLED.  
> Reuses `shared/rc_types.h` and `drv_ssd1306` from the codebase project.  
> `rc_cmd_t` type is shared → guaranteed packet format compatibility with the car.

---

## Table of Contents

1. [System Overview](#1-system-overview)
2. [Hardware Requirements](#2-hardware-requirements)
3. [Theory Background](#3-theory-background)
   - 3.1 [NRF24L01+ and Enhanced ShockBurst](#31-nrf24l01-and-enhanced-shockburst)
   - 3.2 [Why EN_AA Must Match Between TX and RX](#32-why-en_aa-must-match-between-tx-and-rx)
   - 3.3 [ADC Joystick — Calibration and Normalisation](#33-adc-joystick--calibration-and-normalisation)
   - 3.4 [I2C Bus and SSD1306 OLED](#34-i2c-bus-and-ssd1306-oled)
4. [Pin Connections](#4-pin-connections)
   - 4.1 [NRF24L01+ Wiring](#41-nrf24l01-wiring)
   - 4.2 [Joystick Wiring](#42-joystick-wiring)
   - 4.3 [OLED Wiring](#43-oled-wiring)
   - 4.4 [Full Wiring Diagram](#44-full-wiring-diagram)
5. [Component Architecture](#5-component-architecture)
6. [Packet Format](#6-packet-format)
7. [OLED Display Layout](#7-oled-display-layout)
8. [Building and Flashing](#8-building-and-flashing)
9. [Changing Pins](#9-changing-pins)
10. [Troubleshooting](#10-troubleshooting)

---

## 1. System Overview

```
   ╔══════════════════════════════════════════════════════════╗
   ║              codebase_remoter (this device)              ║
   ║                                                          ║
   ║  GPIO4 ──► adc_joy (VX/steering)                        ║
   ║  GPIO5 ──► adc_joy (VY/throttle)    ┌──────────────┐    ║
   ║                │                    │ OLED 128×64  │    ║
   ║                ▼                    │              │    ║
   ║         joy_data_t {vx,vy}          │CODEBASE REM. │    ║
   ║                │                    │VX: +0.85     │    ║
   ║                ▼                    │VY: +0.42     │    ║
   ║         rc_cmd_t {vx,vy,seq}        │SEQ:00001234  │    ║
   ║         (from shared/rc_types.h)    │OK:245 MISS:3 │    ║
   ║                │                    │CH:76  50Hz   │    ║
   ║                ▼                    └──────────────┘    ║
   ║         drv_nrf24_tx                                     ║
   ║         nrf24_tx_send()                                  ║
   ║                │                                         ║
   ╚════════════════│═════════════════════════════════════════╝
                    │ 2.4 GHz, ESB, CH76, 1 Mbps, 50 Hz
                    ▼
   ╔══════════════════════════════════════════════════════════╗
   ║              codebase (car — receiving end)              ║
   ║                                                          ║
   ║  drv_nrf24l01  (RX mode, same channel & address)        ║
   ║       │                                                   ║
   ║       ▼                                                   ║
   ║  mid_input → input_mux → ctl_main → motor + servo        ║
   ╚══════════════════════════════════════════════════════════╝
```

**Data flow rate:** 50 packets/second × 12 bytes = 600 B/s RF payload.  
**Latency:** Joystick read → NRF TX → car RX ≈ 1–2 ms (dominated by RF on-air time).

---

## 2. Hardware Requirements

| Component | Qty | Notes |
|-----------|-----|-------|
| ESP32-S3 dev board | 1 | Same MCU family as the car |
| NRF24L01+ module | 1 | 2.4 GHz SPI radio, 8-pin |
| 100 µF capacitor | 1 | Electrolytic, across NRF VCC–GND |
| Dual-axis joystick module | 1 | KY-023 or similar (VRx/VRy/GND/VCC) |
| SSD1306 OLED 128×64 | 1 | I2C, 4-pin version |
| Breadboard + jumper wires | — | |
| USB cable | 1 | Programming / power |

> **3.3V rule:** NRF24L01+ and joystick module must both be powered from 3.3V, not 5V. The ESP32-S3 dev board provides a 3.3V pin.

---

## 3. Theory Background

### 3.1 NRF24L01+ and Enhanced ShockBurst

The NRF24L01+ is a 2.4 GHz single-chip transceiver by Nordic Semiconductor.

**Physical layer:**
```
2.4 GHz ISM Band: 2400–2483.5 MHz
Channels: 0–125, each 1 MHz wide.
Channel 76 = 2476 MHz (used by this project)

         ┌────────────────────────────────────────────┐
  2400   │░░░░░░WiFi Ch1░░░░░░│     │░░WiFi Ch6░░░│   │ 2500
  MHz    │                    │     │             │   │ MHz
         │                             ▲               │
         │                           CH76             │
         │                         (this project)     │
         └────────────────────────────────────────────┘
```

**Registers that control TX mode:**

| Register | Address | Value set | Meaning |
|----------|---------|-----------|---------|
| CONFIG | 0x00 | 0x0E | TX mode, PWR_UP, 2-byte CRC |
| EN_AA | 0x01 | 0x01 | Auto-ack on pipe 0 |
| SETUP_AW | 0x03 | 0x03 | 5-byte address width |
| SETUP_RETR | 0x04 | 0x13 | 1 retry, 500 µs between retries |
| RF_CH | 0x05 | 76 | Channel 76 = 2476 MHz |
| RF_SETUP | 0x06 | 0x06 | 1 Mbps, 0 dBm TX power |
| TX_ADDR | 0x10 | 0xE7E7E7E7E7 | 5-byte pipe address (default) |
| RX_ADDR_P0 | 0x0A | 0xE7E7E7E7E7 | Must match TX_ADDR for ACK |

**Transmission sequence:**
```
  remoter code                      NRF24L01+ chip
       │                                  │
       │── W_TX_PAYLOAD + 12 bytes ──────►│ (load FIFO)
       │                                  │
       │── CE high ≥ 10 µs ──────────────►│
       │                                  │ transmits packet on-air (~160 µs)
       │◄── CE low                        │
       │                                  │ waits for ACK from car (~130 µs)
       │                                  │
       │    [ car receives, sends ACK ]    │
       │                                  │
       │── poll STATUS.TX_DS ─────────────│ (bit 5 set when ACK received)
       │── clear TX_DS flag ─────────────►│ (write 1 to STATUS bit 5)
       │                                  │
  next 20ms tick                          │
```

**Total time budget per packet:**
```
  Packet TX time:   ~160 µs  (preamble + 5B addr + 12B payload + 2B CRC)
  ACK wait:         ~130 µs
  Total per packet: ~290 µs
  Budget at 50 Hz:  20,000 µs
  Margin:           19,710 µs (98.5% free!)
```

---

### 3.2 Why EN_AA Must Match Between TX and RX

This is the single most important NRF24 compatibility rule.

**Legacy ShockBurst packet** (EN_AA = 0 on TX):
```
┌──────────┬───────────┬────────────────┬─────────┐
│ Preamble │  Address  │    Payload     │   CRC   │
│  1 byte  │  5 bytes  │  N bytes       │ 1-2 byte│
└──────────┴───────────┴────────────────┴─────────┘
```

**Enhanced ShockBurst packet** (EN_AA = 1 on TX):
```
┌──────────┬───────────┬─────────┬────────────────┬─────────┐
│ Preamble │  Address  │ PCF(9b) │    Payload     │   CRC   │
│  1 byte  │  5 bytes  │ 9 bits  │  N bytes       │ 2 bytes │
└──────────┴───────────┴─────────┴────────────────┴─────────┘
                         ▲
           Packet Control Field: 6-bit payload length +
           2-bit PID + 1-bit NO_ACK flag
           (NOT PRESENT in legacy mode!)
```

If the TX uses EN_AA=1 (ESB) and the RX uses EN_AA=0 (legacy), the RX's payload decode window is shifted by 9 bits — every byte is corrupted. The car's receiver uses EN_AA=1, so the remoter must too.

---

### 3.3 ADC Joystick — Calibration and Normalisation

**ESP32-S3 ADC1 channel → GPIO mapping:**
```
ADC1_CH0 = GPIO1     ADC1_CH5 = GPIO6
ADC1_CH1 = GPIO2     ADC1_CH6 = GPIO7
ADC1_CH2 = GPIO3     ADC1_CH7 = GPIO8
ADC1_CH3 = GPIO4  ← VX in this project
ADC1_CH4 = GPIO5  ← VY in this project
```

**Full signal path:**
```
Joystick pot → millivolts → calibrated mV → normalised → dead-zone

  Physical:  0V ────────── ~1.65V ────────── 3.3V
  Raw ADC:   0 ──────────── 2048 ──────────── 4095
  Cal mV:    0 mV ─────── 1650 mV ────────── 3300 mV
  Normalised:-1.0 ──────── 0.0 ────────────── +1.0
  Dead-zone: -1.0 ──── -0.08 | 0.0 | +0.08 ──── +1.0
                          (forced to 0.0)
```

**IDF v6 ADC calibration (`adc_cali`):**  
Raw ADC counts are not linearly proportional to voltage due to internal reference variation. IDF v6 provides curve-fitting calibration that maps raw counts to accurate millivolts. The calibration coefficients are stored in eFuse at the factory.

**Centre auto-calibration:**
```c
// At startup, with joystick at rest:
long sum = 0;
for (int i = 0; i < 16; i++) {
    sum += read_mv(ch);  // read calibrated mV
}
centre_mv = sum / 16;   // e.g. 1623 mV

// At runtime:
float v_norm = (mv - centre_mv) / centre_mv;
// If mv = 2400: v_norm = (2400 - 1623) / 1623 = +0.479
// If mv = 800:  v_norm = (800 - 1623) / 1623 = -0.507
```

---

### 3.4 I2C Bus and SSD1306 OLED

I2C uses two wires shared by all devices on the bus:

```
ESP32-S3 GPIO8 (SDA) ─────┬──── SSD1306 SDA
                           │
ESP32-S3 GPIO9 (SCL) ─────┼──── SSD1306 SCL
                           │
ESP32-S3 3.3V ─────┬── 4.7kΩ ──┤ (pull-up to SDA)
                   └── 4.7kΩ ──┘ (pull-up to SCL)

Note: ESP32-S3 has internal pull-ups enabled via software.
External 4.7kΩ pull-ups are recommended for cable > 30cm.
```

**I2C address:** The SSD1306 responds to address 0x3C (default, ADDR pin = GND) or 0x3D (ADDR pin = VCC). Most cheap modules use 0x3C.

**Fast mode (400 kHz):** This project uses 400 kHz I2C. A full screen flush (1024 bytes) takes:
```
  1024 bytes × 9 bits/byte / 400,000 Hz ≈ 23 ms
```
That's why the display is updated at only 10 Hz — flushing at 50 Hz would take 23 ms/20 ms > 100% of the control period, blocking everything.

---

## 4. Pin Connections

### 4.1 NRF24L01+ Wiring

```
NRF24L01+ Module (front view — antenna pointing up):
  ┌───────────────────────┐
  │      ┌─────────┐      │
  │      │ antenna │      │
  │      └─────────┘      │
  │  ┌──┐            ┌──┐ │
  │  │ 2│ VCC   GND │1 │ │
  │  │ 4│ CSN   CE  │3 │ │
  │  │ 6│ MOSI  SCK │5 │ │
  │  │ 8│ IRQ   MISO│7 │ │
  │  └──┘            └──┘ │
  └───────────────────────┘
  (pin 1 = bottom-left when antenna is at top)
```

| NRF24 Pin | NRF24 Signal | → ESP32-S3 GPIO | Notes |
|-----------|-------------|-----------------|-------|
| 1 | GND | GND | |
| 2 | VCC (3.3V) | 3.3V | Add 100µF cap |
| 3 | CE | **GPIO 14** | |
| 4 | CSN | **GPIO 10** | |
| 5 | SCK | **GPIO 12** | |
| 6 | MOSI | **GPIO 11** | |
| 7 | MISO | **GPIO 13** | |
| 8 | IRQ | Not connected | TX-only, unused |

> **⚠️ Critical:** Add a 100 µF electrolytic capacitor between VCC and GND on the NRF24 module. The NRF24L01+ draws current spikes up to 15 mA during RF transmission. Without the capacitor, the voltage dips during these spikes corrupt SPI communication.

---

### 4.2 Joystick Wiring

```
Joystick Module (KY-023):
   ┌──────────────┐
   │  ▄▀▀▀▀▀▀▀▄  │
   │  █ stick █  │
   │  ▀▄▄▄▄▄▄▄▀  │
   │              │
   │ GND          │───► ESP32-S3 GND
   │ +5V/VCC      │───► ESP32-S3 3.3V   ← ⚠️ 3.3V NOT 5V!
   │ VRx          │───► ESP32-S3 GPIO4  (ADC1_CH3, steering)
   │ VRy          │───► ESP32-S3 GPIO5  (ADC1_CH4, throttle)
   │ SW           │    (not connected)
   └──────────────┘
```

| Joystick Pin | Function | ESP32-S3 | GPIO | ADC Channel |
|-------------|----------|----------|------|-------------|
| GND | Ground | GND | — | — |
| VCC | Supply | 3.3V | — | — |
| VRx | X-axis (steering) | **ADC input** | **GPIO 4** | ADC1_CH3 |
| VRy | Y-axis (throttle) | **ADC input** | **GPIO 5** | ADC1_CH4 |
| SW | Push button | — | Not used | — |

---

### 4.3 OLED Wiring

```
SSD1306 128×64 OLED (I2C, 4-pin):
  ┌─────────────────────────────┐
  │ ┌──────────────────────┐    │
  │ │                      │    │
  │ │    display area      │    │
  │ │    128 × 64 pixels   │    │
  │ │                      │    │
  │ └──────────────────────┘    │
  │ [GND] [VCC] [SCL] [SDA]     │
  └─────────────────────────────┘
```

| OLED Pin | Function | ESP32-S3 GPIO |
|----------|----------|---------------|
| GND | Ground | GND |
| VCC | 3.3V power | 3.3V |
| SCL | I2C clock | **GPIO 9** |
| SDA | I2C data | **GPIO 8** |

---

### 4.4 Full Wiring Diagram

```
              ESP32-S3 Dev Board
    ┌────────────────────────────────────────┐
    │                                        │
    │  ┌─────┐                               │
    │  │ USB │  (power + programming)        │
    │  └─────┘                               │
    │                                        │
    │  3.3V ──────────────┬──────────────┬───┤
    │                     │              │   │
    │                   [NRF VCC]     [Joy+] │
    │                   + 100µF           │   │
    │                     │              │   │
    │  GND  ──────────────┼──────────────┼───┤
    │                     │              │   │
    │                   [NRF GND]    [Joy GND]│
    │                                        │
    │  GPIO 4 ────────────────────► Joy VRx  │  (ADC1_CH3, steering)
    │  GPIO 5 ────────────────────► Joy VRy  │  (ADC1_CH4, throttle)
    │                                        │
    │  GPIO 10 ───────────────────► NRF CSN  │
    │  GPIO 11 ───────────────────► NRF MOSI │
    │  GPIO 12 ───────────────────► NRF SCK  │
    │  GPIO 13 ───────────────────► NRF MISO │
    │  GPIO 14 ───────────────────► NRF CE   │
    │                                        │
    │  GPIO 8 ────────────────────► OLED SDA │  (I2C data)
    │  GPIO 9 ────────────────────► OLED SCL │  (I2C clock)
    │  3.3V ──────────────────────► OLED VCC │
    │  GND ───────────────────────► OLED GND │
    └────────────────────────────────────────┘

Complete pin table:
┌────────────────┬──────────────┬────────────────────────────┐
│ ESP32-S3 GPIO  │ Connected to │ Notes                      │
├────────────────┼──────────────┼────────────────────────────┤
│ 3.3V           │ NRF VCC      │ + 100µF electrolytic cap   │
│ 3.3V           │ Joystick VCC │ NOT 5V — ADC max is 3.3V   │
│ 3.3V           │ OLED VCC     │                            │
│ GND            │ NRF GND      │                            │
│ GND            │ Joystick GND │                            │
│ GND            │ OLED GND     │                            │
│ GPIO 4         │ Joystick VRx │ Steering, ADC1_CH3         │
│ GPIO 5         │ Joystick VRy │ Throttle, ADC1_CH4         │
│ GPIO 8         │ OLED SDA     │ I2C data                   │
│ GPIO 9         │ OLED SCL     │ I2C clock                  │
│ GPIO 10        │ NRF CSN      │ SPI chip select            │
│ GPIO 11        │ NRF MOSI     │ SPI data out               │
│ GPIO 12        │ NRF SCK      │ SPI clock                  │
│ GPIO 13        │ NRF MISO     │ SPI data in                │
│ GPIO 14        │ NRF CE       │ NRF chip enable            │
└────────────────┴──────────────┴────────────────────────────┘
```

---

## 5. Component Architecture

```
codebase_remoter/
├── CMakeLists.txt              ← EXTRA_COMPONENT_DIRS points to codebase/components
├── components/
│   ├── drv_nrf24_tx/           ← NRF24 TX-only driver (own component)
│   │   ├── CMakeLists.txt
│   │   ├── include/nrf24_tx.h
│   │   └── nrf24_tx.c
│   └── drv_adc_joy/            ← Joystick driver (own component)
│       ├── CMakeLists.txt
│       ├── include/adc_joy.h
│       └── adc_joy.c
└── main/
    ├── CMakeLists.txt          ← REQUIRES: shared, drv_nrf24_tx, drv_adc_joy, drv_ssd1306
    ├── app_config.h            ← all GPIO numbers here
    └── main.c                  ← 50 Hz loop

Shared from codebase/components/ (via EXTRA_COMPONENT_DIRS):
    shared/                     ← rc_types.h (rc_cmd_t definition)
    drv_ssd1306/                ← OLED driver (reused unchanged)
```

**Why share from codebase?**  
The most important shared item is `rc_cmd_t` in `shared/rc_types.h`:
```c
typedef struct __attribute__((packed)) {
    float vx;        // steering  [-1.0, +1.0]  4 bytes
    float vy;        // throttle  [-1.0, +1.0]  4 bytes
    uint32_t seq;    // sequence counter         4 bytes
} rc_cmd_t;          // total: 12 bytes
```
If the car's packet format changes (e.g., a new field is added), the remoter automatically picks up the change because it uses the same header file.

---

## 6. Packet Format

Every 20 ms (50 Hz), the remoter sends:

```
On-wire bytes (12 bytes, little-endian floats):
Byte  0- 3: vx  (IEEE 754 float, steering)
Byte  4- 7: vy  (IEEE 754 float, throttle)
Byte  8-11: seq (uint32_t, monotonically increasing)

Example (VX=+0.5, VY=+1.0, SEQ=42):
  vx = 0x3F000000 → bytes: 00 00 00 3F
  vy = 0x3F800000 → bytes: 00 00 80 3F
  seq = 42        → bytes: 2A 00 00 00
  Full: 00 00 00 3F  00 00 80 3F  2A 00 00 00
```

The RF channel is 76 (2476 MHz). The pipe address is the NRF24 power-on default (0xE7E7E7E7E7). These match `drv_nrf24l01` on the car side.

---

## 7. OLED Display Layout

```
┌──────────────────────┐  ← 128 pixels wide
│CODEBASE REMOTER      │  row 0 — project name
│VX: +0.85             │  row 1 — current steering command
│VY: +0.42             │  row 2 — current throttle command
│SEQ: 00001234         │  row 3 — packet sequence counter
│OK:245  MISS:3        │  row 4 — TX success vs miss stats
│CH:76  50Hz           │  row 5 — RF channel and TX rate
└──────────────────────┘
```

**VX axis:** Steering. Push joystick left → VX approaches -1.0. Push right → +1.0.  
**VY axis:** Throttle. Push forward → VY approaches +1.0. Pull back → -1.0.  
**MISS:** Packets where the car did not ACK. Normal to see a few at startup before the car is ready. Sustained > 10% MISS indicates a problem.

---

## 8. Building and Flashing

```bash
cd ~/esp_ws/s3/basic_tutorial/codebase_remoter

# Build
idf.py build

# Flash + monitor
idf.py -p /dev/ttyUSB0 flash monitor
```

**Expected build output:**
```
codebase_remoter.bin binary size ~237 KB. 77% free.
Project build complete.
```

**Expected startup log:**
```
I (xxx) remoter: codebase_remoter booting
I (xxx) ssd1306: OLED 128x64 ready at 0x3C
I (xxx) nrf_tx: NRF24 TX ready  ch=76 pl=12 CONFIG=0x0E
I (xxx) adc_joy: joy init OK  ctr_vx=1643mV ctr_vy=1671mV
I (xxx) remoter: running — 50 Hz NRF24 TX
```

**Verify CONFIG=0x0E:**
```
0x0E = 0b00001110
         ||||||||
         |||||||└─ PRIM_RX=0  → transmitter mode ✓
         ||||||└── PWR_UP=1   → powered on ✓
         |||||└─── CRCO=1     → 2-byte CRC ✓
         ||||└──── EN_CRC=1   → CRC enabled ✓
         |||└───── MASK_MAX_RT=0 → IRQ on MAX_RT ✓
         ||└────── MASK_TX_DS=0  → IRQ on TX_DS ✓
         |└─────── MASK_RX_DR=0  → IRQ on RX_DR ✓
         └──────── reserved=0 ✓
```

---

## 9. Changing Pins

Edit `main/app_config.h` — this is the only file you need to change:

```c
/* ─── NRF24L01+ SPI pins ─────────────────────────────── */
#define APP_NRF_MOSI     11    // ← SPI data out to NRF MOSI
#define APP_NRF_MISO     13    // ← SPI data in from NRF MISO
#define APP_NRF_SCK      12    // ← SPI clock
#define APP_NRF_CSN      10    // ← SPI chip select (active LOW)
#define APP_NRF_CE       14    // ← NRF chip enable
#define APP_NRF_CHANNEL  76    // ← MUST match APP_NRF_CHANNEL in codebase!

/* ─── Joystick ADC ───────────────────────────────────── */
// ESP32-S3 ADC1 GPIO map:
//   CH0=GPIO1, CH1=GPIO2, CH2=GPIO3, CH3=GPIO4,
//   CH4=GPIO5, CH5=GPIO6, CH6=GPIO7
#define APP_ADC_UNIT_ID  1     // ADC unit (1 = ADC1)
#define APP_JOY_VX_CH    3     // ← ADC1_CH3 = GPIO4 (steering)
#define APP_JOY_VY_CH    4     // ← ADC1_CH4 = GPIO5 (throttle)
#define APP_JOY_DEADZONE 0.08f // ← dead-zone ±8%

/* ─── I2C + OLED ─────────────────────────────────────── */
#define APP_I2C_SDA      8     // ← I2C data GPIO
#define APP_I2C_SCL      9     // ← I2C clock GPIO
#define APP_OLED_ADDR    0x3C  // ← 0x3C or 0x3D
```

**RF channel synchronisation:** `APP_NRF_CHANNEL` in `codebase_remoter/main/app_config.h` must equal `APP_NRF_CHANNEL` in `codebase/main/app_config.h`. Both default to 76.

---

## 10. Troubleshooting

### CONFIG register reads 0x00
NRF24 SPI wiring problem. Checklist:
1. Is VCC at 3.3V? (measure with multimeter)
2. Is CSN connected to GPIO 10 (not GND)?
3. Are MOSI/MISO/SCK all connected correctly?
4. Is the decoupling cap present?

### CONFIG reads 0xFF
CSN pin is floating HIGH permanently — SPI transactions complete but address byte arrives as 0xFF. Check CSN is connected to GPIO 10 and that GPIO 10 drives LOW during init.

### MISS counter > 50%
| Cause | Fix |
|-------|-----|
| Car firmware not loaded | Flash `codebase` to the car first |
| Wrong RF channel | Both must be channel 76 |
| Distance > 30 m | Move closer, or add NRF24L01+PA+LNA module |
| Metal obstruction | NRF24 line-of-sight range drops near metal |
| Bad decoupling cap | Replace 100 µF cap on NRF VCC |

### Joystick axis reversed
Push joystick forward but car goes backward?
```c
// In main/main.c, negate the axis:
cmd.vy = -joy.vy;  // flip throttle direction
```
Or swap VRx ↔ VRy by changing `APP_JOY_VX_CH` ↔ `APP_JOY_VY_CH`.

### OLED shows "OLED 128x64 ready at 0x3C" in log but screen is blank
1. Check VCC is actually 3.3V on the OLED module
2. SDA/SCL may be swapped — try swapping GPIO 8 and GPIO 9
3. Try I2C address 0x3D: change `APP_OLED_ADDR 0x3C` → `0x3D`

### Car moves without touching joystick
Dead-zone too small. Increase in app_config.h:
```c
#define APP_JOY_DEADZONE 0.12f   // increase from 0.08 to 0.12
```
Also ensure joystick is NOT touched during power-on (centre calibration period).

### Build error: "rc_types.h not found"
The `codebase_remoter` CMakeLists.txt uses `EXTRA_COMPONENT_DIRS` to point to `../codebase/components`. The `codebase` project must be present at that relative path. If you moved `codebase_remoter`, update the path in `CMakeLists.txt`:
```cmake
set(EXTRA_COMPONENT_DIRS
    "${CMAKE_CURRENT_SOURCE_DIR}/components"
    "/absolute/path/to/codebase/components"   # ← update this
)
```

---

*Built with ESP-IDF v6.0.1 · Target: ESP32-S3 · Companion: `codebase` car project*
