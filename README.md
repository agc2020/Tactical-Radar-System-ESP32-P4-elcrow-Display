# Arduino-ESP32-Radarproject

A tactical sensor fusion display combining 360° LiDAR room scanning and 24GHz mmWave radar tracking, rendered on an ESP32-P4 touchscreen display with a cyberpunk-style interface.

![Platform](https://img.shields.io/badge/platform-ESP32--P4-blue)
![License](https://img.shields.io/badge/license-MIT-green)
![Status](https://img.shields.io/badge/status-active-brightgreen)
<img width="1512" height="2016" alt="image1" src="https://github.com/user-attachments/assets/e48ebdd8-7acf-4739-a3ad-772a0dd8e97f" />
<img width="2142" height="2856" alt="image0" src="https://github.com/user-attachments/assets/f8ea1677-8623-4d07-b923-27f60fe335c3" />

---

## Hardware

### Sensor Node (Sender)
| Component | Details |
|---|---|
| MCU | Heemol ESP32-S3 N16R8 DevKitC-1 |
| LiDAR | FHL-LD19 (360°, up to 12m) |
| Radar | Hi-Link RD-03D (24GHz FMCW mmWave, up to 8m) |
| IMU | LSM6DSOX (Yaw/Pitch/Roll) |
| Display | SSD1306 OLED (status) |

### Display Node (Receiver)
| Component | Details |
|---|---|
| MCU | Elecrow CrowPanel Advance ESP32-P4 5" |
| Display | 800×480 IPS RGB, ST7262 |
| Touch | GT911 capacitive |
| Audio | I2S amp via STC8H1KXX |

---

## Wiring

### ESP32-S3 Sender

**RD-03D Radar**
```
ESP32-S3 GPIO4  ← RD-03D TX   (baud 256000, 5V required)
ESP32-S3 GPIO5  → RD-03D RX
```

**FHL-LD19 LiDAR**
```
ESP32-S3 GPIO15 ← LD19 TX     (baud 230400)
ESP32-S3 GPIO16 → LD19 RX     (mostly unused)
```

> ⚠️ The RD-03D requires 5V — 3.3V is insufficient and will cause unreliable operation.

---

## Architecture

```
┌─────────────────────────────┐        WiFi AP         ┌──────────────────────┐
│      ESP32-S3 Sender        │ ══════════════════════> │  ESP32-P4 Display    │
│                             │                         │                      │
│  LD19 LiDAR  → UDP :5005   │  Binary UDP packets     │  radar_display.ino   │
│  RD-03D Radar → UDP :5006   │  LiDAR: angle+dist+int  │  LVGL + Canvas       │
│  LSM6DSOX IMU → UDP :5007   │  Radar: x,y,speed       │  Touch UI            │
│  SSD1306 OLED (local status)│  IMU:   yaw,pitch,roll  │  I2S Audio           │
└─────────────────────────────┘                         └──────────────────────┘
```

**WiFi**
- SSID: `RadarSystem`
- Password: `radarlidar2026sicher`
- Display IP: `192.168.4.2` (fixed DHCP)

---

## UDP Protocol

### LiDAR `:5005`
```
[uint8  point_count]
[int16  angle_centideg LE] × N
[uint16 distance_mm    LE] × N
[uint8  intensity      ]  × N
```
12 LD19 sub-packets are batched per UDP send (`BATCH_PACKS=12`).

### Radar `:5006`
```
[uint8  target_count  ]        (0–3)
[int16  x_mm    LE    ] × N
[int16  y_mm    LE    ] × N
[int16  speed_mm_s LE ] × N
```

### IMU `:5007`
```
[float  yaw_deg   LE]
[float  pitch_deg LE]
[float  roll_deg  LE]
```

---

## Display Features

### Boot Sequence
- Cyberpunk boot screen with live status indicators
- Boot sound synthesized in PSRAM (Neural Link — FM pad + lead sequence)
- Backlight fades in while sound plays
- Progress bar: 0% → 50% (WiFi) → 100% (sensor data) → auto-switch

### Main UI
- Full-screen radar scope (green LiDAR point cloud, persistent map)
- White radar cone (120° FOV) with pulsing ping sweep
- Red radar targets (solid core, pulsing outer ring)
- IMU gyro widget in status panel
- SLAM mode (Hector-SLAM-style scan matching, toggle top-right)

### View Toggle
Cycle through display modes via the **EYE button**:
- `ALL` — LiDAR map + radar targets
- `RADAR` — radar targets only
- `LIDAR` — LiDAR map only

### Controls
| Control | Action |
|---|---|
| Pinch zoom | Zoom in/out (2/4/8/16m) |
| ↑ ↓ buttons | Zoom in/out |
| CW/CCW buttons | Rotate map |
| H button | Re-center pan |
| M button | Mute/unmute audio |
| Volume slider | Adjust ping volume |
| SLAM button | Toggle SLAM mode |
| EYE button | Cycle view mode |

### Audio
- **Boot sound**: FM synthesis, ~2s, plays during boot
- **Sonar ping**: Submarine-style FM ping, proximity-scaled
  - Frequency: 600Hz (far) → 1600Hz (near), cubic curve
  - Interval: 1200ms (far) → 60ms (near)
  - Volume: scales with proximity

---

## Known Limitations

- **RD-03D is Doppler/FMCW**: stationary objects are invisible. Purely tangential motion also produces near-zero signal — targets may drop out even when moving.
- **Intermittent target loss**: confirmed to be within the RD-03D's own internal tracking, not firmware or WiFi transmission.
- **SLAM reboots**: occasional random reboots under SLAM load are under investigation.

---

## Repository Structure

```
Arduino-ESP32-Radarproject/
├── firmware/
│   └── lidar_radar.ino        # ESP32-S3 sender firmware
├── display/
│   ├── radar_display.ino      # ESP32-P4 display sketch
│   ├── board_config.h         # Pin definitions
│   ├── esp_panel_board_custom_conf.h
│   ├── bsp_i2c.h
│   └── bsp_stc8h1kxx.h
└── README.md
```

---

## Libraries Required

**ESP32-S3 Sender**
- `SparkFun LSM6DSOX` (IMU)
- `Adafruit SSD1306` (OLED)

**ESP32-P4 Display**
- `ESP32_Display_Panel` (LCD/Touch)
- `LVGL 8.x`
- `lvgl_v8_port` (from ESP32_Display_Panel examples)

---

## Credits

Built by [@sudo_solder](https://www.instagram.com/sudo_solder/) · GitHub: [Stevee87](https://github.com/Stevee87)

Inspired by prior work on the DFRobot C4001 mmWave radar (SEN0609) with Arduino Giga R1.

---

*Made in Bochum 🇩🇪*
