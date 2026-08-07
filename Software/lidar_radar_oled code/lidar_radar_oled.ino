#include <WiFi.h>
#include <WiFiUdp.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <math.h>

// ================== OLED ==================
// XIAO ESP32-S3: Hardware-I2C ist GPIO5 (SDA) und GPIO6 (SCL)
// RADAR_TX wurde von GPIO5 auf GPIO2 verlegt damit GPIO5 für I2C frei ist
#define OLED_SDA    5
#define OLED_SCL    6
#define OLED_WIDTH  128
#define OLED_HEIGHT  64
#define OLED_ADDR   0x3C

// Eigene TwoWire-Instanz damit Adafruit die Pins nicht intern überschreibt
TwoWire oledWire = TwoWire(0);
Adafruit_SSD1306 display(OLED_WIDTH, OLED_HEIGHT, &oledWire, -1);

// ================== Konfiguration ==================
const char* AP_SSID     = "RadarSystem";
const char* AP_PASSWORD = "radarlidar2026sicher";

const uint16_t RADAR_PORT = 5006;
const uint16_t LIDAR_PORT = 5005;
IPAddress clientIP(192, 168, 4, 2);

// --- Radar (RD-03D) ---
const int RADAR_RX_PIN = 4;
const int RADAR_TX_PIN = 2;    // GPIO5 ist I2C-SDA, daher auf GPIO2 verlegt
const uint32_t RADAR_BAUD = 256000;

static const uint8_t RADAR_CMD_ENABLE[14] = {0xFD,0xFC,0xFB,0xFA,0x04,0x00,0xFF,0x00,0x01,0x00,0x04,0x03,0x02,0x01};
static const uint8_t RADAR_CMD_MULTI[12]  = {0xFD,0xFC,0xFB,0xFA,0x02,0x00,0x90,0x00,0x04,0x03,0x02,0x01};
static const uint8_t RADAR_CMD_END[12]    = {0xFD,0xFC,0xFB,0xFA,0x02,0x00,0xFE,0x00,0x04,0x03,0x02,0x01};
const unsigned long RADAR_CMD_RESEND_MS = 60000;

// --- LiDAR (FHL-LD19) ---
const int LIDAR_RX_PIN = 15;
const int LIDAR_TX_PIN = 16;
const uint32_t LIDAR_BAUD = 230400;

// ================== Globals ==================
HardwareSerial RadarSerial(1);
HardwareSerial LidarSerial(2);
WiFiUDP udp;

// --- IMU (LSM6DSOX via Wire1 auf GPIO20/21) ---
#define IMU_SDA 8
#define IMU_SCL 9
const uint16_t IMU_PORT    = 5007;
const uint8_t  IMU_ADDR    = 0x6A;
const uint8_t  REG_CTRL2_G = 0x11;
const uint8_t  REG_GYRO    = 0x22;
TwoWire imuWire = TwoWire(1);
bool    imuReady = false;
unsigned long lastImuSendMs = 0;
float   imuYaw = 0, imuPitch = 0, imuRoll = 0;
unsigned long imuLastMs = 0;
float   imuBiasX = 0, imuBiasY = 0, imuBiasZ = 0; // Gyro-Bias (kalibriert beim Start)

// --- Radar Frame-Parsing ---
const uint8_t RADAR_HEADER[4] = {0xAA, 0xFF, 0x03, 0x00};
const uint8_t RADAR_TAIL[2]   = {0x55, 0xCC};
const int RADAR_FRAME_LEN = 30;

uint8_t radarBuf[RADAR_FRAME_LEN];
int radarBufPos = 0;
bool radarHeaderFound = false;
unsigned long radarByteCount = 0;
unsigned long radarFrameCount = 0;
unsigned long lastRadarDebugPrint = 0;

// Tracking für OLED-Anzeige
uint8_t  oledRadarTargets    = 0;   // aktive Ziele im letzten Frame
uint32_t oledRadarFramesSec  = 0;   // Frames/s (letzte Sekunde)
uint32_t oledLidarBytesSec   = 0;   // Bytes/s (letzte Sekunde)
uint32_t oledLidarPacketsSec = 0;   // UDP-Pakete/s
uint32_t oledUdpTotalBytes   = 0;   // gesamt übertragen (kB)
uint8_t  oledClients         = 0;   // verbundene WiFi-Clients

struct RadarTarget {
  int16_t x_mm;
  int16_t y_mm;
  int16_t speed;
  bool valid;
};

int16_t decodeSigned(uint16_t raw) {
  if (raw & 0x8000) return (int16_t)(raw & 0x7FFF);
  else              return -(int16_t)(0x8000 - raw);
}

uint16_t readLE16(uint8_t* p) { return p[0] | (p[1] << 8); }

void sendRadarUDP(RadarTarget targets[3]) {
  uint8_t buf[1 + 3 * 6];
  uint8_t count = 0;
  int pos = 1;
  for (int i = 0; i < 3; i++) {
    if (!targets[i].valid) continue;
    int16_t x = targets[i].x_mm;
    int16_t y = targets[i].y_mm;
    int16_t spd = targets[i].speed;
    buf[pos++] = x & 0xFF;  buf[pos++] = (x >> 8) & 0xFF;
    buf[pos++] = y & 0xFF;  buf[pos++] = (y >> 8) & 0xFF;
    buf[pos++] = spd & 0xFF; buf[pos++] = (spd >> 8) & 0xFF;
    count++;
  }
  buf[0] = count;
  oledRadarTargets = count;
  udp.beginPacket(clientIP, RADAR_PORT);
  udp.write(buf, pos);
  udp.endPacket();
  oledUdpTotalBytes += pos;
}

void parseRadarFrame() {
  RadarTarget targets[3];
  for (int t = 0; t < 3; t++) {
    uint8_t* base = &radarBuf[4 + t * 8];
    uint16_t rawX     = readLE16(&base[0]);
    uint16_t rawY     = readLE16(&base[2]);
    uint16_t rawSpeed = readLE16(&base[4]);
    int16_t x   = decodeSigned(rawX);
    int16_t y   = decodeSigned(rawY);
    int16_t spd = decodeSigned(rawSpeed);
    float dist  = sqrtf((float)x*x + (float)y*y);
    bool allZero = (rawX == 0 && rawY == 0 && rawSpeed == 0);
    bool inRange = (dist > 100.0f && dist <= 8000.0f);
    targets[t] = {x, y, spd, !allZero && inRange};
  }
  sendRadarUDP(targets);
}

void handleRadarSerial() {
  while (RadarSerial.available()) {
    uint8_t b = RadarSerial.read();
    radarByteCount++;
    if (!radarHeaderFound) {
      radarBuf[radarBufPos++] = b;
      if (radarBufPos >= 4) {
        if (memcmp(radarBuf, RADAR_HEADER, 4) == 0) {
          radarHeaderFound = true; radarBufPos = 4;
        } else {
          memmove(radarBuf, radarBuf + 1, 3); radarBufPos = 3;
        }
      }
    } else {
      radarBuf[radarBufPos++] = b;
      if (radarBufPos >= RADAR_FRAME_LEN) {
        if (radarBuf[RADAR_FRAME_LEN-2] == RADAR_TAIL[0] &&
            radarBuf[RADAR_FRAME_LEN-1] == RADAR_TAIL[1]) {
          parseRadarFrame(); radarFrameCount++;
        }
        radarHeaderFound = false; radarBufPos = 0;
      }
    }
  }
}

// --- LiDAR Frame-Parsing ---
const uint8_t LIDAR_HEADER   = 0x54;
const uint8_t LIDAR_VERLEN   = 0x2C;
const int LIDAR_FRAME_LEN    = 47;
const int LIDAR_POINTS_PER_PACK = 12;
const int BATCH_PACKS        = 12;

uint8_t lidarBuf[LIDAR_FRAME_LEN];
int lidarBufPos = 0;
bool lidarHeaderFound = false;
unsigned long lidarByteCount = 0;
unsigned long lastLidarDebugPrint = 0;
uint8_t lidarBatchBuf[1400];
int lidarBatchLen = 1;
uint8_t lidarBatchPointCount = 0;
int lidarBatchPacksCollected = 0;

static const uint8_t CrcTable[256] = {
  0x00, 0x4d, 0x9a, 0xd7, 0x79, 0x34, 0xe3, 0xae,
  0xf2, 0xbf, 0x68, 0x25, 0x8b, 0xc6, 0x11, 0x5c,
  0xa9, 0xe4, 0x33, 0x7e, 0xd0, 0x9d, 0x4a, 0x07,
  0x5b, 0x16, 0xc1, 0x8c, 0x22, 0x6f, 0xb8, 0xf5,
  0x1f, 0x52, 0x85, 0xc8, 0x66, 0x2b, 0xfc, 0xb1,
  0xed, 0xa0, 0x77, 0x3a, 0x94, 0xd9, 0x0e, 0x43,
  0xb6, 0xfb, 0x2c, 0x61, 0xcf, 0x82, 0x55, 0x18,
  0x44, 0x09, 0xde, 0x93, 0x3d, 0x70, 0xa7, 0xea,
  0x3e, 0x73, 0xa4, 0xe9, 0x47, 0x0a, 0xdd, 0x90,
  0xcc, 0x81, 0x56, 0x1b, 0xb5, 0xf8, 0x2f, 0x62,
  0x97, 0xda, 0x0d, 0x40, 0xee, 0xa3, 0x74, 0x39,
  0x65, 0x28, 0xff, 0xb2, 0x1c, 0x51, 0x86, 0xcb,
  0x21, 0x6c, 0xbb, 0xf6, 0x58, 0x15, 0xc2, 0x8f,
  0xd3, 0x9e, 0x49, 0x04, 0xaa, 0xe7, 0x30, 0x7d,
  0x88, 0xc5, 0x12, 0x5f, 0xf1, 0xbc, 0x6b, 0x26,
  0x7a, 0x37, 0xe0, 0xad, 0x03, 0x4e, 0x99, 0xd4,
  0x7c, 0x31, 0xe6, 0xab, 0x05, 0x48, 0x9f, 0xd2,
  0x8e, 0xc3, 0x14, 0x59, 0xf7, 0xba, 0x6d, 0x20,
  0xd5, 0x98, 0x4f, 0x02, 0xac, 0xe1, 0x36, 0x7b,
  0x27, 0x6a, 0xbd, 0xf0, 0x5e, 0x13, 0xc4, 0x89,
  0x63, 0x2e, 0xf9, 0xb4, 0x1a, 0x57, 0x80, 0xcd,
  0x91, 0xdc, 0x0b, 0x46, 0xe8, 0xa5, 0x72, 0x3f,
  0xca, 0x87, 0x50, 0x1d, 0xb3, 0xfe, 0x29, 0x64,
  0x38, 0x75, 0xa2, 0xef, 0x41, 0x0c, 0xdb, 0x96,
  0x42, 0x0f, 0xd8, 0x95, 0x3b, 0x76, 0xa1, 0xec,
  0xb0, 0xfd, 0x2a, 0x67, 0xc9, 0x84, 0x53, 0x1e,
  0xeb, 0xa6, 0x71, 0x3c, 0x92, 0xdf, 0x08, 0x45,
  0x19, 0x54, 0x83, 0xce, 0x60, 0x2d, 0xfa, 0xb7,
  0x5d, 0x10, 0xc7, 0x8a, 0x24, 0x69, 0xbe, 0xf3,
  0xaf, 0xe2, 0x35, 0x78, 0xd6, 0x9b, 0x4c, 0x01,
  0xf4, 0xb9, 0x6e, 0x23, 0x8d, 0xc0, 0x17, 0x5a,
  0x06, 0x4b, 0x9c, 0xd1, 0x7f, 0x32, 0xe5, 0xa8
};

uint8_t calcCRC8(uint8_t* data, uint8_t len) {
  uint8_t crc = 0;
  for (uint8_t i = 0; i < len; i++) crc = CrcTable[(crc ^ data[i]) & 0xFF];
  return crc;
}

void flushLidarBatch() {
  if (lidarBatchPacksCollected == 0) return;
  lidarBatchBuf[0] = lidarBatchPointCount;
  udp.beginPacket(clientIP, LIDAR_PORT);
  udp.write(lidarBatchBuf, lidarBatchLen);
  udp.endPacket();
  oledUdpTotalBytes   += lidarBatchLen;
  oledLidarPacketsSec++;
  lidarBatchLen = 1;
  lidarBatchPointCount = 0;
  lidarBatchPacksCollected = 0;
}

void sendLidarUDP(float startAngle, float endAngle, uint16_t* distances, uint8_t* intensities) {
  float angleDiff = endAngle - startAngle;
  if (angleDiff < 0) angleDiff += 360.0f;
  float step = angleDiff / (LIDAR_POINTS_PER_PACK - 1);
  for (int i = 0; i < LIDAR_POINTS_PER_PACK; i++) {
    if (distances[i] == 0) continue;
    float angle = startAngle + step * i;
    if (angle >= 360.0f) angle -= 360.0f;
    if (lidarBatchLen + 5 > (int)sizeof(lidarBatchBuf) || lidarBatchPointCount >= 255) flushLidarBatch();
    int16_t angle_c = (int16_t)(angle * 100.0f);
    lidarBatchBuf[lidarBatchLen++] = angle_c & 0xFF;
    lidarBatchBuf[lidarBatchLen++] = (angle_c >> 8) & 0xFF;
    lidarBatchBuf[lidarBatchLen++] = distances[i] & 0xFF;
    lidarBatchBuf[lidarBatchLen++] = (distances[i] >> 8) & 0xFF;
    lidarBatchBuf[lidarBatchLen++] = intensities[i];
    lidarBatchPointCount++;
  }
  lidarBatchPacksCollected++;
  if (lidarBatchPacksCollected >= BATCH_PACKS) flushLidarBatch();
}

void parseLidarFrame() {
  uint8_t expectedCrc = calcCRC8(lidarBuf, LIDAR_FRAME_LEN - 1);
  if (expectedCrc != lidarBuf[LIDAR_FRAME_LEN - 1]) return;
  uint16_t startAngleRaw = readLE16(&lidarBuf[4]);
  uint16_t endAngleRaw   = readLE16(&lidarBuf[42]);
  float startAngle = (startAngleRaw % 36000) / 100.0f;
  float endAngle   = (endAngleRaw   % 36000) / 100.0f;
  uint16_t distances[LIDAR_POINTS_PER_PACK];
  uint8_t  intensities[LIDAR_POINTS_PER_PACK];
  for (int i = 0; i < LIDAR_POINTS_PER_PACK; i++) {
    uint8_t* p = &lidarBuf[6 + i * 3];
    distances[i]   = readLE16(p);
    intensities[i] = p[2];
  }
  sendLidarUDP(startAngle, endAngle, distances, intensities);
}

void handleLidarSerial() {
  while (LidarSerial.available()) {
    uint8_t b = LidarSerial.read();
    lidarByteCount++;
    if (!lidarHeaderFound) {
      if (lidarBufPos == 0 && b == LIDAR_HEADER) {
        lidarBuf[0] = b; lidarBufPos = 1;
      } else if (lidarBufPos == 1) {
        if (b == LIDAR_VERLEN) { lidarBuf[1] = b; lidarBufPos = 2; lidarHeaderFound = true; }
        else lidarBufPos = 0;
      }
    } else {
      lidarBuf[lidarBufPos++] = b;
      if (lidarBufPos >= LIDAR_FRAME_LEN) {
        parseLidarFrame();
        lidarHeaderFound = false; lidarBufPos = 0;
      }
    }
  }
}

// --- Radar-Kommando State-Machine ---
enum RadarCmdStep { RCS_DONE, RCS_SEND_ENABLE, RCS_SEND_MULTI, RCS_SEND_END };
RadarCmdStep radarCmdStep = RCS_DONE;
unsigned long radarCmdStepTime = 0;
unsigned long lastRadarCmdMs = 0;

void startRadarCmdSequence() { radarCmdStep = RCS_SEND_ENABLE; radarCmdStepTime = millis(); }

void updateRadarCmdSequence() {
  unsigned long now = millis();
  switch (radarCmdStep) {
    case RCS_SEND_ENABLE:
      if (now - radarCmdStepTime >= 50) {
        while (RadarSerial.available()) RadarSerial.read();
        RadarSerial.write(RADAR_CMD_ENABLE, sizeof(RADAR_CMD_ENABLE));
        radarCmdStep = RCS_SEND_MULTI; radarCmdStepTime = now;
      }
      break;
    case RCS_SEND_MULTI:
      if (now - radarCmdStepTime >= 200) {
        while (RadarSerial.available()) RadarSerial.read();
        RadarSerial.write(RADAR_CMD_MULTI, sizeof(RADAR_CMD_MULTI));
        radarCmdStep = RCS_SEND_END; radarCmdStepTime = now;
      }
      break;
    case RCS_SEND_END:
      if (now - radarCmdStepTime >= 200) {
        while (RadarSerial.available()) RadarSerial.read();
        RadarSerial.write(RADAR_CMD_END, sizeof(RADAR_CMD_END));
        radarCmdStep = RCS_DONE; radarCmdStepTime = now;
        radarHeaderFound = false; radarBufPos = 0;
      }
      break;
    default: break;
  }
}

// ================== OLED-Anzeige ==================
// Layout (128x64):
//
//  [●] RadarSystem          <- SSID + Client-LED
//  ──────────────────
//  LIDAR  ████░░  12kB/s   <- Balken + Datenrate
//         4 Pkt/s
//  ──────────────────
//  RADAR  ●●○  2 Ziele     <- Ziel-Punkte (bis 3)
//         25 Frm/s
//  ──────────────────
//  TX: 1.23 MB gesamt      <- Gesamt übertragen

bool oledOk = false;
unsigned long lastOledUpdate = 0;
static uint8_t animFrame = 0; // Animations-Frame-Zähler (0-15)

// Kleiner ausgefüllter Kreis als Status-Punkt
void drawDot(int x, int y, bool filled) {
  if (filled) display.fillCircle(x, y, 3, SSD1306_WHITE);
  else        display.drawCircle(x, y, 3, SSD1306_WHITE);
}

// LiDAR-Animation: rotierender Scan-Strahl im Kreis (16px Radius)
// Wenn aktiv: Strahl dreht sich. Wenn defekt: X-Symbol
void drawLidarAnim(int cx, int cy, bool active, uint8_t frame) {
  display.drawCircle(cx, cy, 8, SSD1306_WHITE);
  display.fillCircle(cx, cy, 1, SSD1306_WHITE); // Mittelpunkt
  if (active) {
    // Rotierender Strahl (16 Schritte = volle Umdrehung)
    float angle = (frame % 16) * (2.0f * 3.14159f / 16.0f);
    int ex = cx + (int)(8.0f * cosf(angle));
    int ey = cy + (int)(8.0f * sinf(angle));
    display.drawLine(cx, cy, ex, ey, SSD1306_WHITE);
    // kurzer Nachlauf-Strahl
    float angle2 = angle - (2.0f * 3.14159f / 16.0f);
    int ex2 = cx + (int)(6.0f * cosf(angle2));
    int ey2 = cy + (int)(6.0f * sinf(angle2));
    display.drawLine(cx, cy, ex2, ey2, SSD1306_WHITE);
  } else {
    // X-Symbol für defekt/kein Signal
    display.drawLine(cx-5, cy-5, cx+5, cy+5, SSD1306_WHITE);
    display.drawLine(cx+5, cy-5, cx-5, cy+5, SSD1306_WHITE);
  }
}

// Radar-Animation: pulsierender Scan-Bogen (120°-Sektor) + Ziel-Blips
// Wenn aktiv: Bogen schwingt hin und her. Wenn defekt: X-Symbol
void drawRadarAnim(int cx, int cy, bool active, uint8_t targets, uint8_t frame) {
  display.drawCircle(cx, cy, 8, SSD1306_WHITE);
  display.fillCircle(cx, cy, 1, SSD1306_WHITE);
  if (active) {
    // Scan-Linie dreht sich, Bogensegmente zeigen Abdeckungsbereich
    float angle = (frame % 16) * (2.0f * 3.14159f / 16.0f);
    int ex = cx + (int)(8.0f * cosf(angle));
    int ey = cy + (int)(8.0f * sinf(angle));
    display.drawLine(cx, cy, ex, ey, SSD1306_WHITE);
    // Ziel-Blips: kleine Punkte auf dem Kreis bei festen Positionen
    for (uint8_t t = 0; t < targets && t < 3; t++) {
      float ta = (t * 2.1f) + 0.5f; // feste Winkel für bis zu 3 Ziele
      int tx = cx + (int)(8.0f * cosf(ta));
      int ty = cy + (int)(8.0f * sinf(ta));
      // blinken: nur sichtbar wenn Frame-Bit passt
      if ((frame / 2) % 2 == t % 2) display.fillCircle(tx, ty, 2, SSD1306_WHITE);
    }
  } else {
    display.drawLine(cx-5, cy-5, cx+5, cy+5, SSD1306_WHITE);
    display.drawLine(cx+5, cy-5, cx-5, cy+5, SSD1306_WHITE);
  }
}

// WiFi-Status unten: Punkt wenn verbunden, X wenn nicht
void drawWifiStatus(int x, int y, bool connected, uint8_t clients) {
  if (connected) {
    display.fillCircle(x+3, y+3, 3, SSD1306_WHITE);
    display.setCursor(x+9, y);
    display.print(AP_SSID);
    display.print(" ("); display.print(clients); display.print(")");
  } else {
    display.drawCircle(x+3, y+3, 3, SSD1306_WHITE);
    display.drawLine(x+1, y+1, x+5, y+5, SSD1306_WHITE);
    display.drawLine(x+5, y+1, x+1, y+5, SSD1306_WHITE);
    display.setCursor(x+9, y);
    display.print("kein Client");
  }
}

// Kompass-Darstellung: Yaw als rotierender Pfeil im Kreis,
// Pitch als vertikaler Balken (Kippen vor/zurück),
// Roll als horizontaler Balken (Kippen links/rechts)
void drawCompass(int cx, int cy, float yawDeg, float pitchDeg, float rollDeg) {
  // Äußerer Kreis (dreht sich mit Yaw)
  display.drawCircle(cx, cy, 12, SSD1306_WHITE);

  // Markierung auf dem Kreis die den Yaw-Versatz zeigt
  // (dreht sich um den festen Pfeil herum)
  float yawRad = yawDeg * (float)M_PI / 180.0f;
  int mx = cx + (int)(12.0f * sinf(yawRad));
  int my = cy - (int)(12.0f * cosf(yawRad));
  display.fillCircle(mx, my, 2, SSD1306_WHITE); // Markierung auf dem Ring

  // Pfeil zeigt IMMER nach oben = "vorne" = Sensor-Blickrichtung (fest)
  display.drawLine(cx, cy, cx, cy - 10, SSD1306_WHITE);
  // Pfeilspitze
  display.drawLine(cx, cy - 10, cx - 2, cy - 7, SSD1306_WHITE);
  display.drawLine(cx, cy - 10, cx + 2, cy - 7, SSD1306_WHITE);

  // Pitch-Balken vertikal rechts (Kippen vor/zurück)
  int barH = 20;
  int barX = cx + 16;
  display.drawRect(barX, cy - barH/2, 4, barH, SSD1306_WHITE);
  int pitchClamp = constrain((int)pitchDeg, -45, 45);
  int pitchPx = cy - (pitchClamp * barH/2) / 45;
  display.fillRect(barX+1, pitchPx-1, 2, 3, SSD1306_WHITE);

  // Roll-Balken horizontal unten (Kippen links/rechts)
  int barW = 20;
  int barY = cy + 16;
  display.drawRect(cx - barW/2, barY, barW, 4, SSD1306_WHITE);
  int rollClamp = constrain((int)rollDeg, -45, 45);
  int rollPx = cx + (rollClamp * barW/2) / 45;
  display.fillRect(rollPx-1, barY+1, 3, 2, SSD1306_WHITE);
}

void updateOled(uint32_t lidarBytesPerSec, uint32_t lidarPktsPerSec,
                uint32_t radarFramesPerSec, uint8_t radarTargets,
                uint8_t clients, uint32_t totalKB) {
  if (!oledOk) return;
  animFrame++;

  bool lidarOk = (lidarBytesPerSec > 100);
  bool radarOk = (radarFramesPerSec > 0);
  bool blinkOn = (animFrame % 6) < 3; // blinkt ~2.5Hz

  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);

  // === Linkes Drittel: LiDAR ===
  drawLidarAnim(18, 16, lidarOk, animFrame);
  if (!lidarOk && blinkOn) {
    display.setTextSize(2);
    display.setCursor(10, 36);
    display.print("!");
    display.setTextSize(1);
  } else if (lidarOk && clients > 0) {
    display.setCursor(2, 36);
    display.print("LiDAR");
    display.setCursor(2, 46);
    display.print(lidarPktsPerSec);
    display.print("p/s");
  }

  // === Trennlinie ===
  display.drawFastVLine(42, 0, 54, SSD1306_WHITE);

  // === Mittleres Drittel: Kompass ===
  drawCompass(63, 18, imuYaw, imuPitch, imuRoll);

  // === Trennlinie ===
  display.drawFastVLine(85, 0, 54, SSD1306_WHITE);

  // === Rechtes Drittel: Radar ===
  drawRadarAnim(106, 16, radarOk, radarTargets, animFrame);
  if (!radarOk && blinkOn) {
    display.setTextSize(2);
    display.setCursor(97, 36);
    display.print("!");
    display.setTextSize(1);
  } else if (radarOk && clients > 0) {
    display.setCursor(88, 36);
    display.print("Radar");
    display.setCursor(88, 46);
    display.print(radarFramesPerSec);
    display.print("f/s");
  }

  // === Statuszeile ===
  display.drawFastHLine(0, 55, 128, SSD1306_WHITE);
  display.setCursor(0, 57);
  display.print(clients > 0 ? "Verbunden" : "Nicht verbunden");

  display.display();
}

// ================== Setup / Loop ==================
void setupAccessPoint() {
  WiFi.mode(WIFI_AP);
  delay(200);
  WiFi.softAP(AP_SSID, AP_PASSWORD);
  Serial.print("Access Point gestartet, IP: ");
  Serial.println(WiFi.softAPIP());
}

void setup() {
  Serial.begin(115200);
  delay(500);

  // I2C auf GPIO5 (SDA) + GPIO6 (SCL) – Hardware-I2C-Pins des XIAO ESP32-S3
  oledWire.begin(OLED_SDA, OLED_SCL);

  // Kurzer I2C-Check
  Serial.println("I2C-Check auf 0x3C und 0x3D...");
  oledWire.beginTransmission(0x3C);
  bool found3C = (oledWire.endTransmission() == 0);
  oledWire.beginTransmission(0x3D);
  bool found3D = (oledWire.endTransmission() == 0);
  if      (found3C) Serial.println("  OLED gefunden auf 0x3C");
  else if (found3D) Serial.println("  OLED gefunden auf 0x3D");
  else              Serial.println("  Kein OLED gefunden - Verkabelung prüfen!");

  // OLED initialisieren (Wire ist bereits oben initialisiert)
  oledOk = display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR);
  if (!oledOk) {
    Serial.printf("OLED init fehlgeschlagen! Adresse 0x%02X nicht erreichbar.\n", OLED_ADDR);
  } else {
    display.clearDisplay();
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(0, 0);
    display.println("RadarSystem");
    display.println("Starte...");
    display.display();
    Serial.println("OLED init OK.");
  }

  RadarSerial.setRxBufferSize(1024);
  RadarSerial.begin(RADAR_BAUD, SERIAL_8N1, RADAR_RX_PIN, RADAR_TX_PIN);
  LidarSerial.setRxBufferSize(16384);
  LidarSerial.begin(LIDAR_BAUD, SERIAL_8N1, LIDAR_RX_PIN, LIDAR_TX_PIN);

  setupAccessPoint();
  udp.begin(0);
  imuInit();

  delay(300);
  startRadarCmdSequence();
  lastRadarCmdMs = millis();

  Serial.println("Setup abgeschlossen.");
}

void loop() {
  handleRadarSerial();
  handleLidarSerial();
  updateRadarCmdSequence();
  imuUpdate();

  unsigned long now = millis();

  // Sekunden-Statistik
  if (now - lastLidarDebugPrint >= 1000) {
    oledLidarBytesSec  = lidarByteCount;
    oledRadarFramesSec = radarFrameCount;
    oledClients        = WiFi.softAPgetStationNum();
    Serial.printf("LiDAR: %lu B/s | Radar: %lu Frm/s | Ziele: %u | Clients: %u\n",
                  lidarByteCount, radarFrameCount, oledRadarTargets, oledClients);
    lidarByteCount = 0;
    radarFrameCount = 0;
    oledLidarPacketsSec = 0; // wird pro Flush hochgezählt, hier resetten
    lastLidarDebugPrint = now;
    lastRadarDebugPrint = now;
  }

  // OLED alle 200ms aktualisieren (5 Hz reicht, mehr würde I2C belasten)
  if (now - lastOledUpdate >= 200) {
    lastOledUpdate = now;
    updateOled(
      oledLidarBytesSec,
      oledLidarPacketsSec,
      oledRadarFramesSec,
      oledRadarTargets,
      oledClients,
      oledUdpTotalBytes / 1024
    );
  }

  // IMU alle 50ms senden (~20Hz reicht für Gyro-Integration am Display)
  if (imuReady && now - lastImuSendMs >= 50) {
    lastImuSendMs = now;
    sendImuUDP();
  }

  if (radarCmdStep == RCS_DONE && now - lastRadarCmdMs >= RADAR_CMD_RESEND_MS) {
    lastRadarCmdMs = now;
    startRadarCmdSequence();
  }
}

// ================== IMU (LSM6DSOX via Wire1 auf GPIO20/21) ==================
// Wire1 läuft parallel zu oledWire (Wire0 auf GPIO5/6) – zwei separate
// I2C-Controller des ESP32-S3, kein Konflikt.
// LSM6DSOX Adresse 0x6A, Gyro 104Hz ±2000dps
#include <Wire.h>

void imuInit() {
  imuWire.begin(IMU_SDA, IMU_SCL);
  delay(100);

  // Vollständiger I2C-Scanner
  Serial.printf("[IMU] Scanne Wire1 (GPIO%d SDA / GPIO%d SCL)...\n", IMU_SDA, IMU_SCL);
  bool anyFound = false;
  for (uint8_t addr = 1; addr < 127; addr++) {
    imuWire.beginTransmission(addr);
    if (imuWire.endTransmission() == 0) {
      Serial.printf("[IMU] Gerät gefunden auf 0x%02X\n", addr);
      anyFound = true;
    }
  }
  if (!anyFound) Serial.println("[IMU] Kein Gerät gefunden");

  // CTRL2_G: 0x4C = 0b01001100
  // Bits [7:4] = 0100 → ODR 104Hz
  // Bits [3:2] = 11   → FS ±2000 dps  → Skalierung: 70 mdps/LSB
  imuWire.beginTransmission(IMU_ADDR);
  imuWire.write(REG_CTRL2_G);
  imuWire.write(0x4C);
  bool ok = (imuWire.endTransmission() == 0);

  // Readback zur Verifikation
  imuWire.beginTransmission(IMU_ADDR);
  imuWire.write(REG_CTRL2_G);
  imuWire.endTransmission(false);
  imuWire.requestFrom(IMU_ADDR, (uint8_t)1);
  uint8_t readback = imuWire.available() ? imuWire.read() : 0xFF;
  Serial.printf("[IMU] CTRL2_G geschrieben: 0x4C, gelesen: 0x%02X %s\n",
    readback, readback == 0x4C ? "OK" : "MISMATCH!");

  imuReady = ok;
  Serial.printf("[IMU] LSM6DSOX %s auf GPIO%d(SDA)/GPIO%d(SCL)\n",
    imuReady ? "OK" : "nicht gefunden", IMU_SDA, IMU_SCL);

  // Kalibrierung: Bias-Messung über 200 Samples (~2s bei 100Hz)
  // Sensor muss in dieser Zeit stillliegen!
  if (imuReady) {
    Serial.println("[IMU] Kalibriere Gyro-Bias – bitte stillhalten...");
    // OLED-Hinweis
    if (oledOk) {
      display.clearDisplay();
      display.setTextSize(1);
      display.setTextColor(SSD1306_WHITE);
      display.setCursor(0, 20);
      display.println("IMU Kalibrierung...");
      display.println("Bitte stillhalten!");
      display.display();
    }
    long bx = 0, by = 0, bz = 0;
    const int CAL_SAMPLES = 200;
    for (int i = 0; i < CAL_SAMPLES; i++) {
      imuWire.beginTransmission(IMU_ADDR);
      imuWire.write(REG_GYRO);
      imuWire.endTransmission(false);
      imuWire.requestFrom(IMU_ADDR, (uint8_t)6);
      uint8_t xl=imuWire.read(), xh=imuWire.read();
      uint8_t yl=imuWire.read(), yh=imuWire.read();
      uint8_t zl=imuWire.read(), zh=imuWire.read();
      bx += (int16_t)((uint16_t)xh<<8|xl);
      by += (int16_t)((uint16_t)yh<<8|yl);
      bz += (int16_t)((uint16_t)zh<<8|zl);
      delay(10);
    }
    imuBiasX = (float)bx / CAL_SAMPLES;
    imuBiasY = (float)by / CAL_SAMPLES;
    imuBiasZ = (float)bz / CAL_SAMPLES;
    Serial.printf("[IMU] Bias: gx=%.1f gy=%.1f gz=%.1f (raw LSB)\n",
      imuBiasX, imuBiasY, imuBiasZ);
    if (oledOk) {
      display.clearDisplay();
      display.setCursor(0, 20);
      display.println("Kalibrierung OK!");
      display.display();
      delay(800);
    }
  }
}

void imuUpdate() {
  if (!imuReady) return;
  imuWire.beginTransmission(IMU_ADDR);
  imuWire.write(REG_GYRO);
  if (imuWire.endTransmission(false) != 0) return;
  if (imuWire.requestFrom(IMU_ADDR, (uint8_t)6) != 6) return;
  uint8_t xl=imuWire.read(), xh=imuWire.read();
  uint8_t yl=imuWire.read(), yh=imuWire.read();
  uint8_t zl=imuWire.read(), zh=imuWire.read();
  int16_t gxRaw=(int16_t)((uint16_t)xh<<8|xl);
  int16_t gyRaw=(int16_t)((uint16_t)yh<<8|yl);
  int16_t gzRaw=(int16_t)((uint16_t)zh<<8|zl);
  // Skalierungsfaktoren je nach FS-Einstellung in CTRL2_G:
  // FS=±125dps  → 4.375 mdps/LSB
  // FS=±250dps  → 8.75  mdps/LSB  (Reset-Default!)
  // FS=±500dps  → 17.5  mdps/LSB
  // FS=±1000dps → 35.0  mdps/LSB
  // FS=±2000dps → 70.0  mdps/LSB  (was wir konfigurieren)
  // Wenn 360° nur ~180° ergeben → Faktor ist doppelt zu klein → nächst größeren nehmen
  const float GYRO_SCALE = 70.0f;
  float gx = (gxRaw - imuBiasX) * GYRO_SCALE / 1000.0f;
  float gy = (gyRaw - imuBiasY) * GYRO_SCALE / 1000.0f;
  float gz = (gzRaw - imuBiasZ) * GYRO_SCALE / 1000.0f;

  static unsigned long lastDebug=0;
  if(millis()-lastDebug>2000){
    lastDebug=millis();
    Serial.printf("[IMU] gx=%.1f gy=%.1f gz=%.1f | Yaw=%.1f Pitch=%.1f Roll=%.1f\n",
      gx,gy,gz,imuYaw,imuPitch,imuRoll);
  }

  unsigned long now=millis();
  float dt=(imuLastMs>0)?(now-imuLastMs)/1000.0f:0.0f;
  imuLastMs=now;
  // Achsen-Mapping: Modulino flach eingebaut, Y-Achse zeigt nach vorne (Radar-Richtung),
  // X-Achse zeigt nach rechts. Rechte-Hand-Koordinatensystem:
  //   Yaw   = Rotation um Z → gz, aber LSM6DSOX dreht CW positiv → negieren für CCW-positiv
  //   Pitch = Rotation um X → gx (nach vorne kippen = positiv)
  //   Roll  = Rotation um Y → gy (nach rechts kippen = positiv)
  if (dt > 0 && dt < 0.5f) {
    imuYaw   +=  gz * dt;  // positiv: CCW = positiver Yaw für OLED-Kompass
    imuPitch +=  gx * dt;
    imuRoll  += -gy * dt;
  }
}

void sendImuUDP() {
  // 12 Bytes: yaw(f32) + pitch(f32) + roll(f32)
  uint8_t buf[12];
  memcpy(buf + 0, &imuYaw,   4);
  memcpy(buf + 4, &imuPitch, 4);
  memcpy(buf + 8, &imuRoll,  4);
  udp.beginPacket(clientIP, IMU_PORT);
  udp.write(buf, 12);
  udp.endPacket();
}
