/*
 * radar_display.ino
 * -----------------
 * Läuft auf dem Elecrow CrowPanel Advance ESP32-P4 (5", 800x480, GT911-Touch).
 *
 * Kombiniert:
 *  - Display-/Touch-Init über ESP32_Display_Panel + LVGL v8
 *  - Auto-Connect/Reconnect zum WiFi-AP "RadarSystem" (ESP32-S3-Sender)
 *  - Empfang & Parsing der binären LiDAR-/Radar-UDP-Pakete
 *  - Einfache LVGL-Statusanzeige (Verbindung, Paketzähler, Punkte/Ziele)
 *
 * VORAUSSETZUNG (siehe SETUP.md):
 *  - esp_panel_board_custom_conf.h (mitgeliefert) liegt im Projektordner
 *  - esp_panel_drivers_conf.h liegt im Projektordner (Standard aus der Lib reicht)
 *  - lv_conf.h liegt im Projektordner (Template aus der Lib, #if 0 -> #if 1)
 *  - lvgl_v8_port.h / lvgl_v8_port.cpp aus dem Library-Beispiel
 *    "gui/lvgl_v8/simple_port" liegen im Projektordner
 *    (File > Examples > ESP32_Display_Panel > Arduino > gui > lvgl_v8 > simple_port)
 *
 * Dieses Sketch übernimmt aus dem Beispiel NUR die Aufruf-Reihenfolge
 * (board init/begin -> lvgl_port_init -> lv_timer_handler in loop) und
 * ergänzt die Radar/LiDAR-Logik + eigene UI-Widgets.
 */

#include <WiFi.h>
#include <WiFiUdp.h>
#include <esp_display_panel.hpp>
#include "lvgl_v8_port.h"   // aus dem Library-Beispiel "simple_port" kopiert
#include <lvgl.h>
#include <esp_heap_caps.h>
#include <math.h>
#include <string.h>
#include <driver/i2s.h>
#include <esp_task_wdt.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "board_config.h"
#include "bsp_i2c.h"
#include "bsp_stc8h1kxx.h"

using namespace esp_panel::drivers;
using namespace esp_panel::board;

// Vollbild – kein Sidebar mehr
static const int DISPLAY_W = 800;
static const int DISPLAY_H = 480;
static const int SIDEBAR_W = 0;   // kein Sidebar
static const int SCOPE_W   = DISPLAY_W;
static const int SCOPE_H   = DISPLAY_H;

Board *g_board = nullptr;

// IMU-Orientierung kommt per UDP vom Sender (Port 5007)
static const uint16_t IMU_UDP_PORT = 5007;
WiFiUDP   g_imuUdp;
bool      g_imuUdpReady = false;

struct Orientation { float yaw; float pitch; float roll; };
Orientation g_orient = { 0.0f, 0.0f, 0.0f };

// =====================================================================
// ALLE GLOBALEN VARIABLEN
// =====================================================================

// --- Netzwerk ---
static const char*   WIFI_SSID             = "RadarSystem";
static const char*   WIFI_PASSWORD         = "radarlidar2026sicher";
static IPAddress     LOCAL_IP(192, 168, 4, 2);
static IPAddress     GATEWAY_IP(192, 168, 4, 1);
static IPAddress     SUBNET(255, 255, 255, 0);
static const uint16_t LIDAR_UDP_PORT       = 5005;
static const uint16_t RADAR_UDP_PORT       = 5006;
static const uint32_t WIFI_RETRY_INTERVAL_MS  = 5000;
static const uint32_t DATA_TIMEOUT_MS         = 2000;
static const uint32_t NO_DATA_WATCHDOG_MS     = 15000;
static const uint32_t WIFI_LOSS_DEBOUNCE_MS   = 400; // kurze Status-Blips ignorieren

enum class LinkState { WIFI_DISCONNECTED, WIFI_CONNECTING, WIFI_CONNECTED_NO_DATA, WIFI_CONNECTED_RECEIVING };
LinkState  g_linkState         = LinkState::WIFI_DISCONNECTED;
uint32_t   g_lastWifiAttemptMs = 0;
uint32_t   g_wifiLossDetectedMs = 0; // 0 = kein Blip gerade in Beobachtung
uint8_t    g_reconnectFailStreak = 0; // zählt Reconnects in Folge ohne echte Daten
uint32_t   g_connectedAtMs     = 0;
uint32_t   g_lastLidarPacketMs = 0;
uint32_t   g_lastRadarPacketMs = 0;
uint32_t   g_lidarPacketCounter= 0;
uint32_t   g_radarPacketCounter= 0;
WiFiUDP    g_lidarUdp;
WiFiUDP    g_radarUdp;

// --- Sensor-Daten ---
static const uint8_t  MAX_LIDAR_POINTS_PER_PACKET = 255;
static const int      LIDAR_NUM_BUCKETS      = 720;
static const uint32_t LIDAR_POINT_MAX_AGE_MS = 500;
static const uint8_t  MAX_RADAR_TARGETS      = 3;
static const uint32_t RADAR_HOLD_MS          = 400;

struct LidarBucket { uint16_t distanceMm; uint8_t intensity; uint32_t lastSeenMs; };
struct RadarSlot   { int16_t xMm; int16_t yMm; int16_t speedMmS; uint32_t lastSeenMs; bool everSeen; };

LidarBucket g_lidarBuckets[LIDAR_NUM_BUCKETS];
RadarSlot   g_radarSlots[MAX_RADAR_TARGETS];

// --- Karten-Steuerung ---
static const float ZOOM_LEVELS_MM[] = {2000.0f, 4000.0f, 8000.0f, 16000.0f, 32000.0f, 50000.0f};
static const int   ZOOM_LEVEL_COUNT = 6;
int   g_zoomIndex      = 2;
float g_maxRangeMm     = ZOOM_LEVELS_MM[2];
float g_angleOffsetDeg = 90.0f;
float g_panX           = 0.0f;
float g_panY           = 0.0f;

// --- Scope-Canvas ---
lv_obj_t   *g_scopeCanvas  = nullptr;
lv_color_t *g_scopeBuf     = nullptr;
lv_color_t *g_scopeBgBuf   = nullptr;
volatile bool g_bgDirty    = false;

// =====================================================================
// HECTOR SLAM – leichtgewichtige 2D-Kartierung via Scan-Matching
// Kein IMU nötig: Position/Orientierung wird rein aus LiDAR-Scans
// berechnet (bilineare Interpolation auf Occupancy Grid).
//
// Koordinatensystem:
//   Karte: mapX/mapY in Zellen (je MAP_CELL_SIZE_MM mm pro Zelle)
//   Welt:  xMm/yMm in mm, Ursprung = Startposition des Displays
// =====================================================================
static const int   MAP_W            = 256;    // Zellen horizontal
static const int   MAP_H            = 256;    // Zellen vertikal
static const float MAP_CELL_SIZE_MM = 40.0f;  // mm pro Zelle → 10.24m × 10.24m
static const int   MAP_ORIGIN_X     = MAP_W / 2; // Startposition in der Mitte
static const int   MAP_ORIGIN_Y     = MAP_H / 2;

// Occupancy Grid: 0=unbekannt, 1-127=frei, 128-255=belegt
// Im PSRAM, 64KB
static uint8_t *g_map = nullptr;

// Aktuelle Pose (Weltkoordinaten)
struct Pose2D { float x; float y; float theta; }; // x/y in mm, theta in Rad
Pose2D g_pose = { 0.0f, 0.0f, 0.0f };

// Letzter Scan für Matching (max 720 Punkte)
static const int SLAM_MAX_PTS = 720;
struct SlamPoint { float x; float y; }; // in mm, Weltkoordinaten
// PSRAM-allokiert in createScopeCanvas() – kein statisches Array im RAM
SlamPoint *g_slamAccum       = nullptr;
int        g_slamAccumCount  = 0;
uint32_t   g_slamLastFlushMs = 0;
SlamPoint *g_lastScan        = nullptr;
int        g_lastScanCount   = 0;
bool       g_slamReady       = false; // true sobald erster Scan vorhanden
SemaphoreHandle_t g_slamMutex = nullptr;

// Schalter: SLAM-Modus oder klassischer Radar-Scope-Modus
volatile bool g_slamMode = false;

// ── View-Modus: welche Sensordaten werden angezeigt ──────────────────────────
// 0 = Default (alles), 1 = Radar-only, 2 = LiDAR-only
enum ViewMode { VIEW_ALL = 0, VIEW_RADAR_ONLY = 1, VIEW_LIDAR_ONLY = 2 };
volatile ViewMode g_viewMode = VIEW_ALL;
lv_obj_t *g_btnView    = nullptr;
lv_obj_t *g_lblView    = nullptr;

// --- Hilfsfunktionen Occupancy Grid ---
inline float mapGetInterp(float mx, float my) {
  // Bilineare Interpolation auf dem Occupancy Grid
  int x0 = (int)mx, y0 = (int)my;
  int x1 = x0 + 1,  y1 = y0 + 1;
  if (x0 < 0 || y0 < 0 || x1 >= MAP_W || y1 >= MAP_H) return 0.0f;
  float fx = mx - x0, fy = my - y0;
  float v00 = g_map[y0*MAP_W+x0];
  float v10 = g_map[y0*MAP_W+x1];
  float v01 = g_map[y1*MAP_W+x0];
  float v11 = g_map[y1*MAP_W+x1];
  return (v00*(1-fx)*(1-fy) + v10*fx*(1-fy) + v01*(1-fx)*fy + v11*fx*fy);
}

// Pose → Gitterzelle
inline void worldToMap(float xMm, float yMm, float &mx, float &my) {
  mx = MAP_ORIGIN_X + xMm / MAP_CELL_SIZE_MM;
  my = MAP_ORIGIN_Y - yMm / MAP_CELL_SIZE_MM; // y-Achse invertiert
}

// Bresenham-Linie für Occupancy-Update (freie Zellen entlang des Strahls)
void updateMapRay(float startX, float startY, float endX, float endY, bool occupied) {
  float smx, smy, emx, emy;
  worldToMap(startX, startY, smx, smy);
  worldToMap(endX,   endY,   emx, emy);
  int x0 = (int)smx, y0 = (int)smy;
  int x1 = (int)emx, y1 = (int)emy;
  int dx = abs(x1-x0), sx = x0<x1?1:-1;
  int dy = -abs(y1-y0), sy = y0<y1?1:-1;
  int err = dx+dy;
  int steps = 0;
  while (steps++ < 512) {
    if (x0>=0 && x0<MAP_W && y0>=0 && y0<MAP_H) {
      bool atEnd = (x0==x1 && y0==y1);
      uint8_t &cell = g_map[y0*MAP_W+x0];
      if (atEnd && occupied) {
        // Belegte Zelle: Wahrscheinlichkeit erhöhen
        cell = (uint8_t)min(255, (int)cell + 20);
      } else if (!atEnd) {
        // Freie Zelle: Wahrscheinlichkeit senken (nicht unter 1)
        if (cell > 20) cell -= 5; else if (cell > 1) cell = 1;
      }
    }
    if (x0==x1 && y0==y1) break;
    int e2 = 2*err;
    if (e2>=dy) { err+=dy; x0+=sx; }
    if (e2<=dx) { err+=dx; y0+=sy; }
  }
}

// --- Hector SLAM Scan-Matching ---
// Optimiert Pose (dx,dy,dtheta) so dass aktueller Scan bestmöglich
// auf die vorhandene Karte passt. Gauss-Newton, 3 Iterationen.
Pose2D slamMatchScan(SlamPoint *pts, int n, Pose2D initPose) {
  if (!g_slamReady || n < 10) return initPose;

  Pose2D pose = initPose;
  const int ITERS = 3;

  for (int iter = 0; iter < ITERS; iter++) {
    float Hxx=0,Hxy=0,Hxt=0,Hyy=0,Hyt=0,Htt=0;
    float bx=0, by=0, bt=0;
    float cosT = cosf(pose.theta), sinT = sinf(pose.theta);

    for (int i = 0; i < n; i++) {
      // Punkt in Weltkoordinaten mit aktueller Pose
      float wx = cosT*pts[i].x - sinT*pts[i].y + pose.x;
      float wy = sinT*pts[i].x + cosT*pts[i].y + pose.y;
      float mx, my;
      worldToMap(wx, wy, mx, my);

      float M = mapGetInterp(mx, my);
      if (M < 10.0f) continue; // Kein Beitrag in unbekannten/freien Bereichen

      // Gradienten der Karte (finite Differenzen)
      float mx1 = constrain(mx+1, 0, MAP_W-1.0f);
      float mx0 = constrain(mx-1, 0, MAP_W-1.0f);
      float my1 = constrain(my+1, 0, MAP_H-1.0f);
      float my0 = constrain(my-1, 0, MAP_H-1.0f);
      float dMdmx = (mapGetInterp(mx1, my) - mapGetInterp(mx0, my)) / 2.0f;
      float dMdmy = (mapGetInterp(mx, my1) - mapGetInterp(mx, my0)) / 2.0f;

      // Jacobi (dx,dy in Weltkoordinaten, MAP_CELL_SIZE_MM als Skalierung)
      float jx = dMdmx / MAP_CELL_SIZE_MM;
      float jy = -dMdmy / MAP_CELL_SIZE_MM; // y-Achse invertiert
      float jt = jx*(-sinT*pts[i].x - cosT*pts[i].y)
               + jy*( cosT*pts[i].x - sinT*pts[i].y);

      float res = 255.0f - M; // Residuum: wir wollen M maximieren
      Hxx+=jx*jx; Hxy+=jx*jy; Hxt+=jx*jt;
      Hyy+=jy*jy; Hyt+=jy*jt; Htt+=jt*jt;
      bx+=jx*res; by+=jy*res; bt+=jt*res;
    }

    // Einfache Diagonalinversion (regularisiert)
    float regX = Hxx + 1.0f, regY = Hyy + 1.0f, regT = Htt + 0.1f;
    float dx = bx / regX;
    float dy = by / regY;
    float dt = bt / regT;

    // Schritt begrenzen (verhindert Sprünge)
    dx = constrain(dx, -MAP_CELL_SIZE_MM*2, MAP_CELL_SIZE_MM*2);
    dy = constrain(dy, -MAP_CELL_SIZE_MM*2, MAP_CELL_SIZE_MM*2);
    dt = constrain(dt, -0.15f, 0.15f);

    pose.x     += dx;
    pose.y     += dy;
    pose.theta += dt;
  }

  return pose;
}

// --- SLAM-Update: neuen Scan verarbeiten ---
void slamUpdate(SlamPoint *pts, int n) {
  if (xSemaphoreTake(g_slamMutex, pdMS_TO_TICKS(5)) != pdTRUE) return;

  Pose2D newPose = g_pose;

  if (g_slamReady) {
    newPose = slamMatchScan(pts, n, g_pose);
  }

  // Karte mit neuen Punkten aktualisieren
  float cosT = cosf(newPose.theta), sinT = sinf(newPose.theta);
  for (int i = 0; i < n; i++) {
    float wx = cosT*pts[i].x - sinT*pts[i].y + newPose.x;
    float wy = sinT*pts[i].x + cosT*pts[i].y + newPose.y;
    if (pts[i].x*pts[i].x + pts[i].y*pts[i].y > 100.0f) { // > 10mm Mindestabstand
      updateMapRay(newPose.x, newPose.y, wx, wy, true);
    }
  }

  g_pose = newPose;
  memcpy(g_lastScan, pts, n * sizeof(SlamPoint));
  g_lastScanCount = n;
  g_slamReady = true;

  xSemaphoreGive(g_slamMutex);
}

// --- SLAM-Karte in Canvas zeichnen ---
void drawSlamMap() {
  if (!g_slamMode || !g_scopeCanvas || !g_scopeBuf) return;
  if (xSemaphoreTake(g_slamMutex, pdMS_TO_TICKS(10)) != pdTRUE) return;

  // Hintergrund löschen
  lv_color_t bg = lv_color_hex(0x001005);
  for (int i = 0; i < SCOPE_W * SCOPE_H; i++) g_scopeBuf[i] = bg;

  // Skalierung: wie viele Canvas-Pixel pro Map-Zelle?
  float scale = g_maxRangeMm == 0 ? 1.0f :
    (float)min(SCOPE_W, SCOPE_H) / (g_maxRangeMm * 2.0f / MAP_CELL_SIZE_MM);

  // Canvas-Mitte (= aktuelle Pose)
  float poseMx, poseMy;
  worldToMap(g_pose.x, g_pose.y, poseMx, poseMy);
  int canvasCX = SCOPE_W/2 + (int)(g_panX / MAP_CELL_SIZE_MM * scale);
  int canvasCY = SCOPE_H/2 + (int)(g_panY / MAP_CELL_SIZE_MM * scale);

  // Occupancy Grid rendern
  for (int my = 0; my < MAP_H; my++) {
    for (int mx = 0; mx < MAP_W; mx++) {
      uint8_t val = g_map[my*MAP_W+mx];
      if (val == 0) continue; // unbekannt = nicht zeichnen

      int cx = canvasCX + (int)((mx - poseMx) * scale);
      int cy = canvasCY + (int)((my - poseMy) * scale);
      if (cx<0||cx>=SCOPE_W||cy<0||cy>=SCOPE_H) continue;

      lv_color_t col;
      if (val >= 128) col = lv_color_white();           // belegt = weiß
      else            col = lv_color_hex(0x003010);     // frei = dunkelgrün
      g_scopeBuf[cy*SCOPE_W+cx] = col;
    }
  }

  // Aktuelle Pose als blauer Punkt + Richtungspfeil
  {
    lv_draw_rect_dsc_t d; lv_draw_rect_dsc_init(&d);
    d.bg_color=lv_color_hex(0x0080FF); d.bg_opa=LV_OPA_COVER;
    d.border_color=lv_color_white(); d.border_width=1; d.radius=LV_RADIUS_CIRCLE;
    lv_canvas_draw_rect(g_scopeCanvas, canvasCX-5, canvasCY-5, 10, 10, &d);

    lv_draw_line_dsc_t ld; lv_draw_line_dsc_init(&ld);
    ld.color=lv_color_hex(0x0080FF); ld.width=2; ld.opa=LV_OPA_COVER;
    float dispRad = (g_angleOffsetDeg - 90.0f) * (float)M_PI / 180.0f;
    lv_point_t pts2[2] = {
      {(lv_coord_t)canvasCX, (lv_coord_t)canvasCY},
      {(lv_coord_t)(canvasCX + (int)(20*sinf(dispRad))),
       (lv_coord_t)(canvasCY - (int)(20*cosf(dispRad)))}
    };
    lv_canvas_draw_line(g_scopeCanvas, pts2, 2, &ld);
  }

  // Radar-Ziele drüberzeichnen
  float pulse = 0.5f + 0.5f * sinf((float)(millis()%1200)/1200.0f*2.0f*(float)M_PI);
  for (uint8_t i=0; i<MAX_RADAR_TARGETS; i++) {
    const RadarSlot &t = g_radarSlots[i];
    if (!t.everSeen || millis()-t.lastSeenMs>RADAR_HOLD_MS) continue;
    float cosT=cosf(g_pose.theta), sinT=sinf(g_pose.theta);
    float wx = cosT*t.xMm - sinT*t.yMm + g_pose.x;
    float wy = sinT*t.xMm + cosT*t.yMm + g_pose.y;
    float rmx, rmy;
    worldToMap(wx, wy, rmx, rmy);
    int rx = canvasCX + (int)((rmx - poseMx)*scale);
    int ry = canvasCY + (int)((rmy - poseMy)*scale);
    if (rx<0||rx>=SCOPE_W||ry<0||ry>=SCOPE_H) continue;
    int glowR = 9+(int)(pulse*7);
    lv_draw_rect_dsc_t gd; lv_draw_rect_dsc_init(&gd);
    gd.bg_color=lv_color_hex(0xFF0000); gd.bg_opa=(lv_opa_t)(50+pulse*90);
    gd.radius=LV_RADIUS_CIRCLE; gd.border_width=0;
    lv_canvas_draw_rect(g_scopeCanvas, rx-glowR, ry-glowR, glowR*2, glowR*2, &gd);
    lv_draw_rect_dsc_t cd; lv_draw_rect_dsc_init(&cd);
    cd.bg_color=lv_color_hex(0xE00000); cd.bg_opa=LV_OPA_COVER;
    cd.border_color=lv_color_white(); cd.border_width=1; cd.radius=LV_RADIUS_CIRCLE;
    lv_canvas_draw_rect(g_scopeCanvas, rx-4, ry-4, 8, 8, &cd);
  }

  lv_obj_invalidate(g_scopeCanvas);
  xSemaphoreGive(g_slamMutex);
}

// --- Audio ---
static const uint32_t PING_SAMPLE_RATE      = 16000;
static const float    PING_IDLE_FREQ_HZ     = 280.0f;
static const uint32_t PING_IDLE_INTERVAL_MS = 2200;
static const float    PING_NEAR_FREQ_HZ     = 1600.0f;  // höher bei Nähe
static const float    PING_FAR_FREQ_HZ      = 600.0f;   // tiefer bei Ferne
static const uint32_t PING_NEAR_INTERVAL_MS = 60;        // sehr schnell bei Nähe
static const uint32_t PING_FAR_INTERVAL_MS  = 1200;      // langsam bei Ferne
static const float    PING_NEAR_RANGE_MM    = 300.0f;
static const float    PING_FAR_RANGE_MM     = 8000.0f;
bool  g_muted   = true;
float g_volume  = 0.55f;
bool  g_audioReady = false;

// --- LVGL-Widgets ---
lv_obj_t *g_labelStatus   = nullptr;
lv_obj_t *g_labelLidar    = nullptr;
lv_obj_t *g_labelRadar    = nullptr;
lv_obj_t *g_ledConnection = nullptr;
lv_obj_t *g_ledLidar      = nullptr;
lv_obj_t *g_ledRadar      = nullptr;
lv_obj_t *g_labelBat      = nullptr;
lv_obj_t *g_labelMuteIcon = nullptr;
lv_obj_t *g_wifiWarning    = nullptr; // rotes Warndreieck, erscheint nur bei Verbindungsabbruch
lv_obj_t *g_labelWifiSignal = nullptr; // Signalstärke im Status-Panel

// --- Bootscreen-Overlay (liegt über der fertigen UI, bis Setup durch ist) ---
lv_obj_t *g_bootOverlay      = nullptr;
lv_obj_t *g_bootStatusLabel  = nullptr;
lv_obj_t *g_bootArc          = nullptr;
lv_obj_t *g_bootLblWifi      = nullptr;   // Live-Status WiFi
lv_obj_t *g_bootLblLidar     = nullptr;   // Live-Status LiDAR
lv_obj_t *g_bootLblRadar     = nullptr;   // Live-Status Radar
lv_obj_t *g_bootLblGyro      = nullptr;   // Live-Status Gyro
lv_obj_t *g_bootBar          = nullptr;   // Ladebalken Phase 2
volatile bool g_bootSkipped  = false;      // Skip-Button gedrückt

// Forward Declarations
void renderScopeBackground();
void createUI();
void resetPanToDefault();
void createBootOverlay();
void removeBootOverlay();
void setBootStatus(const char *text);
void updateZoomLabel();
void onSlamToggle(lv_event_t *e);
void onViewToggle(lv_event_t *e);
void onPanCenter(lv_event_t *e);
void networkTask(void *pvParameters);
void updateUI();

// Kräftiges Radar-Grün, klassische Scope-Optik (für Ringe/Speichen)
static inline lv_color_t scopeGreen(uint8_t bright) {
  return lv_color_make(0, bright, (uint8_t)(bright * 0.35f));
}

// =====================================================================
// IMU: Gyro-Integration (alle 3 Achsen)
// Läuft auf Core 0 im networkTask, ~100Hz Abtastrate
// =====================================================================
// IMU-Daten werden per UDP empfangen (handleImuPacket)
void handleImuPacket() {
  int sz = g_imuUdp.parsePacket();
  if (sz < 12) return;
  uint8_t buf[12];
  g_imuUdp.read(buf, 12);
  memcpy(&g_orient.yaw,   buf + 0, 4);
  memcpy(&g_orient.pitch, buf + 4, 4);
  memcpy(&g_orient.roll,  buf + 8, 4);
}

// HSV -> RGB mit konstanter Helligkeit (V bleibt immer 1.0) - damit sich
// unterschiedliche Signalstärken nur über den Farbton unterscheiden,
// nicht über "heller/dunkler".
static lv_color_t hsvToRgb(float hueDeg, float sat, float val) {
  float c = val * sat;
  float x = c * (1.0f - fabsf(fmodf(hueDeg / 60.0f, 2.0f) - 1.0f));
  float m = val - c;
  float r, g, b;
  if      (hueDeg <  60) { r = c; g = x; b = 0; }
  else if (hueDeg < 120) { r = x; g = c; b = 0; }
  else if (hueDeg < 180) { r = 0; g = c; b = x; }
  else if (hueDeg < 240) { r = 0; g = x; b = c; }
  else if (hueDeg < 300) { r = x; g = 0; b = c; }
  else                   { r = c; g = 0; b = x; }
  return lv_color_make((uint8_t)((r + m) * 255), (uint8_t)((g + m) * 255), (uint8_t)((b + m) * 255));
}

// Signalstärke -> Farbton bei immer gleicher Helligkeit:
// schwach = Blau, mittel = Grün/Cyan, stark = Gelb/Orange
static inline lv_color_t intensityToColor(uint8_t intensity) {
  float hue = 220.0f - (intensity / 255.0f) * 220.0f; // 220°(Blau) -> 0°(Rot/Orange)
  return hsvToRgb(hue, 1.0f, 1.0f);
}

// Default-Position des blauen Punkts: unten mittig im Scope, unabhängig von
// der aktuellen Zoomstufe (pxPerMm hängt von g_maxRangeMm ab, deshalb hier
// immer mit dem AKTUELLEN Wert neu berechnen statt einen festen mm-Wert zu
// nehmen - sonst würde der Home-Button je nach Zoom an unterschiedlichen
// Bildschirmpositionen landen).
void resetPanToDefault() {
  float pxPerMm = (SCOPE_W / 2.0f - 4.0f) / g_maxRangeMm;
  // Scope-Radius R = SCOPE_W/2-4, Scope-Mitte bei SCOPE_H/2.
  // Damit Kreisoberkante 8px Abstand hat: cy = R + 8
  // cy = SCOPE_H/2 - panY*pxPerMm → panY = (SCOPE_H/2 - (R+8)) / pxPerMm
  float R = SCOPE_W / 2.0f - 4.0f;
  g_panY = (SCOPE_H / 2.0f - (R + 8.0f)) / pxPerMm;
  g_panX = 0.0f;
}

void createScopeCanvas() {
  size_t bufSize = LV_CANVAS_BUF_SIZE_TRUE_COLOR(SCOPE_W, SCOPE_H);
  g_scopeBuf   = (lv_color_t*)heap_caps_malloc(bufSize, MALLOC_CAP_SPIRAM);
  g_scopeBgBuf = (lv_color_t*)heap_caps_malloc(bufSize, MALLOC_CAP_SPIRAM);
  if (!g_scopeBuf || !g_scopeBgBuf) {
    // Ohne diese beiden Puffer würde jeder Zeichen-Aufruf (memcpy/lv_canvas_draw_*)
    // auf einen Nullpointer schreiben und das Board hart abstürzen lassen.
    // Lieber sauber abbrechen und das im Log sichtbar machen.
    Serial.printf("[FATAL] Canvas-Puffer-Allokierung fehlgeschlagen (%u Bytes je Puffer, frei PSRAM: %u)\n",
      (unsigned)bufSize, (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
    return;
  }
  g_scopeCanvas = lv_canvas_create(lv_scr_act());
  lv_canvas_set_buffer(g_scopeCanvas, g_scopeBuf, SCOPE_W, SCOPE_H, LV_IMG_CF_TRUE_COLOR);
  lv_obj_set_pos(g_scopeCanvas, 0, 0);

  // Hector SLAM: Occupancy Grid in PSRAM, Mutex für Thread-Safety
  g_map      = (uint8_t*)heap_caps_calloc(MAP_W * MAP_H, 1, MALLOC_CAP_SPIRAM);
  g_lastScan = (SlamPoint*)heap_caps_malloc(SLAM_MAX_PTS * sizeof(SlamPoint), MALLOC_CAP_SPIRAM);
  g_slamAccum= (SlamPoint*)heap_caps_malloc(SLAM_MAX_PTS * sizeof(SlamPoint), MALLOC_CAP_SPIRAM);
  g_slamMutex = xSemaphoreCreateMutex();
  if (!g_map || !g_lastScan || !g_slamAccum || !g_slamMutex) {
    // Scope-Modus funktioniert trotzdem weiter - SLAM-Code prüft g_slamAccum/g_map
    // bereits auf nullptr, bevor er sie benutzt, deshalb reicht hier eine Warnung.
    Serial.println("[WARN] SLAM-Puffer nicht allokiert - SLAM-Modus bleibt ohne Effekt.");
  }

  // Startposition: blauer Punkt unten mittig im Scope.
  resetPanToDefault();

  renderScopeBackground();
}

// Ringe + Speichen ändern sich nie -> einmalig in einen eigenen Puffer
// rendern (statt sie bei jedem Frame neu zu zeichnen) und pro Frame nur
// noch per memcpy in den sichtbaren Canvas kopieren. Spart in drawScope()
// pro Frame 4 Rect- + 8 Line-Draws.
// Hilfsfunktion: echten Kreis pixelweise in einen Canvas-Puffer zeichnen
// (lv_canvas_draw_rect ist immer rechteckig mit runden Ecken, kein echter Kreis)
static void drawCircle(lv_color_t *buf, int w, int h, int cx, int cy, int r, lv_color_t col, lv_opa_t opa) {
  // Bresenham-Kreis
  int x = 0, y = r, d = 3 - 2 * r;
  auto plot = [&](int px, int py) {
    if (px < 0 || px >= w || py < 0 || py >= h) return;
    int idx = py * w + px;
    // Alpha-Blending über den bestehenden Pixel
    lv_color_t bg = buf[idx];
    buf[idx] = lv_color_mix(col, bg, opa);
  };
  while (y >= x) {
    plot(cx+x, cy+y); plot(cx-x, cy+y);
    plot(cx+x, cy-y); plot(cx-x, cy-y);
    plot(cx+y, cy+x); plot(cx-y, cy+x);
    plot(cx+y, cy-x); plot(cx-y, cy-x);
    if (d < 0) d += 4 * x++ + 6;
    else d += 4 * (x++ - y--) + 10;
  }
}


// Zeichnet Ringe + Speichen direkt in g_scopeBgBuf (kein LVGL, kein Lock nötig).
// Kann sicher aus Button-Callbacks und Zoom-Änderungen aufgerufen werden.
void renderScopeBackground() {
  if (!g_scopeBgBuf) return;

  const int cx = SCOPE_W / 2;
  const int cy = SCOPE_H / 2;
  const int R  = SCOPE_W / 2 - 4;

  // Hintergrund löschen
  lv_color_t bg = lv_color_hex(0x001005);
  for (int i = 0; i < SCOPE_W * SCOPE_H; i++) g_scopeBgBuf[i] = bg;

  // Echte Kreise via Bresenham
  lv_color_t ringCol = scopeGreen(60);
  for (int i = 1; i <= 4; i++) {
    drawCircle(g_scopeBgBuf, SCOPE_W, SCOPE_H, cx, cy, (R * i) / 4, ringCol, 90);
  }

  // Speichen direkt per Bresenham-Linie in den Buffer
  lv_color_t spokeCol = scopeGreen(45);
  auto drawLinePixel = [&](int x0, int y0, int x1, int y1) {
    int dx = abs(x1-x0), sx = x0<x1 ? 1 : -1;
    int dy = -abs(y1-y0), sy = y0<y1 ? 1 : -1;
    int err = dx+dy;
    while (true) {
      if (x0>=0 && x0<SCOPE_W && y0>=0 && y0<SCOPE_H)
        g_scopeBgBuf[y0*SCOPE_W+x0] = lv_color_mix(spokeCol, g_scopeBgBuf[y0*SCOPE_W+x0], 70);
      if (x0==x1 && y0==y1) break;
      int e2 = 2*err;
      if (e2 >= dy) { err+=dy; x0+=sx; }
      if (e2 <= dx) { err+=dx; y0+=sy; }
    }
  };
  for (int a = 0; a < 360; a += 45) {
    float rad = a * (float)M_PI / 180.0f;
    drawLinePixel(cx, cy,
                  cx + (int)(R * sinf(rad)),
                  cy - (int)(R * cosf(rad)));
  }
}

// Zeichnet den vorgerenderten Hintergrund (schnelles memcpy) + darüber die
// LiDAR-Punktwolke und die pulsierenden Radar-Ziele neu in den Canvas-Buffer.
void drawScope() {
  static uint32_t lastDraw = 0;
  if (!g_scopeCanvas || !g_scopeBgBuf) return;
  if (millis() - lastDraw < 66) return; // ~15 fps reicht locker fürs Auge
  lastDraw = millis();

  const int R  = SCOPE_W / 2 - 4;
  // Pan-Offset: g_panX/Y in mm -> Pixel umrechnen und auf Mittelpunkt addieren
  float pxPerMm = (float)R / g_maxRangeMm;
  const int cx = SCOPE_W / 2 + (int)(g_panX * pxPerMm);
  const int cy = SCOPE_H / 2 - (int)(g_panY * pxPerMm);

  // Hintergrund neu rendern falls Zoom geändert wurde (dirty-Flag aus Callbacks)
  if (g_bgDirty) {
    renderScopeBackground();
    g_bgDirty = false;
  }

  // Statischer Hintergrund -> memcpy statt Neuzeichnen
  memcpy(g_scopeBuf, g_scopeBgBuf, LV_CANVAS_BUF_SIZE_TRUE_COLOR(SCOPE_W, SCOPE_H));

  // --- Distanzanzeigen an den Ringen (passen sich an Zoom an) ---
  lv_draw_label_dsc_t distLabelDsc;
  lv_draw_label_dsc_init(&distLabelDsc);
  distLabelDsc.color = scopeGreen(120);
  distLabelDsc.font  = &lv_font_montserrat_14;
  for (int i = 1; i <= 4; i++) {
    float distM = (g_maxRangeMm / 1000.0f) * i / 4.0f;
    char distBuf[10];
    snprintf(distBuf, sizeof(distBuf), "%.1fm", distM);
    int r = (R * i) / 4;
    // Position: auf dem Ring, rechts oben (45°-Richtung)
    int lx = cx + (int)(r * 0.68f);
    int ly = cy - (int)(r * 0.68f) - 14;
    lv_canvas_draw_text(g_scopeCanvas, lx, ly, 70, &distLabelDsc, distBuf);
  }

  // --- LiDAR-Punktwolke (persistente Karte über alle Winkel-Buckets) ---
  lv_draw_rect_dsc_t ptDsc;
  lv_draw_rect_dsc_init(&ptDsc);
  ptDsc.border_width = 0;
  uint32_t nowDraw = millis();
  if (g_viewMode == VIEW_ALL || g_viewMode == VIEW_LIDAR_ONLY)
  for (int b = 0; b < LIDAR_NUM_BUCKETS; b++) {
    const LidarBucket &pt = g_lidarBuckets[b];
    if (pt.lastSeenMs == 0) continue;
    uint32_t age = nowDraw - pt.lastSeenMs;
    if (age > LIDAR_POINT_MAX_AGE_MS) continue;
    if (pt.distanceMm == 0 || pt.distanceMm > g_maxRangeMm) continue;

    float angleDeg = (b / 2.0f) + g_angleOffsetDeg; // Bucket-Index -> Grad (0.5°/Bucket)
    float rad = angleDeg * (float)M_PI / 180.0f;
    float rr  = (pt.distanceMm / g_maxRangeMm) * R;
    int px = cx + (int)(rr * sinf(rad));
    int py = cy - (int)(rr * cosf(rad));
    if (px < 0 || px >= SCOPE_W || py < 0 || py >= SCOPE_H) continue;

    // Einheitliches Grün für die gesamte Punktwolke (keine Farbabstufung
    // nach Signalstärke mehr) - das Alter entscheidet weiterhin nur, ob
    // der Punkt noch gezeichnet wird (s.o.), nicht seine Farbe.
    ptDsc.bg_color = lv_color_hex(0x20E020);
    ptDsc.bg_opa   = LV_OPA_COVER;
    ptDsc.radius   = LV_RADIUS_CIRCLE;
    lv_canvas_draw_rect(g_scopeCanvas, px - 1, py - 1, 2, 2, &ptDsc);
  }

  // Ein gemeinsamer Pulsschlag (0..1, atmend über eine Sinuskurve) treibt
  // sowohl die eigene Position als auch die Radar-Ziele an.
  float pulse = 0.5f + 0.5f * sinf((float)(nowDraw % 1200) / 1200.0f * 2.0f * (float)M_PI);

  // --- Eigene Position (pulsierend, Blau) ---
  {
    int originGlowR = 7 + (int)(pulse * 5.0f);            // 7..12 px
    lv_opa_t originGlowOpa = (lv_opa_t)(50 + pulse * 90);  // 50..140

    lv_draw_rect_dsc_t glowDsc;
    lv_draw_rect_dsc_init(&glowDsc);
    glowDsc.border_width = 0;
    glowDsc.bg_color = lv_color_hex(0x0080FF);
    glowDsc.bg_opa   = originGlowOpa;
    glowDsc.radius   = LV_RADIUS_CIRCLE;
    lv_canvas_draw_rect(g_scopeCanvas, cx - originGlowR, cy - originGlowR, originGlowR * 2, originGlowR * 2, &glowDsc);

    lv_draw_rect_dsc_t coreDsc;
    lv_draw_rect_dsc_init(&coreDsc);
    coreDsc.bg_color = lv_color_white();
    coreDsc.bg_opa   = LV_OPA_COVER;
    coreDsc.border_width = 1;
    coreDsc.border_color = lv_color_hex(0x0080FF);
    coreDsc.border_opa = LV_OPA_COVER;
    coreDsc.radius = LV_RADIUS_CIRCLE;
    lv_canvas_draw_rect(g_scopeCanvas, cx - 5, cy - 5, 10, 10, &coreDsc);

    // Pfeilspitze zeigt in Richtung g_angleOffsetDeg und dreht sich mit
    // den Drehen-Buttons mit - so ist immer sichtbar, wo "vorne" liegt
    lv_draw_line_dsc_t arrowDsc;
    lv_draw_line_dsc_init(&arrowDsc);
    arrowDsc.color = lv_color_hex(0x0080FF);
    arrowDsc.width = 2;
    arrowDsc.opa = LV_OPA_COVER;
    // Sensor-"vorne" liegt bei g_angleOffsetDeg=90 oben (12 Uhr).
    // dispRad direkt aus g_angleOffsetDeg: 90° = nach oben auf dem Schirm.
    float dispRad = (g_angleOffsetDeg - 90.0f) * (float)M_PI / 180.0f;
    int tipX = cx + (int)(20.0f * sinf(dispRad));
    int tipY = cy - (int)(20.0f * cosf(dispRad));
    float leftRad  = dispRad - 0.5f;
    float rightRad = dispRad + 0.5f;
    lv_point_t arrowLeft[2]  = { {(lv_coord_t)tipX, (lv_coord_t)tipY},
                                  {(lv_coord_t)(cx + (int)(8.0f * sinf(leftRad))),
                                   (lv_coord_t)(cy - (int)(8.0f * cosf(leftRad)))} };
    lv_point_t arrowRight[2] = { {(lv_coord_t)tipX, (lv_coord_t)tipY},
                                  {(lv_coord_t)(cx + (int)(8.0f * sinf(rightRad))),
                                   (lv_coord_t)(cy - (int)(8.0f * cosf(rightRad)))} };
    lv_canvas_draw_line(g_scopeCanvas, arrowLeft,  2, &arrowDsc);
    lv_canvas_draw_line(g_scopeCanvas, arrowRight, 2, &arrowDsc);
  }

  // --- Radar-Erfassungsbereich ---
  if (g_viewMode == VIEW_ALL || g_viewMode == VIEW_RADAR_ONLY)
  {
    const float RADAR_FOV_RAD = 120.0f * (float)M_PI / 180.0f;
    float fwdRad   = (g_angleOffsetDeg - 90.0f) * (float)M_PI / 180.0f;
    float leftRad  = fwdRad - RADAR_FOV_RAD / 2.0f;
    float rightRad = fwdRad + RADAR_FOV_RAD / 2.0f;
    // RD-03D hat real nur ~7m Reichweite - der Kegel darf also nie weiter
    // reichen als das, selbst wenn die aktuelle Zoomstufe mehr Raum zeigt.
    // Ist die Zoomstufe enger als 7m, reicht der Kegel wie bisher bis zum
    // Bildschirmrand (R), weil der Sensor dort ohnehin weitersieht.
    const float RADAR_MAX_RANGE_MM = 7000.0f;
    float radarReach = fminf((float)R, RADAR_MAX_RANGE_MM * pxPerMm);

    // Weiße, dünne Ränder des Kegels
    lv_draw_line_dsc_t edgeDsc;
    lv_draw_line_dsc_init(&edgeDsc);
    edgeDsc.color = lv_color_white();
    edgeDsc.width = 1;
    edgeDsc.opa   = 120;
    lv_point_t coneL[2] = {
      {(lv_coord_t)cx, (lv_coord_t)cy},
      {(lv_coord_t)(cx + (int)(radarReach * sinf(leftRad))),
       (lv_coord_t)(cy - (int)(radarReach * cosf(leftRad)))}
    };
    lv_point_t coneR[2] = {
      {(lv_coord_t)cx, (lv_coord_t)cy},
      {(lv_coord_t)(cx + (int)(radarReach * sinf(rightRad))),
       (lv_coord_t)(cy - (int)(radarReach * cosf(rightRad)))}
    };
    lv_canvas_draw_line(g_scopeCanvas, coneL, 2, &edgeDsc);
    lv_canvas_draw_line(g_scopeCanvas, coneR, 2, &edgeDsc);

    // Weißer Bogen am Kegelende
    const int SEGS = 24;
    lv_draw_line_dsc_t arcDsc;
    lv_draw_line_dsc_init(&arcDsc);
    arcDsc.color = lv_color_white();
    arcDsc.width = 1;
    arcDsc.opa   = 120;
    float prev_x = cx + radarReach * sinf(leftRad);
    float prev_y = cy - radarReach * cosf(leftRad);
    for (int s = 1; s <= SEGS; s++) {
      float a  = leftRad + (rightRad - leftRad) * s / SEGS;
      float nx = cx + radarReach * sinf(a);
      float ny = cy - radarReach * cosf(a);
      lv_point_t seg[2] = {
        {(lv_coord_t)(int)prev_x, (lv_coord_t)(int)prev_y},
        {(lv_coord_t)(int)nx,     (lv_coord_t)(int)ny}
      };
      lv_canvas_draw_line(g_scopeCanvas, seg, 2, &arcDsc);
      prev_x = nx; prev_y = ny;
    }

    // Ping-Radius: kreisförmige Welle die von cx/cy nach außen läuft
    // Nur innerhalb des Kegelbereichs gezeichnet (SEGS Bogen-Segmente)
    // Radius wächst von 0 bis radarReach im Takt eines separaten Ping-Timers
    static uint32_t pingStartMs = 0;
    const uint32_t PING_CYCLE_MS = 1800; // eine Ping-Welle alle 1.8s
    uint32_t pingAge = (nowDraw - pingStartMs) % PING_CYCLE_MS;
    if (pingAge < 100) pingStartMs = nowDraw - pingAge; // Neustart wenn Zyklus endet

    float pingFrac = (float)pingAge / PING_CYCLE_MS; // 0→1 = innen→außen
    float pingR    = radarReach * pingFrac;
    lv_opa_t pingOpa = (lv_opa_t)(200 * (1.0f - pingFrac)); // heller innen, verblasst nach außen

    if (pingR > 2.0f && pingOpa > 10) {
      lv_draw_line_dsc_t pingDsc;
      lv_draw_line_dsc_init(&pingDsc);
      pingDsc.color = lv_color_white();
      pingDsc.width = 1;
      pingDsc.opa   = pingOpa;
      float ppx = cx + pingR * sinf(leftRad);
      float ppy = cy - pingR * cosf(leftRad);
      for (int s = 1; s <= SEGS; s++) {
        float a   = leftRad + (rightRad - leftRad) * s / SEGS;
        float npx = cx + pingR * sinf(a);
        float npy = cy - pingR * cosf(a);
        lv_point_t pseg[2] = {
          {(lv_coord_t)(int)ppx, (lv_coord_t)(int)ppy},
          {(lv_coord_t)(int)npx, (lv_coord_t)(int)npy}
        };
        lv_canvas_draw_line(g_scopeCanvas, pseg, 2, &pingDsc);
        ppx = npx; ppy = npy;
      }
    }
  }

  // --- Radar-Ziele (pulsierende, glühende Marker mit Hold-Zeit, Rot) ---
  if (g_viewMode == VIEW_ALL || g_viewMode == VIEW_RADAR_ONLY)
  {
  float rotRad = (g_angleOffsetDeg - 90.0f) * (float)M_PI / 180.0f;
  float cosR = cosf(rotRad);
  float sinR = sinf(rotRad);

  for (uint8_t i = 0; i < MAX_RADAR_TARGETS; i++) {
    const RadarSlot &t = g_radarSlots[i];
    if (!t.everSeen) continue;
    if (nowDraw - t.lastSeenMs > RADAR_HOLD_MS) continue;

    float distMm = sqrtf((float)t.xMm * t.xMm + (float)t.yMm * t.yMm);
    if (distMm > g_maxRangeMm) continue;
    float rr = (distMm / g_maxRangeMm) * R;
    float scale = (distMm > 1.0f) ? (rr / distMm) : 0.0f;

    // Rohe Koordinaten in Display-Koordinaten transformieren (Rotation + Pan)
    float rxMm = (float)t.xMm;
    float ryMm = (float)t.yMm;
    float rotX =  rxMm * cosR + ryMm * sinR;
    float rotY = -rxMm * sinR + ryMm * cosR;
    int px = cx + (int)(rotX * pxPerMm);
    int py = cy - (int)(rotY * pxPerMm);
    if (px < 0 || px >= SCOPE_W || py < 0 || py >= SCOPE_H) continue;

    // Pulsierender Glow-Ring (Umriss pulsiert, Kern fix)
    int glowR = 12 + (int)(pulse * 6.0f);
    lv_draw_rect_dsc_t glowDsc;
    lv_draw_rect_dsc_init(&glowDsc);
    glowDsc.border_width = 2;
    glowDsc.border_color = lv_color_hex(0xFF2200);
    glowDsc.border_opa   = (lv_opa_t)(30 + pulse * 110);
    glowDsc.bg_opa       = LV_OPA_TRANSP;
    glowDsc.radius       = LV_RADIUS_CIRCLE;
    lv_canvas_draw_rect(g_scopeCanvas, px-glowR, py-glowR, glowR*2, glowR*2, &glowDsc);

    // Fester roter Kern — kein Pulsieren, immer voll sichtbar
    lv_draw_rect_dsc_t coreDsc;
    lv_draw_rect_dsc_init(&coreDsc);
    coreDsc.border_width = 2;
    coreDsc.border_color = lv_color_hex(0xFF4400);
    coreDsc.border_opa   = LV_OPA_COVER;
    coreDsc.bg_color     = lv_color_hex(0xFF0000);
    coreDsc.bg_opa       = LV_OPA_COVER;
    coreDsc.radius       = LV_RADIUS_CIRCLE;
    lv_canvas_draw_rect(g_scopeCanvas, px-6, py-6, 12, 12, &coreDsc);
  }

  } // end VIEW_ALL || VIEW_RADAR_ONLY (Radar-Ziele)

  // Gyro-Widget im Status-Panel-Bereich zeichnen
  drawGyroWidget();

  lv_obj_invalidate(g_scopeCanvas);
}

// ---------------------------------------------------------------------
// Sonar-Ping über I2S (roher I2S-DAC ohne Codec, Verstärker über STC8-I2C)
// ---------------------------------------------------------------------
bool pingerInit() {
  i2s_config_t cfg = {};
  cfg.mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX);
  cfg.sample_rate = PING_SAMPLE_RATE;
  cfg.bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT;
  cfg.channel_format = I2S_CHANNEL_FMT_ONLY_LEFT;
  cfg.communication_format = (i2s_comm_format_t)(I2S_COMM_FORMAT_STAND_I2S);
  cfg.intr_alloc_flags = ESP_INTR_FLAG_LEVEL1;
  cfg.dma_buf_count = 8;
  cfg.dma_buf_len   = 1024;
  cfg.use_apll = false;
  cfg.tx_desc_auto_clear = true;

  if (i2s_driver_install(I2S_NUM_0, &cfg, 0, nullptr) != ESP_OK) {
    Serial.println("[Pinger] i2s_driver_install fehlgeschlagen");
    return false;
  }

  i2s_pin_config_t pins = {};
  pins.bck_io_num   = AUDIO_GPIO_BCLK;
  pins.ws_io_num    = AUDIO_GPIO_LRCLK;
  pins.data_out_num = AUDIO_GPIO_SDATA;
  pins.data_in_num  = I2S_PIN_NO_CHANGE;

  if (i2s_set_pin(I2S_NUM_0, &pins) != ESP_OK) {
    Serial.println("[Pinger] i2s_set_pin fehlgeschlagen");
    return false;
  }

  // Verstärker einschalten (STC8H1KXX, AUDIO_SD active LOW = an, s. board_config.h)
  stc8_gpio_set_level(STC8_GPIO_OUT_AUDIO_SD, AUDIO_POWER_ENABLE);

  g_audioReady = true;
  return true;
}

// Submarine Sonar Ping — FM-Synthese mit Reverb, in PSRAM vorberechnet.
// freqHz skaliert die Grundfrequenz (Nähe = höher), volume = Lautstärke 0-1.
// Statischer Ping-Buffer in PSRAM — einmalig allokiert, wiederverwendet
static int16_t *g_pingBuf     = nullptr;
static const uint32_t PING_N  = (uint32_t)(PING_SAMPLE_RATE * 0.9f); // 14400 Samples
static volatile bool  g_pingBusy = false;

void initPingBuffer() {
  g_pingBuf = (int16_t*)heap_caps_malloc(PING_N * sizeof(int16_t),
                                          MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
}

struct PingParams { float freqHz; float volume; };
static PingParams g_pingParams;

static void pingTask(void *arg) {
  float freqHz = g_pingParams.freqHz;
  float volume = g_pingParams.volume;
  const uint32_t SR = PING_SAMPLE_RATE;
  const uint32_t N  = PING_N;

  const float warbleHz    = 7.0f;
  const float warbleDepth = 0.3f;
  const float decayRate   = 4.0f;

  for (uint32_t i = 0; i < N; i++) {
    float t        = (float)i / SR;
    float envelope = expf(-decayRate * (float)i / N);
    float phase    = 2.0f * M_PI * freqHz * t
                   + warbleDepth * sinf(2.0f * M_PI * warbleHz * t);
    g_pingBuf[i]   = (int16_t)(sinf(phase) * envelope * volume * 30000.0f);
  }

  size_t written = 0;
  i2s_write(I2S_NUM_0, g_pingBuf, N * sizeof(int16_t), &written, 0);
  g_pingBusy = false;
  vTaskDelete(nullptr);
}

void playPing(float freqHz, float volume, uint32_t durationMs) {
  if (!g_audioReady || !g_pingBuf || g_pingBusy) return;
  g_pingBusy        = true;
  g_pingParams.freqHz = freqHz;
  g_pingParams.volume = volume;
  // Core 0, Prio 1 — unter networkTask (Prio 2), Netz hat immer Vorrang
  xTaskCreatePinnedToCore(pingTask, "ping", 4096, nullptr, 1, nullptr, 0);
}

// Boot-Sound als FreeRTOS-Task auf Core 0 — kein Ruckeln durch LVGL-Konflikt
static void bootSoundTask(void *arg) {
  const uint32_t SR_CALC = 8000;                        // Berechnung bei 8kHz
  const uint32_t SR_I2S  = PING_SAMPLE_RATE;            // I2S bei 16kHz
  const uint32_t N_CALC  = (uint32_t)(SR_CALC * 1.95f); // 15600 Samples
  const uint32_t N_I2S   = N_CALC * 2;                  // 31200 nach Upsampling

  // In PSRAM vorberechnen bei 8kHz
  int16_t *calc = (int16_t*)heap_caps_malloc(N_CALC * sizeof(int16_t),
                                              MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  // I2S-Buffer bei 16kHz (upsampled)
  int16_t *play = (int16_t*)heap_caps_malloc(N_I2S * sizeof(int16_t),
                                              MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!calc || !play) {
    if (calc) heap_caps_free(calc);
    if (play) heap_caps_free(play);
    stc8_set_pwm_duty(STC8_PWM_LCD_BL_EN, 100);
    return;
  }

  struct Note { uint32_t start; float freq; float dur; };
  static const Note LEAD[] = {
    { (uint32_t)(SR_CALC*0.38f), 523.25f, 0.11f },
    { (uint32_t)(SR_CALC*0.51f), 659.25f, 0.11f },
    { (uint32_t)(SR_CALC*0.64f), 783.99f, 0.11f },
    { (uint32_t)(SR_CALC*0.77f), 1046.5f, 0.11f },
    { (uint32_t)(SR_CALC*0.90f), 880.00f, 0.24f },
  };
  const int N_LEAD = 5;

  // ── Berechnung bei 8kHz ─────────────────────────────────────────────────
  for (uint32_t i = 0; i < N_CALC; i++) {
    float t   = (float)i / SR_CALC;
    float sig = 0.0f;
    const float PAD_F[3] = { 130.8f, 196.0f, 261.6f };
    for (int k = 0; k < 3; k++) {
      float f   = PAD_F[k];
      float lfo = 0.003f * sinf(2*M_PI*3.5f*t);
      float s   = sinf(2*M_PI*f*(1+lfo)*t + 2.0f*sinf(2*M_PI*f*1.003f*t));
      s += sinf(2*M_PI*f*0.5f*t + 1.5f*sinf(2*M_PI*f*0.497f*t)) * 0.5f;
      float env = (t < 0.14f) ? (t/0.14f)
                : (t < 1.6f)  ? 1.0f
                : fmaxf(0.0f, 1.0f-(t-1.6f)/0.35f);
      sig += s * env * 0.26f;
    }
    for (int k = 0; k < N_LEAD; k++) {
      if (i < LEAD[k].start) continue;
      float tl  = (float)(i - LEAD[k].start) / SR_CALC;
      float dur = LEAD[k].dur;
      if (tl >= dur) continue;
      float f   = LEAD[k].freq;
      float n   = sinf(2*M_PI*f*tl + 2.5f*sinf(2*M_PI*f*2*tl));
      n += sinf(2*M_PI*f*2*tl + 1.5f*sinf(2*M_PI*f*0.5f*tl)) * 0.2f;
      float env = (tl < 0.005f)    ? (tl/0.005f)
                : (tl > dur-0.08f) ? fmaxf(0.0f,(dur-tl)/0.08f)
                : 1.0f;
      sig += n * env * 0.55f;
    }
    calc[i] = (int16_t)(tanhf(sig * 1.1f) * 0.88f * 30000.0f);
  }

  // Reverb in-place bei 8kHz
  const int D1 = (int)(SR_CALC * 0.023f);
  const int D2 = (int)(SR_CALC * 0.047f);
  for (uint32_t i = (uint32_t)D2; i < N_CALC; i++) {
    float s = calc[i] / 32767.0f;
    s += (calc[i-D1] / 32767.0f) * 0.28f;
    s += (calc[i-D2] / 32767.0f) * 0.14f;
    calc[i] = (int16_t)(tanhf(s) * 30000.0f);
  }

  // ── 2x Upsampling: jeden Sample zweimal (linear interpoliert) ───────────
  for (uint32_t i = 0; i < N_CALC; i++) {
    int16_t a = calc[i];
    int16_t b = (i + 1 < N_CALC) ? calc[i+1] : 0;
    play[i*2]   = a;
    play[i*2+1] = (int16_t)((a + b) / 2); // Interpolation
  }
  heap_caps_free(calc);

  // ── Berechnung fertig → Backlight einblenden während Sound startet ───────
  // Display war ~0.5-1s dunkel (Berechnungszeit) — jetzt sanft aufblenden
  // Der Fade läuft parallel zum Sound (I2S ist DMA-getrieben)
  // Abspielen — Balken läuft synchron mit dem Sound (0→100% während Wiedergabe)
  const uint32_t CHUNK    = 4096u;
  const uint32_t FADE_START = (N_I2S > (uint32_t)(SR_I2S * 0.5f))
                              ? N_I2S - (uint32_t)(SR_I2S * 0.5f) : 0;
  size_t written = 0;
  uint32_t offset = 0;
  int lastBl = 0;

  // Ersten Chunk anstoßen damit I2S sofort startet
  uint32_t first = min(CHUNK, N_I2S);
  i2s_write(I2S_NUM_0, play, first * sizeof(int16_t), &written, portMAX_DELAY);
  offset = first;

  // Backlight + Ladebalken parallel zum Sound
  for (int bl = 0; bl <= 100; bl += 5) {
    stc8_set_pwm_duty(STC8_PWM_LCD_BL_EN, bl);
    delay(12);
  }

  // Rest des Sounds ausspielen — Balken bleibt bei 100%
  while (offset < N_I2S) {
    uint32_t chunk = min(CHUNK, N_I2S - offset);
    i2s_write(I2S_NUM_0, play + offset, chunk * sizeof(int16_t),
              &written, portMAX_DELAY);
    offset += chunk;
  }

  heap_caps_free(play);
  // kein vTaskDelete — wird direkt als Funktion aufgerufen
}

void playBootSound() {
  if (!g_audioReady) return;
  // Synchron im aufrufenden Thread — Backlight ist noch aus, kein Ruckeln sichtbar
  bootSoundTask(nullptr);
}

// Bestimmt Entfernung des nächsten aktiven Radar-Ziels und löst je nach
// Distanz einen schnelleren/höheren oder langsameren/tieferen Ping aus -
// ohne Ziel: ruhiger Leerlauf-Blip. Gleiche Charakteristik wie der
// bisherige Python-Empfänger (0.3-8m -> 700-1400Hz, 0.9-0.12s Intervall).
void updateSonarPing() {
  static uint32_t lastPingMs = 0;
  uint32_t now = millis();

  float closestMm = -1.0f;
  for (uint8_t i = 0; i < MAX_RADAR_TARGETS; i++) {
    const RadarSlot &t = g_radarSlots[i];
    if (!t.everSeen) continue;
    if (now - t.lastSeenMs > RADAR_HOLD_MS) continue; // Hold-Zeit wie beim Zeichnen
    float d = sqrtf((float)t.xMm * t.xMm + (float)t.yMm * t.yMm);
    if (d > 0 && (closestMm < 0 || d < closestMm)) closestMm = d;
  }

  float freq, volume;
  uint32_t interval;
  if (closestMm < 0) {
    freq     = PING_IDLE_FREQ_HZ;
    interval = PING_IDLE_INTERVAL_MS;
    volume   = g_volume * 0.22f;
  } else {
    float d = constrain(closestMm, PING_NEAR_RANGE_MM, PING_FAR_RANGE_MM);
    // t=0 nah, t=1 fern — exponentiell: bei Nähe viel drastischer
    float t_lin = (d - PING_NEAR_RANGE_MM) / (PING_FAR_RANGE_MM - PING_NEAR_RANGE_MM);
    float t_exp = t_lin * t_lin * t_lin; // kubisch = sehr steil bei Nähe

    freq     = PING_NEAR_FREQ_HZ + t_exp * (PING_FAR_FREQ_HZ - PING_NEAR_FREQ_HZ);
    interval = (uint32_t)(PING_NEAR_INTERVAL_MS + t_exp * (float)(PING_FAR_INTERVAL_MS - PING_NEAR_INTERVAL_MS));

    // Lautstärke: nah = voll, fern = halbe Lautstärke
    volume   = g_volume * (1.0f - t_lin * 0.5f);
  }

  if (now - lastPingMs >= interval) {
    lastPingMs = now;
    if (!g_muted) playPing(freq, volume, 90);
  }
}

// ---------------------------------------------------------------------
// Bootscreen: deckt die fertige UI ab, solange Setup noch läuft.
// Läuft im gleichen scopeGreen()-Look wie der Rest der App, mit
// rotierendem Arc als "Ladeanimation" statt eines starren Ladebalkens.
// Wichtig: liegt schon fertig gerendert im Framebuffer, BEVOR das
// Backlight angeht - das ist der eigentliche Fix für die kurz
// aufblitzenden weißen Pixel beim Einschalten (Panel-RAM war vorher
// noch nie beschrieben worden, wenn das Backlight zu früh anging).
static void bootArcAnimCb(void *obj, int32_t v) {
  lv_arc_set_start_angle((lv_obj_t*)obj, v);
  lv_arc_set_end_angle((lv_obj_t*)obj, v + 70);
}

// Sanftes Pulsieren der Arc-Helligkeit (Hin- und Rückweg via playback_time) -
// zusätzlich zur Rotation, damit der Spinner mehr "Leben" hat.
static void bootArcPulseCb(void *obj, int32_t v) {
  lv_obj_set_style_arc_opa((lv_obj_t*)obj, (lv_opa_t)v, LV_PART_INDICATOR);
}

void createBootOverlay() {
  g_bootSkipped = false;
  g_bootOverlay = lv_obj_create(lv_scr_act());
  lv_obj_remove_style_all(g_bootOverlay);
  lv_obj_set_size(g_bootOverlay, DISPLAY_W, DISPLAY_H);
  lv_obj_set_pos(g_bootOverlay, 0, 0);
  lv_obj_clear_flag(g_bootOverlay, LV_OBJ_FLAG_SCROLLABLE);
  lv_obj_set_style_bg_color(g_bootOverlay, lv_color_black(), 0);
  lv_obj_set_style_bg_opa(g_bootOverlay, LV_OPA_COVER, 0);
  lv_obj_move_foreground(g_bootOverlay);

  // ── Rote Scan-Linien oben / unten ─────────────────────────────────────
  auto makeLine = [&](int y) {
    lv_obj_t *l = lv_obj_create(g_bootOverlay);
    lv_obj_remove_style_all(l);
    lv_obj_set_size(l, DISPLAY_W, 1);
    lv_obj_set_pos(l, 0, y);
    lv_obj_set_style_bg_color(l, lv_color_hex(0xFF2200), 0);
    lv_obj_set_style_bg_opa(l, 160, 0);
  };
  makeLine(52); makeLine(54);
  makeLine(DISPLAY_H - 54); makeLine(DISPLAY_H - 52);

  // ── [  SYS::BOOT  ] oben ──────────────────────────────────────────────
  lv_obj_t *sysTag = lv_label_create(g_bootOverlay);
  lv_obj_set_style_text_color(sysTag, lv_color_hex(0xFF2200), 0);
  lv_obj_set_style_text_font(sysTag, &lv_font_montserrat_14, 0);
  lv_obj_set_style_text_letter_space(sysTag, 3, 0);
  lv_label_set_text(sysTag, "[  SYS::BOOT  ]");
  lv_obj_align(sysTag, LV_ALIGN_TOP_MID, 0, 18);
  lv_obj_set_style_opa(sysTag, LV_OPA_TRANSP, 0);
  lv_obj_fade_in(sysTag, 300, 0);

  // ── Haupttitel ────────────────────────────────────────────────────────
  lv_obj_t *title = lv_label_create(g_bootOverlay);
  lv_obj_set_style_text_color(title, scopeGreen(255), 0);
  lv_obj_set_style_text_font(title, &lv_font_montserrat_14, 0);
  lv_obj_set_style_text_letter_space(title, 8, 0);
  lv_label_set_text(title, "R A D A R  //  L I D A R");
  lv_obj_align(title, LV_ALIGN_TOP_MID, 0, 72);
  lv_obj_set_style_opa(title, LV_OPA_TRANSP, 0);
  lv_obj_fade_in(title, 400, 100);

  lv_obj_t *sub = lv_label_create(g_bootOverlay);
  lv_obj_set_style_text_color(sub, lv_color_hex(0xFF2200), 0);
  lv_obj_set_style_text_font(sub, &lv_font_montserrat_14, 0);
  lv_obj_set_style_text_letter_space(sub, 3, 0);
  lv_label_set_text(sub, "TACTICAL SENSOR SYSTEM v2.0");
  lv_obj_align(sub, LV_ALIGN_TOP_MID, 0, 96);
  lv_obj_set_style_opa(sub, LV_OPA_TRANSP, 0);
  lv_obj_fade_in(sub, 400, 220);

  // Trennlinie unter Titel
  lv_obj_t *div = lv_obj_create(g_bootOverlay);
  lv_obj_remove_style_all(div);
  lv_obj_set_size(div, 380, 1);
  lv_obj_align(div, LV_ALIGN_TOP_MID, 0, 118);
  lv_obj_set_style_bg_color(div, scopeGreen(160), 0);
  lv_obj_set_style_bg_opa(div, 200, 0);

  // ── Live-Status-Panel (WiFi / LiDAR / Radar) ─────────────────────────
  lv_obj_t *statPanel = lv_obj_create(g_bootOverlay);
  lv_obj_remove_style_all(statPanel);
  lv_obj_set_size(statPanel, 380, 136);
  lv_obj_align(statPanel, LV_ALIGN_TOP_MID, 0, 126);
  lv_obj_set_style_bg_color(statPanel, lv_color_hex(0x050f05), 0);
  lv_obj_set_style_bg_opa(statPanel, 200, 0);
  lv_obj_set_style_border_color(statPanel, scopeGreen(60), 0);
  lv_obj_set_style_border_width(statPanel, 1, 0);
  lv_obj_set_style_radius(statPanel, 4, 0);
  lv_obj_clear_flag(statPanel, LV_OBJ_FLAG_SCROLLABLE);

  g_bootLblWifi  = lv_label_create(statPanel);
  lv_obj_set_style_text_font(g_bootLblWifi,  &lv_font_montserrat_14, 0);
  lv_obj_set_style_text_color(g_bootLblWifi, lv_color_hex(0xFF3300), 0);
  lv_obj_set_pos(g_bootLblWifi, 10, 8);
  lv_label_set_text(g_bootLblWifi, "> WIFI ............. [CONNECTING]");

  g_bootLblLidar = lv_label_create(statPanel);
  lv_obj_set_style_text_font(g_bootLblLidar, &lv_font_montserrat_14, 0);
  lv_obj_set_style_text_color(g_bootLblLidar, scopeGreen(120), 0);
  lv_obj_set_pos(g_bootLblLidar, 10, 38);
  lv_label_set_text(g_bootLblLidar, "> LIDAR ............ [WAITING]");

  g_bootLblRadar = lv_label_create(statPanel);
  lv_obj_set_style_text_font(g_bootLblRadar, &lv_font_montserrat_14, 0);
  lv_obj_set_style_text_color(g_bootLblRadar, scopeGreen(120), 0);
  lv_obj_set_pos(g_bootLblRadar, 10, 68);
  lv_label_set_text(g_bootLblRadar, "> RADAR ............ [WAITING]");

  g_bootLblGyro = lv_label_create(statPanel);
  lv_obj_set_style_text_font(g_bootLblGyro, &lv_font_montserrat_14, 0);
  lv_obj_set_style_text_color(g_bootLblGyro, scopeGreen(120), 0);
  lv_obj_set_pos(g_bootLblGyro, 10, 98);
  lv_label_set_text(g_bootLblGyro, "> IMU .............. [WAITING]");

  lv_obj_set_style_opa(statPanel, LV_OPA_TRANSP, 0);
  lv_obj_fade_in(statPanel, 400, 350);

  // ── Doppelte rotierende Arcs — UNTEN, exakt gleicher Mittelpunkt ─────
  // Mittelpunkt: horizontal zentriert, 55px vom unteren Rand
  // lv_obj_set_pos setzt die linke obere Ecke, also: x = (800-size)/2, y = 480-55-size/2
  const int ARC_CX = DISPLAY_W / 2;
  // Mittig zwischen Status-Panel-Unterkante (126+136=262) und Ladebalken (480-74=406)
  const int ARC_CY = (262 + 406) / 2;  // 334px
  const int ARC_OUTER_R = 100;
  const int ARC_INNER_R = 70;

  lv_obj_t *arcOuter = lv_arc_create(g_bootOverlay);
  lv_obj_remove_style(arcOuter, NULL, LV_PART_KNOB);
  lv_obj_clear_flag(arcOuter, LV_OBJ_FLAG_CLICKABLE);
  lv_obj_set_size(arcOuter, ARC_OUTER_R, ARC_OUTER_R);
  lv_obj_set_pos(arcOuter, ARC_CX - ARC_OUTER_R/2, ARC_CY - ARC_OUTER_R/2);
  lv_arc_set_bg_angles(arcOuter, 0, 360);
  lv_obj_set_style_arc_width(arcOuter, 3, LV_PART_MAIN);
  lv_obj_set_style_arc_color(arcOuter, lv_color_hex(0x1a0000), LV_PART_MAIN);
  lv_obj_set_style_arc_width(arcOuter, 3, LV_PART_INDICATOR);
  lv_obj_set_style_arc_color(arcOuter, lv_color_hex(0xFF2200), LV_PART_INDICATOR);
  lv_arc_set_angles(arcOuter, 0, 40);
  lv_obj_set_style_opa(arcOuter, LV_OPA_TRANSP, 0);
  lv_obj_fade_in(arcOuter, 400, 500);

  g_bootArc = lv_arc_create(g_bootOverlay);
  lv_obj_remove_style(g_bootArc, NULL, LV_PART_KNOB);
  lv_obj_clear_flag(g_bootArc, LV_OBJ_FLAG_CLICKABLE);
  lv_obj_set_size(g_bootArc, ARC_INNER_R, ARC_INNER_R);
  lv_obj_set_pos(g_bootArc, ARC_CX - ARC_INNER_R/2, ARC_CY - ARC_INNER_R/2);
  lv_arc_set_bg_angles(g_bootArc, 0, 360);
  lv_obj_set_style_arc_width(g_bootArc, 4, LV_PART_MAIN);
  lv_obj_set_style_arc_color(g_bootArc, lv_color_hex(0x0a2a0a), LV_PART_MAIN);
  lv_obj_set_style_arc_width(g_bootArc, 4, LV_PART_INDICATOR);
  lv_obj_set_style_arc_color(g_bootArc, scopeGreen(255), LV_PART_INDICATOR);
  lv_arc_set_angles(g_bootArc, 180, 250);
  lv_obj_set_style_opa(g_bootArc, LV_OPA_TRANSP, 0);
  lv_obj_fade_in(g_bootArc, 400, 500);

  lv_anim_t spinOuter;
  lv_anim_init(&spinOuter);
  lv_anim_set_var(&spinOuter, arcOuter);
  lv_anim_set_exec_cb(&spinOuter, bootArcAnimCb);
  lv_anim_set_values(&spinOuter, 0, 360);
  lv_anim_set_time(&spinOuter, 800);
  lv_anim_set_repeat_count(&spinOuter, LV_ANIM_REPEAT_INFINITE);
  lv_anim_set_delay(&spinOuter, 500);
  lv_anim_start(&spinOuter);

  lv_anim_t spin;
  lv_anim_init(&spin);
  lv_anim_set_var(&spin, g_bootArc);
  lv_anim_set_exec_cb(&spin, bootArcAnimCb);
  lv_anim_set_values(&spin, 360, 0);
  lv_anim_set_time(&spin, 1400);
  lv_anim_set_repeat_count(&spin, LV_ANIM_REPEAT_INFINITE);
  lv_anim_set_delay(&spin, 500);
  lv_anim_start(&spin);

  lv_anim_t pulse;
  lv_anim_init(&pulse);
  lv_anim_set_var(&pulse, g_bootArc);
  lv_anim_set_exec_cb(&pulse, bootArcPulseCb);
  lv_anim_set_values(&pulse, 120, 255);
  lv_anim_set_time(&pulse, 700);
  lv_anim_set_playback_time(&pulse, 700);
  lv_anim_set_repeat_count(&pulse, LV_ANIM_REPEAT_INFINITE);
  lv_anim_set_delay(&pulse, 500);
  lv_anim_start(&pulse);

  // ── Ladebalken (wird in Phase 2 per lv_bar_set_value gefüllt) ─────────
  // Rahmen
  lv_obj_t *barBg = lv_obj_create(g_bootOverlay);
  lv_obj_remove_style_all(barBg);
  lv_obj_set_size(barBg, 380, 10);
  lv_obj_align(barBg, LV_ALIGN_BOTTOM_MID, 0, -72);
  lv_obj_set_style_bg_color(barBg, lv_color_hex(0x0a1a0a), 0);
  lv_obj_set_style_bg_opa(barBg, 220, 0);
  lv_obj_set_style_border_color(barBg, scopeGreen(80), 0);
  lv_obj_set_style_border_width(barBg, 1, 0);
  lv_obj_set_style_radius(barBg, 3, 0);
  lv_obj_set_style_opa(barBg, LV_OPA_TRANSP, 0);
  lv_obj_fade_in(barBg, 400, 700);

  g_bootBar = lv_bar_create(g_bootOverlay);
  lv_obj_set_size(g_bootBar, 376, 6);
  lv_obj_align(g_bootBar, LV_ALIGN_BOTTOM_MID, 0, -74);
  lv_bar_set_range(g_bootBar, 0, 100);
  lv_bar_set_value(g_bootBar, 0, LV_ANIM_OFF);
  lv_obj_set_style_bg_color(g_bootBar, lv_color_hex(0x0a1a0a), LV_PART_MAIN);
  lv_obj_set_style_bg_opa(g_bootBar, LV_OPA_TRANSP, LV_PART_MAIN);
  lv_obj_set_style_radius(g_bootBar, 2, LV_PART_MAIN);
  lv_obj_set_style_bg_color(g_bootBar, scopeGreen(220), LV_PART_INDICATOR);
  lv_obj_set_style_bg_opa(g_bootBar, LV_OPA_COVER, LV_PART_INDICATOR);
  lv_obj_set_style_radius(g_bootBar, 2, LV_PART_INDICATOR);
  // Grüner Glow-Effekt auf dem Balken
  lv_obj_set_style_shadow_color(g_bootBar, scopeGreen(255), LV_PART_INDICATOR);
  lv_obj_set_style_shadow_width(g_bootBar, 6, LV_PART_INDICATOR);
  lv_obj_set_style_shadow_opa(g_bootBar, 160, LV_PART_INDICATOR);
  lv_obj_set_style_opa(g_bootBar, LV_OPA_TRANSP, 0);
  lv_obj_fade_in(g_bootBar, 400, 700);

  // ── Haupt-Statuszeile (verbindet...) ──────────────────────────────────
  g_bootStatusLabel = lv_label_create(g_bootOverlay);
  lv_obj_set_style_text_color(g_bootStatusLabel, lv_color_hex(0xFF3300), 0);
  lv_obj_set_style_text_font(g_bootStatusLabel, &lv_font_montserrat_14, 0);
  lv_obj_set_style_text_letter_space(g_bootStatusLabel, 2, 0);
  lv_label_set_text(g_bootStatusLabel, "> WLAN VERBINDEN...");
  lv_obj_align(g_bootStatusLabel, LV_ALIGN_BOTTOM_MID, 0, -14);
  lv_obj_set_style_opa(g_bootStatusLabel, LV_OPA_TRANSP, 0);
  lv_obj_fade_in(g_bootStatusLabel, 400, 600);

  // ── Skip-Button unten rechts ──────────────────────────────────────────
  lv_obj_t *skipBtn = lv_btn_create(g_bootOverlay);
  lv_obj_set_size(skipBtn, 100, 34);
  lv_obj_align(skipBtn, LV_ALIGN_BOTTOM_RIGHT, -10, -8);
  lv_obj_set_style_bg_color(skipBtn, lv_color_hex(0x1a0000), 0);
  lv_obj_set_style_bg_opa(skipBtn, 200, 0);
  lv_obj_set_style_border_color(skipBtn, lv_color_hex(0xFF2200), 0);
  lv_obj_set_style_border_width(skipBtn, 1, 0);
  lv_obj_set_style_radius(skipBtn, 6, 0);
  lv_obj_t *skipLbl = lv_label_create(skipBtn);
  lv_label_set_text(skipLbl, LV_SYMBOL_NEXT "  SKIP");
  lv_obj_set_style_text_color(skipLbl, lv_color_hex(0xFF3300), 0);
  lv_obj_center(skipLbl);
  lv_obj_add_event_cb(skipBtn, [](lv_event_t *e){ g_bootSkipped = true; }, LV_EVENT_CLICKED, nullptr);
  lv_obj_set_style_opa(skipBtn, LV_OPA_TRANSP, 0);
  lv_obj_fade_in(skipBtn, 400, 800);

  // ── Hardware-Info unten links ──────────────────────────────────────────
  lv_obj_t *hwInfo = lv_label_create(g_bootOverlay);
  lv_obj_set_style_text_color(hwInfo, scopeGreen(70), 0);
  lv_obj_set_style_text_font(hwInfo, &lv_font_montserrat_14, 0);
  lv_label_set_text(hwInfo, "ESP32-P4  //  sudo_solder");
  lv_obj_align(hwInfo, LV_ALIGN_BOTTOM_LEFT, 10, -12);
  lv_obj_set_style_opa(hwInfo, LV_OPA_TRANSP, 0);
  lv_obj_fade_in(hwInfo, 400, 700);
}


void setBootStatus(const char *text) {
  if (!g_bootStatusLabel) return;
  lvgl_port_lock(-1);
  char buf[80];
  snprintf(buf, sizeof(buf), "> %s", text);
  lv_label_set_text(g_bootStatusLabel, buf);
  lvgl_port_unlock();
}

void removeBootOverlay() {
  if (!g_bootOverlay) return;
  lvgl_port_lock(-1);
  lv_obj_del(g_bootOverlay);
  g_bootOverlay     = nullptr;
  g_bootStatusLabel = nullptr;
  g_bootArc         = nullptr;
  g_bootLblWifi     = nullptr;
  g_bootLblLidar    = nullptr;
  g_bootLblRadar    = nullptr;
  g_bootLblGyro     = nullptr;
  g_bootBar         = nullptr;
  lvgl_port_unlock();
}

void createUI() {
  lv_obj_t *scr = lv_scr_act();
  lv_obj_set_style_bg_color(scr, lv_color_black(), 0);

  // Vollbild-Canvas (kein Sidebar mehr – alles transparent drüber)
  createScopeCanvas();

  const int PAD  = 6;
  const int BS   = 48;
  const int BSTEP = BS + 4;

  // Hilfsfunktion: transparenter Button über dem Canvas
  auto makeBtn = [&](const char *sym, lv_event_cb_t cb, int px, int py) -> lv_obj_t* {
    lv_obj_t *btn = lv_btn_create(scr);
    lv_obj_set_size(btn, BS, BS);
    lv_obj_set_pos(btn, px, py);
    lv_obj_set_style_bg_color(btn, lv_color_hex(0x000000), 0);
    lv_obj_set_style_bg_opa(btn, 120, 0);               // halbtransparent
    lv_obj_set_style_border_color(btn, lv_color_hex(0x336633), 0);
    lv_obj_set_style_border_width(btn, 1, 0);
    lv_obj_set_style_radius(btn, 8, 0);
    lv_obj_t *lbl = lv_label_create(btn);
    lv_label_set_text(lbl, sym);
    lv_obj_set_style_text_color(lbl, lv_color_white(), 0);
    lv_obj_center(lbl);
    if (cb) lv_obj_add_event_cb(btn, cb, LV_EVENT_CLICKED, nullptr);
    return btn;
  };

  // ── OBEN LINKS: Status-Panel transparent ─────────────────────────────
  // Kleines Panel mit halbtransparentem Hintergrund, Zeilen untereinander
  lv_obj_t *statusPanel = lv_obj_create(scr);
  lv_obj_set_size(statusPanel, 107, 200);
  lv_obj_set_pos(statusPanel, PAD, PAD);
  lv_obj_set_style_bg_color(statusPanel, lv_color_black(), 0);
  lv_obj_set_style_bg_opa(statusPanel, 110, 0);
  lv_obj_set_style_border_width(statusPanel, 0, 0);
  lv_obj_set_style_radius(statusPanel, 6, 0);
  lv_obj_set_style_pad_all(statusPanel, 0, 0);
  lv_obj_clear_flag(statusPanel, LV_OBJ_FLAG_SCROLLABLE);

  // Zeile 0: WiFi
  g_ledConnection = lv_led_create(statusPanel);
  lv_obj_set_size(g_ledConnection, 10, 10);
  lv_obj_set_pos(g_ledConnection, 6, 8);
  lv_led_set_color(g_ledConnection, lv_palette_main(LV_PALETTE_RED));
  lv_led_off(g_ledConnection);
  g_labelStatus = lv_label_create(statusPanel);
  lv_obj_set_style_text_color(g_labelStatus, lv_color_white(), 0);
  lv_obj_set_style_text_font(g_labelStatus, &lv_font_montserrat_14, 0);
  lv_obj_set_pos(g_labelStatus, 22, 5);
  lv_label_set_text(g_labelStatus, "WiFi");

  // Zeile 1: LiDAR
  g_ledLidar = lv_led_create(statusPanel);
  lv_obj_set_size(g_ledLidar, 10, 10);
  lv_obj_set_pos(g_ledLidar, 6, 30);
  lv_led_off(g_ledLidar);
  g_labelLidar = lv_label_create(statusPanel);
  lv_obj_set_style_text_color(g_labelLidar, lv_color_white(), 0);
  lv_obj_set_style_text_font(g_labelLidar, &lv_font_montserrat_14, 0);
  lv_obj_set_pos(g_labelLidar, 22, 27);
  lv_label_set_text(g_labelLidar, "LiDAR");

  // Zeile 2: Radar
  g_ledRadar = lv_led_create(statusPanel);
  lv_obj_set_size(g_ledRadar, 10, 10);
  lv_obj_set_pos(g_ledRadar, 6, 52);
  lv_led_off(g_ledRadar);
  g_labelRadar = lv_label_create(statusPanel);
  lv_obj_set_style_text_color(g_labelRadar, lv_color_white(), 0);
  lv_obj_set_style_text_font(g_labelRadar, &lv_font_montserrat_14, 0);
  lv_obj_set_pos(g_labelRadar, 22, 49);
  lv_label_set_text(g_labelRadar, "Radar");

  // Zeile 3: Batterie

  g_labelBat = lv_label_create(statusPanel);
  lv_obj_set_style_text_color(g_labelBat, lv_color_white(), 0);
  lv_obj_set_style_text_font(g_labelBat, &lv_font_montserrat_14, 0);
  lv_obj_set_pos(g_labelBat, 6, 72);
  lv_label_set_text(g_labelBat, LV_SYMBOL_BATTERY_EMPTY " --");

  // Zeile 4: WiFi RSSI
  g_labelWifiSignal = lv_label_create(statusPanel);
  lv_obj_set_style_text_color(g_labelWifiSignal, lv_color_white(), 0);
  lv_obj_set_style_text_font(g_labelWifiSignal, &lv_font_montserrat_14, 0);
  lv_obj_set_pos(g_labelWifiSignal, 6, 94);
  lv_label_set_text(g_labelWifiSignal, LV_SYMBOL_WIFI " --");

  // Zeile 5+6: Gyro (eine Zeile pro Achsenpaar)
  // ── View-Toggle-Button: wird weiter unten bei den Buttons platziert ──

  // ── OBEN RECHTS: SLAM-Button + 3D-Gyro-Widget ────────────────────────
  makeBtn(LV_SYMBOL_GPS, onSlamToggle, DISPLAY_W - BS - PAD, PAD);

  // WLAN-Signalstärke links neben dem SLAM-Button
  // WiFi-Signal jetzt im Status-Panel (s.o.)

  // "Kein WLAN"-Warnbanner - rotes Dreieck + Text, standardmäßig versteckt.
  // Wird nur in updateUI() eingeblendet, wenn die Verbindung während des
  // Betriebs abbricht (nicht beim ersten Boot - das übernimmt der Bootscreen).
  g_wifiWarning = lv_obj_create(scr);
  lv_obj_set_size(g_wifiWarning, 380, 56);
  lv_obj_align(g_wifiWarning, LV_ALIGN_TOP_MID, 0, 50);
  lv_obj_set_style_bg_color(g_wifiWarning, lv_color_hex(0x330000), 0);
  lv_obj_set_style_bg_opa(g_wifiWarning, 220, 0);
  lv_obj_set_style_border_color(g_wifiWarning, lv_palette_main(LV_PALETTE_RED), 0);
  lv_obj_set_style_border_width(g_wifiWarning, 2, 0);
  lv_obj_set_style_radius(g_wifiWarning, 8, 0);
  lv_obj_clear_flag(g_wifiWarning, LV_OBJ_FLAG_SCROLLABLE);
  lv_obj_clear_flag(g_wifiWarning, LV_OBJ_FLAG_CLICKABLE);

  lv_obj_t *warnIcon = lv_label_create(g_wifiWarning);
  lv_obj_set_style_text_color(warnIcon, lv_palette_main(LV_PALETTE_RED), 0);
  lv_obj_set_style_text_font(warnIcon, &lv_font_montserrat_14, 0);
  lv_label_set_text(warnIcon, LV_SYMBOL_WARNING);
  lv_obj_align(warnIcon, LV_ALIGN_LEFT_MID, 12, 0);

  lv_obj_t *warnLabel = lv_label_create(g_wifiWarning);
  lv_obj_set_style_text_color(warnLabel, lv_color_white(), 0);
  lv_obj_set_style_text_font(warnLabel, &lv_font_montserrat_14, 0);
  lv_label_set_text(warnLabel, "NO WIFI CONNECTION");
  lv_obj_align(warnLabel, LV_ALIGN_CENTER, 14, 0);

  lv_obj_add_flag(g_wifiWarning, LV_OBJ_FLAG_HIDDEN);


  // ── UNTEN LINKS: Zoom +/- und Drehen ─────────────────────────────────
  int plX = PAD;
  int plY = DISPLAY_H - 2*BSTEP - PAD;
  makeBtn(LV_SYMBOL_MINUS,        onZoomOutClicked, plX,       plY);
  makeBtn(LV_SYMBOL_PLUS,         onZoomInClicked,  plX+BSTEP, plY);
  makeBtn(LV_SYMBOL_REFRESH " -", onRotateCCW,      plX,       plY+BSTEP);
  makeBtn(LV_SYMBOL_REFRESH " +", onRotateCW,       plX+BSTEP, plY+BSTEP);

  // ── View-Toggle über Slider, Slider über Mute, Mute über Zoom ────────
  // View-Toggle
  g_btnView = lv_btn_create(scr);
  lv_obj_set_size(g_btnView, 2*BSTEP-4, 36);
  lv_obj_set_pos(g_btnView, plX, plY - 124);
  lv_obj_set_style_bg_color(g_btnView, lv_color_hex(0x000000), 0);
  lv_obj_set_style_bg_opa(g_btnView, 140, 0);
  lv_obj_set_style_border_color(g_btnView, lv_color_hex(0x336633), 0);
  lv_obj_set_style_border_width(g_btnView, 1, 0);
  lv_obj_set_style_radius(g_btnView, 8, 0);
  g_lblView = lv_label_create(g_btnView);
  lv_label_set_text(g_lblView, LV_SYMBOL_EYE_OPEN "  ALL");
  lv_obj_set_style_text_color(g_lblView, lv_color_white(), 0);
  lv_obj_center(g_lblView);
  lv_obj_add_event_cb(g_btnView, onViewToggle, LV_EVENT_CLICKED, nullptr);

  // Mute + Slider direkt über den Zoom-Buttons
  lv_obj_t *btnM = lv_btn_create(scr);
  lv_obj_set_size(btnM, 2*BSTEP-4, 36);
  lv_obj_set_pos(btnM, plX, plY - 40);
  lv_obj_set_style_bg_color(btnM, lv_color_hex(0x000000), 0);
  lv_obj_set_style_bg_opa(btnM, 120, 0);
  lv_obj_set_style_border_color(btnM, lv_color_hex(0x336633), 0);
  lv_obj_set_style_border_width(btnM, 1, 0);
  lv_obj_set_style_radius(btnM, 8, 0);
  g_labelMuteIcon = lv_label_create(btnM);
  lv_label_set_text(g_labelMuteIcon, LV_SYMBOL_MUTE "  Mute");
  lv_obj_set_style_text_color(g_labelMuteIcon, lv_color_white(), 0);
  lv_obj_center(g_labelMuteIcon);
  lv_obj_add_event_cb(btnM, onMuteClicked, LV_EVENT_CLICKED, nullptr);

  lv_obj_t *slider = lv_slider_create(scr);
  lv_obj_set_size(slider, 2*BSTEP-4, 28);
  lv_obj_set_pos(slider, plX, plY - 76);
  lv_slider_set_range(slider, 0, 100);
  lv_slider_set_value(slider, (int)(g_volume * 100), LV_ANIM_OFF);
  lv_obj_set_style_bg_color(slider, lv_color_hex(0x0a2a0a), LV_PART_MAIN);
  lv_obj_set_style_bg_opa(slider, 180, LV_PART_MAIN);
  lv_obj_set_style_bg_color(slider, lv_color_hex(0x2a5a2a), LV_PART_INDICATOR);
  lv_obj_set_style_bg_color(slider, lv_color_white(), LV_PART_KNOB);
  lv_obj_set_style_pad_all(slider, 4, LV_PART_KNOB);
  lv_obj_add_event_cb(slider, onVolumeChanged, LV_EVENT_VALUE_CHANGED, nullptr);

  // ── UNTEN RECHTS: Pan-Pfeile + Zentrierung ───────────────────────────
  int prX = DISPLAY_W - 3*BSTEP - PAD;
  int prY = DISPLAY_H - 3*BSTEP - PAD;
  makeBtn(LV_SYMBOL_UP,    onPanUp,     prX+BSTEP,   prY);
  makeBtn(LV_SYMBOL_LEFT,  onPanLeft,   prX,         prY+BSTEP);
  makeBtn(LV_SYMBOL_HOME,  onPanCenter, prX+BSTEP,   prY+BSTEP);
  makeBtn(LV_SYMBOL_RIGHT, onPanRight,  prX+2*BSTEP, prY+BSTEP);
  makeBtn(LV_SYMBOL_DOWN,  onPanDown,   prX+BSTEP,   prY+2*BSTEP);
}


// ---------------------------------------------------------------------
// Button-Callbacks
// ---------------------------------------------------------------------
void onZoomOutClicked(lv_event_t *e) {
  if (g_zoomIndex < ZOOM_LEVEL_COUNT - 1) {
    float oldRange = g_maxRangeMm;
    g_zoomIndex++;
    g_maxRangeMm = ZOOM_LEVELS_MM[g_zoomIndex];
    // Pan (in mm gespeichert) mitskalieren, damit der blaue Punkt an der
    // gleichen Bildschirmposition bleibt - sonst verschiebt er sich beim
    // Zoomen, weil dieselbe mm-Distanz bei anderer Reichweite andere Pixel ergibt.
    float ratio = g_maxRangeMm / oldRange;
    g_panX *= ratio;
    g_panY *= ratio;
  }
  g_bgDirty = true;
}

void onZoomInClicked(lv_event_t *e) {
  if (g_zoomIndex > 0) {
    float oldRange = g_maxRangeMm;
    g_zoomIndex--;
    g_maxRangeMm = ZOOM_LEVELS_MM[g_zoomIndex];
    float ratio = g_maxRangeMm / oldRange;
    g_panX *= ratio;
    g_panY *= ratio;
  }
  g_bgDirty = true;
}

void onRotateCCW(lv_event_t *e) { g_angleOffsetDeg = fmodf(g_angleOffsetDeg - 10.0f + 360.0f, 360.0f); }
void onRotateCW(lv_event_t *e)  { g_angleOffsetDeg = fmodf(g_angleOffsetDeg + 10.0f, 360.0f); }

void onSlamToggle(lv_event_t *e) {
  g_slamMode = !g_slamMode;
  if (g_slamMode) {
    // Karte und Pose bei Aktivierung resetten
    if (g_map) memset(g_map, 0, MAP_W * MAP_H);
    g_pose = { 0.0f, 0.0f, 0.0f };
    g_slamReady = false;
  }
  // Button-Farbe wechseln um Status anzuzeigen
  lv_obj_t *btn = lv_event_get_target(e);
  lv_obj_set_style_bg_color(btn,
    g_slamMode ? lv_color_hex(0x004400) : lv_color_hex(0x0a2a0a), 0);
}

void onViewToggle(lv_event_t *e) {
  // Durchschalten: ALL -> RADAR_ONLY -> LIDAR_ONLY -> ALL
  g_viewMode = (ViewMode)((g_viewMode + 1) % 3);

  if (!g_lblView || !g_btnView) return;

  switch (g_viewMode) {
    case VIEW_ALL:
      lv_label_set_text(g_lblView, LV_SYMBOL_EYE_OPEN "  ALL");
      lv_obj_set_style_bg_color(g_btnView, lv_color_hex(0x000000), 0);
      lv_obj_set_style_border_color(g_btnView, lv_color_hex(0x336633), 0);
      break;
    case VIEW_RADAR_ONLY:
      lv_label_set_text(g_lblView, LV_SYMBOL_WARNING "  RADAR");
      lv_obj_set_style_bg_color(g_btnView, lv_color_hex(0x220000), 0);
      lv_obj_set_style_border_color(g_btnView, lv_color_hex(0xFF2200), 0);
      break;
    case VIEW_LIDAR_ONLY:
      lv_label_set_text(g_lblView, LV_SYMBOL_GPS "  LIDAR");
      lv_obj_set_style_bg_color(g_btnView, lv_color_hex(0x001a00), 0);
      lv_obj_set_style_border_color(g_btnView, lv_color_hex(0x00FF44), 0);
      break;
  }
  g_bgDirty = true;
}



// Pan: 10% der aktuellen Reichweite pro Schritt
// Pan: Knopf-Richtung = Bewegung des blauen Punktes (nicht der Karte)
// Punkt nach links  → panX nimmt ab (Karte verschiebt sich nach rechts)
// Punkt nach rechts → panX nimmt zu
// Punkt nach oben   → panY nimmt zu
// Punkt nach unten  → panY nimmt ab
void onPanUp(lv_event_t *e)    { g_panY += g_maxRangeMm * 0.10f; }
void onPanDown(lv_event_t *e)  { g_panY -= g_maxRangeMm * 0.10f; }
void onPanLeft(lv_event_t *e)  { g_panX -= g_maxRangeMm * 0.10f; }
void onPanRight(lv_event_t *e) { g_panX += g_maxRangeMm * 0.10f; }
void onPanCenter(lv_event_t *e) { resetPanToDefault(); }

void onMuteClicked(lv_event_t *e) {
  g_muted = !g_muted;
  if (g_labelMuteIcon) {
    lv_label_set_text(g_labelMuteIcon, g_muted ? LV_SYMBOL_MUTE " Mute" : LV_SYMBOL_VOLUME_MAX " Sound");
  }
}

void onVolumeChanged(lv_event_t *e) {
  lv_obj_t *slider = lv_event_get_target(e);
  g_volume = lv_slider_get_value(slider) / 100.0f;
}

// ---------------------------------------------------------------------
// Gyro-Anzeige: gleiche Optik wie auf dem OLED des Senders -
// Ring mit rotierendem Yaw-Marker, fester Pfeil zeigt immer "vorne",
// Pitch als vertikaler Balken rechts, Roll als horizontaler Balken unten.
// Nutzt echte Kreise (drawCircle-Helper, s.o.) statt LVGL-Rechtecke mit
// abgerundeten Ecken, damit der Ring nicht wie ein Rechteck aussieht.
// Position: oben rechts, unterhalb des SLAM-Buttons.
void drawGyroWidget() {
  if (!g_scopeCanvas || !g_scopeBuf) return;

  // Status-Panel: x=6, y=6, Breite=160
  // Gyro-Widget: cx mittig im Panel, cy unterhalb RSSI (y=94 im Panel → abs y=100+R)
  const int R  = 18;
  const int cx = 6 + 6 + R;        // 30 — links ausgerichtet wie RSSI (Panel x=6, Label x=6 im Panel)
  const int cy = 6 + 94 + 30 + R;  // 154 — weiter nach unten, kein Überschneiden mit RSSI

  float yawRad = g_orient.yaw * (float)M_PI / 180.0f;

  // Äußerer Ring
  drawCircle(g_scopeBuf, SCOPE_W, SCOPE_H, cx, cy, R, lv_color_white(), 140);

  // Yaw-Marker auf dem Ring
  int mx = cx + (int)(R * sinf(yawRad));
  int my = cy - (int)(R * cosf(yawRad));
  lv_draw_rect_dsc_t markerDsc; lv_draw_rect_dsc_init(&markerDsc);
  markerDsc.border_width = 0; markerDsc.radius = LV_RADIUS_CIRCLE;
  markerDsc.bg_color = lv_color_hex(0x0080FF); markerDsc.bg_opa = LV_OPA_COVER;
  lv_canvas_draw_rect(g_scopeCanvas, mx - 3, my - 3, 6, 6, &markerDsc);

  // Pfeil fest nach oben
  lv_draw_line_dsc_t arrowDsc; lv_draw_line_dsc_init(&arrowDsc);
  arrowDsc.color = lv_color_white(); arrowDsc.width = 2; arrowDsc.opa = LV_OPA_COVER;
  int tipX = cx, tipY = cy - R + 3;
  lv_point_t shaft[2] = { {(lv_coord_t)cx, (lv_coord_t)cy}, {(lv_coord_t)tipX, (lv_coord_t)tipY} };
  lv_canvas_draw_line(g_scopeCanvas, shaft, 2, &arrowDsc);
  lv_point_t headL[2] = { {(lv_coord_t)tipX, (lv_coord_t)tipY}, {(lv_coord_t)(tipX - 3), (lv_coord_t)(tipY + 5)} };
  lv_point_t headR[2] = { {(lv_coord_t)tipX, (lv_coord_t)tipY}, {(lv_coord_t)(tipX + 3), (lv_coord_t)(tipY + 5)} };
  lv_canvas_draw_line(g_scopeCanvas, headL, 2, &arrowDsc);
  lv_canvas_draw_line(g_scopeCanvas, headR, 2, &arrowDsc);

  // Pitch-Balken rechts vom Ring
  const int pitchBarH = R * 2, pitchBarX = cx + R + 6;
  lv_draw_rect_dsc_t frameDsc; lv_draw_rect_dsc_init(&frameDsc);
  frameDsc.bg_opa = LV_OPA_TRANSP;
  frameDsc.border_width = 1; frameDsc.border_color = lv_color_white(); frameDsc.border_opa = 160;
  lv_canvas_draw_rect(g_scopeCanvas, pitchBarX, cy - pitchBarH/2, 7, pitchBarH, &frameDsc);
  int pitchClamp = (int)constrain(g_orient.pitch, -45.0f, 45.0f);
  int pitchPx = cy - (pitchClamp * (pitchBarH/2 - 2)) / 45;
  lv_draw_rect_dsc_t indDsc; lv_draw_rect_dsc_init(&indDsc);
  indDsc.bg_color = lv_color_hex(0x0080FF); indDsc.bg_opa = LV_OPA_COVER; indDsc.border_width = 0;
  lv_canvas_draw_rect(g_scopeCanvas, pitchBarX + 1, pitchPx - 2, 5, 4, &indDsc);

  // Roll-Balken unter dem Ring
  const int rollBarW = R * 2, rollBarY = cy + R + 6;
  lv_canvas_draw_rect(g_scopeCanvas, cx - rollBarW/2, rollBarY, rollBarW, 7, &frameDsc);
  int rollClamp = (int)constrain(g_orient.roll, -45.0f, 45.0f);
  int rollPx = cx + (rollClamp * (rollBarW/2 - 2)) / 45;
  lv_canvas_draw_rect(g_scopeCanvas, rollPx - 2, rollBarY + 1, 4, 5, &indDsc);

  // Label
  lv_draw_label_dsc_t labelDsc; lv_draw_label_dsc_init(&labelDsc);
  labelDsc.color = lv_color_white(); labelDsc.font = &lv_font_montserrat_14; labelDsc.opa = 180;
  lv_canvas_draw_text(g_scopeCanvas, cx - 14, rollBarY + 10, 50, &labelDsc, "IMU");
}

void updateUI() {
  static uint32_t lastUpdate = 0;
  if (millis() - lastUpdate < 250) return; // 4x/Sekunde reicht für Statusanzeige
  lastUpdate = millis();

  // --- WiFi-LED: nur der reine Link-Status (verbunden ja/nein) ---
  lv_color_t wifiColor = lv_palette_main(LV_PALETTE_RED);
  bool wifiOn = false;
  switch (g_linkState) {
    case LinkState::WIFI_DISCONNECTED:
      wifiColor = lv_palette_main(LV_PALETTE_RED);
      wifiOn = false;
      break;
    case LinkState::WIFI_CONNECTING:
      wifiColor = lv_palette_main(LV_PALETTE_ORANGE);
      wifiOn = true;
      break;
    case LinkState::WIFI_CONNECTED_NO_DATA:
    case LinkState::WIFI_CONNECTED_RECEIVING:
      wifiColor = lv_palette_main(LV_PALETTE_GREEN);
      wifiOn = true;
      break;
  }
  lv_led_set_color(g_ledConnection, wifiColor);
  if (wifiOn) lv_led_on(g_ledConnection); else lv_led_off(g_ledConnection);

  // --- Warnbanner: nur bei echtem Verbindungsabbruch während des Betriebs -
  // beim allerersten Boot übernimmt das der Bootscreen, danach hier.
  bool linkDown = (g_linkState == LinkState::WIFI_DISCONNECTED ||
                    g_linkState == LinkState::WIFI_CONNECTING);
  if (g_wifiWarning) {
    if (linkDown) lv_obj_clear_flag(g_wifiWarning, LV_OBJ_FLAG_HIDDEN);
    else          lv_obj_add_flag(g_wifiWarning, LV_OBJ_FLAG_HIDDEN);
  }

  // --- Signalstärke oben rechts ---
  if (g_labelWifiSignal) {
    char sigBuf[24];
    if (wifiOn) snprintf(sigBuf, sizeof(sigBuf), LV_SYMBOL_WIFI " %d dBm", (int)WiFi.RSSI());
    else        snprintf(sigBuf, sizeof(sigBuf), LV_SYMBOL_WIFI " --");
    lv_label_set_text(g_labelWifiSignal, sigBuf);
  }

  // --- LiDAR/Radar: JEWEILS EIGENE LED, unabhängig vom WiFi-Link ---
  // (das war der gemeldete Bug: "Verbunden" blieb grün, obwohl das Radar
  // aus war - jetzt hat Radar seine eigene, ehrliche Anzeige)
  bool lidarStale = (millis() - g_lastLidarPacketMs) > DATA_TIMEOUT_MS;
  bool radarStale = (millis() - g_lastRadarPacketMs) > DATA_TIMEOUT_MS;

  lv_led_set_color(g_ledLidar, lv_palette_main(LV_PALETTE_GREEN));
  if (!lidarStale) lv_led_on(g_ledLidar); else lv_led_off(g_ledLidar);

  lv_led_set_color(g_ledRadar, lv_palette_main(LV_PALETTE_GREEN));
  if (!radarStale) lv_led_on(g_ledRadar); else lv_led_off(g_ledRadar);

  // Aktuell "frische" Punkte/Ziele zählen (kompakte Zahl statt langem Text)
  uint32_t now = millis();
  int freshLidarPoints = 0;
  for (int b = 0; b < LIDAR_NUM_BUCKETS; b++) {
    if (g_lidarBuckets[b].lastSeenMs != 0 &&
        (now - g_lidarBuckets[b].lastSeenMs) <= LIDAR_POINT_MAX_AGE_MS) {
      freshLidarPoints++;
    }
  }
  int heldRadarTargets = 0;
  for (uint8_t i = 0; i < MAX_RADAR_TARGETS; i++) {
    if (g_radarSlots[i].everSeen && (now - g_radarSlots[i].lastSeenMs) <= RADAR_HOLD_MS) {
      heldRadarTargets++;
    }
  }

  char buf[24];
  snprintf(buf, sizeof(buf), "LiDAR %d", freshLidarPoints);
  lv_label_set_text(g_labelLidar, buf);

  snprintf(buf, sizeof(buf), "Radar %d", heldRadarTargets);
  lv_label_set_text(g_labelRadar, buf);

  // Batterie-Status vom STC8-Hilfscontroller lesen (alle 5s reicht)
  static uint32_t lastBatRead = 0;
  if (g_labelBat && millis() - lastBatRead > 5000) {
    lastBatRead = millis();
    Battery_info_t batInfo = {};
    if (stc8_battery_info_get(&batInfo) == ESP_OK) {
      const char *icon = LV_SYMBOL_BATTERY_FULL;
      if      (batInfo.bat_level < 20) icon = LV_SYMBOL_BATTERY_EMPTY;
      else if (batInfo.bat_level < 40) icon = LV_SYMBOL_BATTERY_1;
      else if (batInfo.bat_level < 60) icon = LV_SYMBOL_BATTERY_2;
      else if (batInfo.bat_level < 80) icon = LV_SYMBOL_BATTERY_3;
      snprintf(buf, sizeof(buf), "%s %d%%", icon, (int)batInfo.bat_level);
      lv_label_set_text(g_labelBat, buf);
    }
  }

}

// ---------------------------------------------------------------------
// WiFi: nicht-blockierender Auto-Connect / Auto-Reconnect
// ---------------------------------------------------------------------
void startWifiConnection() {
  Serial.printf("[WiFi] Verbinde mit \"%s\" (frei Heap: %u) ...\n", WIFI_SSID, (unsigned)ESP.getFreeHeap());
  Serial.flush();
  // WiFi.mode() nur anfassen, wenn wir nicht schon in STA sind - jeder
  // Moduswechsel lässt den Hosted-WiFi-Treiber (SDIO zum C6) seinen
  // internen Speicherpool neu aufbauen, und genau das ist abgestürzt.
  if (WiFi.getMode() != WIFI_STA) {
    WiFi.mode(WIFI_STA);
  }
  Serial.println("[WiFi] mode(STA) ok");
  Serial.flush();
  WiFi.setSleep(false); // auch hier schon, deckt die Connecting-Phase mit ab
  WiFi.config(LOCAL_IP, GATEWAY_IP, SUBNET);
  Serial.println("[WiFi] config() ok");
  Serial.flush();
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.println("[WiFi] begin() ok");
  Serial.flush();
  g_linkState = LinkState::WIFI_CONNECTING;
  g_lastWifiAttemptMs = millis();
}

void handleWifiConnection() {
  wl_status_t status = WiFi.status();

  switch (g_linkState) {
    case LinkState::WIFI_DISCONNECTED:
      if (millis() - g_lastWifiAttemptMs >= WIFI_RETRY_INTERVAL_MS) {
        startWifiConnection();
      }
      break;

    case LinkState::WIFI_CONNECTING:
      if (status == WL_CONNECTED) {
        Serial.printf("[WiFi] Verbunden. IP: %s  RSSI: %d dBm\n",
                      WiFi.localIP().toString().c_str(), WiFi.RSSI());
        Serial.flush();
        // WiFi-Sparmodus (Modem-Sleep) abschalten: der Sender-Log zeigte
        // "Clients: 0", obwohl der P4 lokal "verbunden" meldete - klassisches
        // Symptom, wenn das STA-Funkmodul ohne Dauer-Traffic in einen Sleep-
        // Modus geht, der die Assoziation beim AP faktisch beendet, ohne dass
        // WiFi.status() hier das mitbekommt.
        WiFi.setSleep(false);
        Serial.println("[WiFi] setSleep(false) ok"); Serial.flush();
        // Erst stop(), dann begin() - sonst wird bei einem Reconnect (Sender
        // war kurz aus) auf einen Socket rebound, der intern noch als offen
        // gilt. Das hat den Absturz beim Wiederverbinden verursacht.
        g_lidarUdp.stop();
        Serial.println("[WiFi] lidarUdp.stop() ok"); Serial.flush();
        g_radarUdp.stop();
        Serial.println("[WiFi] radarUdp.stop() ok"); Serial.flush();
        g_imuUdp.stop();
        Serial.println("[WiFi] imuUdp.stop() ok"); Serial.flush();
        g_lidarUdp.begin(LIDAR_UDP_PORT);
        Serial.println("[WiFi] lidarUdp.begin() ok"); Serial.flush();
        g_radarUdp.begin(RADAR_UDP_PORT);
        Serial.println("[WiFi] radarUdp.begin() ok"); Serial.flush();
        g_imuUdp.begin(IMU_UDP_PORT);
        Serial.println("[WiFi] imuUdp.begin() ok"); Serial.flush();
        g_imuUdpReady = true;
        g_linkState = LinkState::WIFI_CONNECTED_NO_DATA;
        g_connectedAtMs = millis();
      } else if (millis() - g_lastWifiAttemptMs >= WIFI_RETRY_INTERVAL_MS) {
        Serial.println("[WiFi] Verbindungsversuch fehlgeschlagen, neuer Versuch ...");
        startWifiConnection();
      }
      break;

    case LinkState::WIFI_CONNECTED_NO_DATA:
    case LinkState::WIFI_CONNECTED_RECEIVING: {
      if (status != WL_CONNECTED) {
        // Entprellt: ein einzelner "nicht verbunden"-Status reicht nicht -
        // Log zeigte, dass status kurz nach dem Connect für einen einzigen
        // Loop-Durchlauf kippen kann (Hosted-WiFi-Statusmeldung noch nicht
        // eingependelt, oder eine sehr kurze echte Funkaussetzung). Erst wenn
        // das WIFI_LOSS_DEBOUNCE_MS lang durchgehend so bleibt, ist es ein
        // echter Verbindungsverlust.
        if (g_wifiLossDetectedMs == 0) {
          g_wifiLossDetectedMs = millis();
        } else if (millis() - g_wifiLossDetectedMs > WIFI_LOSS_DEBOUNCE_MS) {
          Serial.println("[WiFi] Verbindung verloren, versuche erneut zu verbinden ...");
          g_lidarUdp.stop();
          g_radarUdp.stop();
          g_imuUdp.stop();
          g_imuUdpReady = false;
          g_linkState = LinkState::WIFI_DISCONNECTED;
          g_lastWifiAttemptMs = millis();
          g_wifiLossDetectedMs = 0;
        }
        break;
      }
      g_wifiLossDetectedMs = 0; // Status wieder ok - Blip vorbei, kein Reconnect nötig
      // Daten-Watchdog: WiFi.status() meldet manchmal weiter "verbunden",
      // obwohl der Sender längst weg ist (z.B. Stromausfall am XIAO). Wenn
      // seit dem letzten Paket (bzw. seit dem Verbindungsaufbau, falls noch
      // gar nie eins kam) zu lange nichts ankam, erzwingen wir einen echten
      // Reconnect statt endlos in "verbunden, keine Daten" zu verharren.
      uint32_t lastDataMs = max(g_lastLidarPacketMs, g_lastRadarPacketMs);
      uint32_t referenceMs = (lastDataMs > 0) ? lastDataMs : g_connectedAtMs;
      if (millis() - referenceMs > NO_DATA_WATCHDOG_MS) {
        g_reconnectFailStreak++;
        Serial.printf("[WiFi] Watchdog: zu lange keine Daten trotz \"verbunden\" - erzwinge Reconnect (Fehlversuch %u)\n",
                      g_reconnectFailStreak);
        Serial.flush();

        // Nach mehreren Reconnects in Folge, die nie zu echten Daten führen,
        // scheint der Hosted-WiFi-Treiber in einem Zustand festzustecken, aus
        // dem ein Soft-Reconnect (disconnect/begin) ihn nicht mehr rausholt -
        // ein kompletter Kaltstart verbindet aber jedes Mal zuverlässig neu
        // (das haben wir getestet), also eskalieren wir dorthin statt endlos
        // erfolglos weiterzuversuchen.
        // War 3 - aber jeder bisherige Test zeigt: der Soft-Reconnect schafft
        // es nie von selbst zurück zu echten Daten, wenn der Sender während
        // des Betriebs neu gestartet wurde. Also nicht mehr abwarten, ob's
        // beim zweiten/dritten Versuch klappt, sondern gleich beim ersten
        // Fehlschlag neu starten - kommt insgesamt schneller wieder ins Bild.
        const uint8_t RECONNECT_FAIL_LIMIT = 1;
        if (g_reconnectFailStreak >= RECONNECT_FAIL_LIMIT) {
          Serial.println("[WiFi] Zu viele erfolglose Reconnects - starte das Board neu.");
          Serial.flush();
          delay(200);
          ESP.restart();
        }

        g_lidarUdp.stop();
        g_radarUdp.stop();
        g_imuUdp.stop();
        g_imuUdpReady = false;
        // WICHTIG: disconnect(false) statt disconnect(true) - "true" schaltet
        // das Funkmodul komplett ab. Bei Hosted-WiFi (SDIO zum C6-Modul) zwingt
        // das den Treiber, seinen internen Speicherpool beim nächsten Connect
        // neu aufzubauen ("sdio_mempool_create") - genau das ist mit
        // "mempool create failed: no mem" abgestürzt. Ohne Radio-Abschaltung
        // bleibt die Hosted-Verbindung bestehen, WiFi.begin() reconnected dann
        // nur neu zum AP, ohne den SDIO-Speicherpool anzufassen.
        WiFi.disconnect(false);
        g_linkState = LinkState::WIFI_DISCONNECTED;
        g_lastWifiAttemptMs = millis();
      }
      break;
    }
  }
}

// ---------------------------------------------------------------------
// UDP: LiDAR-Paket parsen
// Format: point_count (uint8) + N * (int16 angle_centideg LE,
//                                     uint16 distance_mm LE, uint8 intensity)
// ---------------------------------------------------------------------
void handleLidarPacket() {
  int packetSize = g_lidarUdp.parsePacket();
  if (packetSize <= 0) return;

  static uint8_t buf[1 + MAX_LIDAR_POINTS_PER_PACKET * 5];
  int len = g_lidarUdp.read(buf, sizeof(buf));
  if (len < 1) return;

  uint8_t count = buf[0];
  int expectedLen = 1 + count * 5;
  if (len < expectedLen) return;

  uint32_t now = millis();
  int idx = 1;

  // SLAM: Punkte für vollständigen 360°-Scan akkumulieren
  // Erst wenn alle Winkel-Buckets einmal aktualisiert wurden (= eine volle
  // Umdrehung des LD19 @ ~10Hz) wird slamUpdate() aufgerufen.
  // Das gibt dem Scan-Matching genug Punkte für stabile Konvergenz.
  static SlamPoint slamAccum[SLAM_MAX_PTS];
  static int       slamAccumCount = 0;
  static uint32_t  slamLastFlushMs = 0;

  if (g_slamMode && g_slamAccum) {
    float cosPitch = cosf(g_orient.pitch * (float)M_PI / 180.0f);
    float cosRoll  = cosf(g_orient.roll  * (float)M_PI / 180.0f);
    float tiltCorrection = cosPitch * cosRoll;
    if (tiltCorrection < 0.3f) tiltCorrection = 0.3f;

    for (uint8_t i = 0; i < count; i++) {
      float angleDeg = (int16_t)(buf[1 + i*5] | (buf[2 + i*5] << 8)) / 100.0f;
      uint16_t dist  = buf[3 + i*5] | (buf[4 + i*5] << 8);
      if (dist == 0 || dist > (uint16_t)g_maxRangeMm) continue;
      float distH = dist * tiltCorrection;
      float rad = (angleDeg + g_orient.yaw) * (float)M_PI / 180.0f;
      if (g_slamAccumCount < SLAM_MAX_PTS) {
        g_slamAccum[g_slamAccumCount++] = { sinf(rad) * distH, cosf(rad) * distH };
      }
    }
    uint32_t nowSlam = millis();
    if (g_slamAccumCount >= SLAM_MAX_PTS || nowSlam - g_slamLastFlushMs >= 100) {
      if (g_slamAccumCount > 30) {
        static float lastYaw = 0.0f;
        float deltaYaw = (g_orient.yaw - lastYaw) * (float)M_PI / 180.0f;
        lastYaw = g_orient.yaw;
        Pose2D prior = g_pose;
        prior.theta += deltaYaw;
        if (xSemaphoreTake(g_slamMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
          g_pose = prior;
          xSemaphoreGive(g_slamMutex);
        }
        slamUpdate(g_slamAccum, g_slamAccumCount);
      }
      g_slamAccumCount = 0;
      g_slamLastFlushMs = nowSlam;
    }
  }

  // LiDAR-Bucket-Update (immer, unabhängig vom SLAM-Modus)
  for (uint8_t i = 0; i < count; i++) {
    int16_t  angle = (int16_t)(buf[1 + i*5] | (buf[2 + i*5] << 8));
    uint16_t dist  = (uint16_t)(buf[3 + i*5] | (buf[4 + i*5] << 8));
    uint8_t  inten = buf[5 + i*5];
    if (dist == 0) continue;
    float angleDeg = angle / 100.0f;
    int bucket = ((int)roundf(angleDeg * 2.0f)) % LIDAR_NUM_BUCKETS;
    if (bucket < 0) bucket += LIDAR_NUM_BUCKETS;
    g_lidarBuckets[bucket] = { dist, inten, now };
  }

  g_lastLidarPacketMs = now;
  g_lidarPacketCounter++;
  g_linkState = LinkState::WIFI_CONNECTED_RECEIVING;
  g_reconnectFailStreak = 0; // echte Daten da - Verbindung ist wirklich ok
}

// ---------------------------------------------------------------------
// UDP: Radar-Paket parsen
// Format: target_count (uint8, 0-3) + N * (int16 x_mm, int16 y_mm,
//                                           int16 speed_mm_s, alle LE)
// ---------------------------------------------------------------------
void handleRadarPacket() {
  int packetSize = g_radarUdp.parsePacket();
  if (packetSize <= 0) return;

  static uint8_t buf[1 + MAX_RADAR_TARGETS * 6];
  int len = g_radarUdp.read(buf, sizeof(buf));
  if (len < 1) return;

  uint8_t count = buf[0];
  int expectedLen = 1 + count * 6;
  if (len < expectedLen) return;

  uint32_t now = millis();
  int idx = 1;
  for (uint8_t i = 0; i < count && i < MAX_RADAR_TARGETS; i++) {
    int16_t x     = (int16_t)(buf[idx]     | (buf[idx + 1] << 8));
    int16_t y     = (int16_t)(buf[idx + 2] | (buf[idx + 3] << 8));
    int16_t speed = (int16_t)(buf[idx + 4] | (buf[idx + 5] << 8));
    g_radarSlots[i] = { x, y, speed, now, true };
    idx += 6;
  }
  // Slots, die in diesem Paket nicht enthalten waren, bleiben unverändert -
  // die Hold-Zeit (RADAR_HOLD_MS) entscheidet beim Zeichnen/Ping, ob sie
  // noch als "aktiv" gelten (überbrückt einzelne leere Doppler-Frames).

  g_lastRadarPacketMs = now;
  g_radarPacketCounter++;
  g_linkState = LinkState::WIFI_CONNECTED_RECEIVING;
  g_reconnectFailStreak = 0; // echte Daten da - Verbindung ist wirklich ok
}

// ---------------------------------------------------------------------
// Arduino Setup / Loop
// ---------------------------------------------------------------------

void setup() {
  Serial.begin(115200);
  delay(300);

  // Watchdog deaktivieren – verhindert Neustart beim Warten auf WiFi
  // (der arduino-esp32-Core aktiviert den Task-WDT standardmäßig mit 5s Timeout,
  // was beim WiFi-Reconnect-Warten zuverlässig reißt)
  esp_task_wdt_deinit();
  Serial.println("\n=== P4 Radar/LiDAR Display ===");

  // I2C zuerst starten (GT911-Touch und der STC8H1KXX-Hilfscontroller teilen
  // sich den Bus) - Backlight bleibt dunkel, bis das erste UI steht.
  i2c_init(I2C_GPIO_SCL, I2C_GPIO_SDA);
  stc8_set_pwm_duty(STC8_PWM_LCD_BL_EN, 0);

  // Display + Touch initialisieren
  // (esp_panel_board_custom_conf.h hat TOUCH_BUS_SKIP_INIT_HOST=1 gesetzt,
  // damit die Library den I2C-Bus nicht nochmal initialisiert)
  g_board = new Board();
  g_board->init();
  g_board->begin();

  // LVGL-Porting-Layer starten (aus lvgl_v8_port.h/.cpp, siehe simple_port-Beispiel)
  // lvgl_port_init() MUSS vor dem ersten lvgl_port_lock() laufen - es legt das
  // Mutex erst an. Log zeigte "LVGL mutex is not initialized", weil hier
  // vorher zuerst gelockt und danach erst initialisiert wurde.
  lvgl_port_init(g_board->getLCD(), g_board->getTouch());
  lvgl_port_lock(-1);
  createUI();          // komplette normale Oberfläche, entsteht schon jetzt im Hintergrund
  createBootOverlay(); // deckt sie ab, bis der Rest von setup() durch ist
  lvgl_port_unlock();

  // ── Audio + Display: überlappender Übergang ──────────────────────────────
  // Backlight noch aus. Sound wird vorberechnet, dann abgespielt.
  // Während der letzten 0.5s des Sounds blendet das Display ein.
  if (!pingerInit()) {
    Serial.println("[Pinger] Audio-Init fehlgeschlagen");
    delay(150);
    stc8_set_pwm_duty(STC8_PWM_LCD_BL_EN, 100);
  } else {
    initPingBuffer(); // PSRAM-Buffer einmalig allokieren
    playBootSound();  // blockierend: berechnen + abspielen mit eingebautem Fade
  }

  // WiFi-SDIO-Pins zum onboard-C6-Modul bekanntgeben - MUSS vor jedem
  // WiFi.mode()/begin()/softAP() passieren, sonst scheitert die SDIO-Verbindung
  // (das war unser "sdio_wrapper: sdmmc_card_init failed"-Fehler von vorhin)
  setBootStatus("WLAN verbinden...");
  WiFi.setPins(WIFI_HOSTED_SDIO_PIN_CLK, WIFI_HOSTED_SDIO_PIN_CMD,
               WIFI_HOSTED_SDIO_PIN_D0, WIFI_HOSTED_SDIO_PIN_D1,
               WIFI_HOSTED_SDIO_PIN_D2, WIFI_HOSTED_SDIO_PIN_D3,
               WIFI_HOSTED_SDIO_PIN_RESET);

  startWifiConnection();

  // WiFi/UDP läuft ab jetzt in einem eigenen Task auf dem anderen CPU-Kern
  // des P4 (Arduino loop() läuft normalerweise auf Kern 1). Grund: Wenn
  // drawScope() im Hauptloop mal länger braucht, blieb bisher auch das
  // UDP-Lesen stehen -> Pakete gingen verloren (abgehackte Punktwolke) und
  // nach genug verlorenen Paketen griff sogar unser eigener Watchdog ein
  // und erzwang einen Reconnect ("WiFi bricht ab"). Mit echtem Parallelbetrieb
  // (wie es ein Betriebssystem auf der uConsole automatisch tut) passiert
  // das nicht mehr, weil das Netzwerk-Lesen nie auf die Grafik warten muss.
  xTaskCreatePinnedToCore(networkTask, "NetTask", 8192, nullptr, 2, nullptr, 0);

  // Bootscreen erst schließen, wenn WLAN wirklich verbunden ist (nicht nach
  // fester Zeit) - handleWifiConnection() läuft ab jetzt im networkTask und
  // ── Haupt-Boot-Schleife: Balken zeigt echten Verbindungsfortschritt ──────
  // 0-33%:  WiFi verbindet
  // 33-66%: LiDAR liefert Daten
  // 66-100%: Radar liefert Daten
  // 100%: sofort zum Radar/LiDAR-Bildschirm wechseln
  uint8_t dots = 0;
  uint32_t lastUpdateMs = millis();

  while (true) {
    if (g_bootSkipped) { removeBootOverlay(); return; }

    uint32_t now2 = millis();
    bool wifiUp   = (g_linkState == LinkState::WIFI_CONNECTED_NO_DATA ||
                     g_linkState == LinkState::WIFI_CONNECTED_RECEIVING);
    bool lidarOk  = (g_lastLidarPacketMs > 0 && now2 - g_lastLidarPacketMs < 2000);
    bool radarOk  = (g_lastRadarPacketMs > 0 && now2 - g_lastRadarPacketMs < 2000);

    // Balken: 0 kein WiFi, 50% WiFi verbunden, 100% Sensordaten da UND Labels aktualisiert
    int barVal = 0;
    static bool sensorsDisplayed = false;
    if (wifiUp && (lidarOk || radarOk) && sensorsDisplayed) barVal = 100;
    else if (wifiUp) barVal = 50;

    // Balken sofort beim State-Change setzen (nicht auf 200ms-Interval warten)
    static int lastBarVal = -1;
    if (barVal != lastBarVal) {
      lastBarVal = barVal;
      lvgl_port_lock(-1);
      if (g_bootBar) lv_bar_set_value(g_bootBar, barVal, LV_ANIM_OFF);
      lvgl_port_unlock();
    }

    if (now2 - lastUpdateMs >= 200) {
      lastUpdateMs = now2;
      dots = (dots + 1) % 4;

      lvgl_port_lock(-1);

      // Balken bereits oben aktualisiert

      // WiFi-Status
      if (g_bootLblWifi) {
        char wbuf[52];
        if (!wifiUp) {
          switch (g_linkState) {
            case LinkState::WIFI_DISCONNECTED:
              snprintf(wbuf, sizeof(wbuf), "> WIFI ............. [OFFLINE]");
              break;
            case LinkState::WIFI_CONNECTING:
              snprintf(wbuf, sizeof(wbuf), "> WIFI ............. [SCAN%.*s]", dots, "....");
              break;
            default:
              snprintf(wbuf, sizeof(wbuf), "> WIFI ............. [OK]");
              break;
          }
        } else {
          snprintf(wbuf, sizeof(wbuf), "> WIFI  RSSI: %d dBm", (int)WiFi.RSSI());
        }
        lv_label_set_text(g_bootLblWifi, wbuf);
        lv_obj_set_style_text_color(g_bootLblWifi,
          wifiUp ? scopeGreen(220) : lv_color_hex(0xFF3300), 0);
      }

      // LiDAR-Status
      if (g_bootLblLidar) {
        char lbuf[48];
        snprintf(lbuf, sizeof(lbuf), "> LIDAR ............ [%s]",
                 lidarOk ? "OK" : "WAITING");
        lv_label_set_text(g_bootLblLidar, lbuf);
        lv_obj_set_style_text_color(g_bootLblLidar,
          lidarOk ? scopeGreen(220) : scopeGreen(100), 0);
      }

      // Radar-Status
      if (g_bootLblRadar) {
        char rbuf[48];
        snprintf(rbuf, sizeof(rbuf), "> RADAR ............ [%s]",
                 radarOk ? "OK" : "WAITING");
        lv_label_set_text(g_bootLblRadar, rbuf);
        lv_obj_set_style_text_color(g_bootLblRadar,
          radarOk ? scopeGreen(220) : scopeGreen(100), 0);
      }

      // Sensoren wurden mindestens einmal mit OK-Status angezeigt
      if (lidarOk || radarOk) sensorsDisplayed = true;

      // IMU-Status
      if (g_bootLblGyro) {
        bool imuOk = (g_imuUdpReady && (g_orient.yaw != 0.0f ||
                      g_orient.pitch != 0.0f || g_orient.roll != 0.0f));
        char gb[52];
        if (imuOk)
          snprintf(gb, sizeof(gb), "> IMU  Y:%+.0f P:%+.0f R:%+.0f",
                   g_orient.yaw, g_orient.pitch, g_orient.roll);
        else
          snprintf(gb, sizeof(gb), "> IMU .............. [WAITING]");
        lv_label_set_text(g_bootLblGyro, gb);
        lv_obj_set_style_text_color(g_bootLblGyro,
          imuOk ? scopeGreen(220) : scopeGreen(100), 0);
      }

      lvgl_port_unlock();
    }

    // Sensordaten da → 1s warten → switch
    if (barVal >= 100) {
      delay(1000);
      break;
    }

    delay(20);
  }

  if (!g_bootSkipped) removeBootOverlay();
}

// ---------------------------------------------------------------------
// Netzwerk-Task (läuft auf Core 0, komplett getrennt vom Rendering)
// Auch Touch-Gesten laufen hier - damit blockiert drawScope() auf Core 1
// die Gesten-Erkennung nicht mehr (das war die Ursache für ruckeliges Touch).
// ---------------------------------------------------------------------
void networkTask(void *pvParameters) {
  for (;;) {
    handleWifiConnection();

    if (g_linkState == LinkState::WIFI_CONNECTED_NO_DATA ||
        g_linkState == LinkState::WIFI_CONNECTED_RECEIVING) {
      for (int i = 0; i < 8; i++) handleLidarPacket();
      for (int i = 0; i < 4; i++) handleRadarPacket();
      if (g_imuUdpReady) handleImuPacket();
    }

    vTaskDelay(pdMS_TO_TICKS(2));
  }
}

void loop() {
  lvgl_port_lock(-1);
  updateUI();
  if (g_slamMode) drawSlamMap();
  else            drawScope();
  lvgl_port_unlock();

  updateSonarPing();

  delay(5);
}
