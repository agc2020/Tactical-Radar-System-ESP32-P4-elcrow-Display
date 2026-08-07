/*
 * esp_panel_board_custom_conf.h
 * ------------------------------
 * Custom-Board-Konfiguration für ESP32_Display_Panel, ausgefüllt für das
 * Elecrow CrowPanel Advance ESP32-P4 5" (800x480, ST7262 RGB-Panel, GT911-Touch).
 *
 * Quelle der Pin-/Timing-Werte: offizielles Elecrow-GitHub-Repo
 * "Elecrow-RD/-CrowPanel-Advanced-5inch-ESP32-P4-HMI-AI-Display-800x480-IPS-Touch-Screen"
 * (Pin-Definitionen im README) + Elecrow-Wiki (LCD-Treiber-IC ST7262).
 *
 * WICHTIGER HINWEIS: In der Doku von ESP32_Display_Panel steht der RGB-Bustyp
 * offiziell als "(ESP32-S3 only)" und MIPI-DSI als "(ESP32-P4 only)" markiert.
 * Der ESP32-P4-Chip selbst unterstützt RGB-Panels laut Espressif/Elecrow
 * (siehe deren eigene RGB_PIN_NUM_*-Makros), aber ob genau DIESE Library-Version
 * den RGB-Bus auf dem P4 unterstützt, konnte ich nicht zu 100% verifizieren,
 * ohne selbst zu kompilieren. Falls der Compiler beim RGB-Bus auf P4 meckert:
 * bitte den Fehlertext schicken, dann passen wir das gezielt an (z. B. Fallback
 * auf eine reine ESP-IDF/esp_lcd-RGB-Ansteuerung ohne diese Library).
 *
 * Datei ersetzt die gleichnamige Datei aus der ESP32_Display_Panel-Bibliothek
 * bzw. wird ins Arduino-Projektverzeichnis kopiert (siehe SETUP.md).
 *
 * ÄNDERUNG: LCD_MIRROR_X/Y und TOUCH_MIRROR_X/Y auf 1 gesetzt -> 180° Rotation
 */

#pragma once

// *INDENT-OFF*

#define ESP_PANEL_BOARD_DEFAULT_USE_CUSTOM (1)

#if ESP_PANEL_BOARD_DEFAULT_USE_CUSTOM

////////////////////////////////////////////////////////////////////////////
// Allgemeine Parameter
////////////////////////////////////////////////////////////////////////////
#define ESP_PANEL_BOARD_NAME                "Elecrow:CrowPanel_Advance_P4_5inch"

#define ESP_PANEL_BOARD_WIDTH                (800)
#define ESP_PANEL_BOARD_HEIGHT               (480)

////////////////////////////////////////////////////////////////////////////
// LCD-Panel
////////////////////////////////////////////////////////////////////////////
#define ESP_PANEL_BOARD_USE_LCD              (1)

#if ESP_PANEL_BOARD_USE_LCD

#define ESP_PANEL_BOARD_LCD_CONTROLLER       ST7262

#define ESP_PANEL_BOARD_LCD_BUS_TYPE         (ESP_PANEL_BUS_TYPE_RGB)

#if ESP_PANEL_BOARD_LCD_BUS_TYPE == ESP_PANEL_BUS_TYPE_RGB

// Elecrow-Board nutzt reines RGB-Interface (kein 3-wire-SPI-Steuerpanel)
#define ESP_PANEL_BOARD_LCD_RGB_USE_CONTROL_PANEL   (0)

/* Timing, berechnet/übernommen aus Elecrows eigener Formel:
 * Refresh Rate = 18000000/(1+40+20+800)/(1+10+5+480) = 42Hz
 * PCLK = 18 MHz
 */
#define ESP_PANEL_BOARD_LCD_RGB_CLK_HZ        (18 * 1000 * 1000)
#define ESP_PANEL_BOARD_LCD_RGB_HPW           (4)
#define ESP_PANEL_BOARD_LCD_RGB_HBP           (8)
#define ESP_PANEL_BOARD_LCD_RGB_HFP           (8)
#define ESP_PANEL_BOARD_LCD_RGB_VPW           (4)
#define ESP_PANEL_BOARD_LCD_RGB_VBP           (16)
#define ESP_PANEL_BOARD_LCD_RGB_VFP           (16)
#define ESP_PANEL_BOARD_LCD_RGB_PCLK_ACTIVE_NEG (0)

#define ESP_PANEL_BOARD_LCD_RGB_DATA_WIDTH    (16)
#define ESP_PANEL_BOARD_LCD_RGB_PIXEL_BITS    (ESP_PANEL_LCD_COLOR_BITS_RGB565)

#define ESP_PANEL_BOARD_LCD_RGB_BOUNCE_BUF_SIZE (ESP_PANEL_BOARD_WIDTH * 10)

#define ESP_PANEL_BOARD_LCD_RGB_IO_HSYNC      (40)
#define ESP_PANEL_BOARD_LCD_RGB_IO_VSYNC      (41)
#define ESP_PANEL_BOARD_LCD_RGB_IO_DE         (2)
#define ESP_PANEL_BOARD_LCD_RGB_IO_PCLK       (3)
#define ESP_PANEL_BOARD_LCD_RGB_IO_DISP       (-1)

// B0-4
#define ESP_PANEL_BOARD_LCD_RGB_IO_DATA0      (8)
#define ESP_PANEL_BOARD_LCD_RGB_IO_DATA1      (7)
#define ESP_PANEL_BOARD_LCD_RGB_IO_DATA2      (6)
#define ESP_PANEL_BOARD_LCD_RGB_IO_DATA3      (5)
#define ESP_PANEL_BOARD_LCD_RGB_IO_DATA4      (4)
// G0-5
#define ESP_PANEL_BOARD_LCD_RGB_IO_DATA5      (14)
#define ESP_PANEL_BOARD_LCD_RGB_IO_DATA6      (13)
#define ESP_PANEL_BOARD_LCD_RGB_IO_DATA7      (12)
#define ESP_PANEL_BOARD_LCD_RGB_IO_DATA8      (11)
#define ESP_PANEL_BOARD_LCD_RGB_IO_DATA9      (10)
#define ESP_PANEL_BOARD_LCD_RGB_IO_DATA10     (9)
// R0-4
#define ESP_PANEL_BOARD_LCD_RGB_IO_DATA11     (19)
#define ESP_PANEL_BOARD_LCD_RGB_IO_DATA12     (18)
#define ESP_PANEL_BOARD_LCD_RGB_IO_DATA13     (17)
#define ESP_PANEL_BOARD_LCD_RGB_IO_DATA14     (16)
#define ESP_PANEL_BOARD_LCD_RGB_IO_DATA15     (15)

#endif // ESP_PANEL_BOARD_LCD_BUS_TYPE == ESP_PANEL_BUS_TYPE_RGB

#define ESP_PANEL_BOARD_LCD_COLOR_BITS        (ESP_PANEL_LCD_COLOR_BITS_RGB565)
#define ESP_PANEL_BOARD_LCD_COLOR_BGR_ORDER   (0)
#define ESP_PANEL_BOARD_LCD_COLOR_INEVRT_BIT  (0)

#define ESP_PANEL_BOARD_LCD_SWAP_XY           (0)
#define ESP_PANEL_BOARD_LCD_MIRROR_X          (1)   // 180° Rotation
#define ESP_PANEL_BOARD_LCD_MIRROR_Y          (1)   // 180° Rotation
#define ESP_PANEL_BOARD_LCD_GAP_X             (0)
#define ESP_PANEL_BOARD_LCD_GAP_Y             (0)

// Kein separater Reset-Pin für das LCD dokumentiert
#define ESP_PANEL_BOARD_LCD_RST_IO            (-1)
#define ESP_PANEL_BOARD_LCD_RST_LEVEL         (0)

#endif // ESP_PANEL_BOARD_USE_LCD

////////////////////////////////////////////////////////////////////////////
// Touch-Panel (GT911, I2C1 laut Elecrow-Pinbelegung)
////////////////////////////////////////////////////////////////////////////
#define ESP_PANEL_BOARD_USE_TOUCH             (1)

#if ESP_PANEL_BOARD_USE_TOUCH

#define ESP_PANEL_BOARD_TOUCH_CONTROLLER      GT911
#define ESP_PANEL_BOARD_TOUCH_BUS_TYPE        (ESP_PANEL_BUS_TYPE_I2C)

#if ESP_PANEL_BOARD_TOUCH_BUS_TYPE == ESP_PANEL_BUS_TYPE_I2C

#define ESP_PANEL_BOARD_TOUCH_I2C_HOST_ID          (0)
#define ESP_PANEL_BOARD_TOUCH_BUS_SKIP_INIT_HOST   (1)

#if !ESP_PANEL_BOARD_TOUCH_BUS_SKIP_INIT_HOST
#define ESP_PANEL_BOARD_TOUCH_I2C_CLK_HZ      (400 * 1000)
#define ESP_PANEL_BOARD_TOUCH_I2C_SCL_PULLUP  (1)
#define ESP_PANEL_BOARD_TOUCH_I2C_SDA_PULLUP  (1)
#define ESP_PANEL_BOARD_TOUCH_I2C_IO_SCL      (46)
#define ESP_PANEL_BOARD_TOUCH_I2C_IO_SDA      (45)
#endif // !ESP_PANEL_BOARD_TOUCH_BUS_SKIP_INIT_HOST

#define ESP_PANEL_BOARD_TOUCH_I2C_ADDRESS     (0)

#endif // ESP_PANEL_BOARD_TOUCH_BUS_TYPE == ESP_PANEL_BUS_TYPE_I2C

#define ESP_PANEL_BOARD_TOUCH_SWAP_XY         (0)
#define ESP_PANEL_BOARD_TOUCH_MIRROR_X        (1)   // 180° Rotation
#define ESP_PANEL_BOARD_TOUCH_MIRROR_Y        (1)   // 180° Rotation

#define ESP_PANEL_BOARD_TOUCH_RST_IO          (36)
#define ESP_PANEL_BOARD_TOUCH_RST_LEVEL       (0)
#define ESP_PANEL_BOARD_TOUCH_INT_IO          (42)
#define ESP_PANEL_BOARD_TOUCH_INT_LEVEL       (0)

#endif // ESP_PANEL_BOARD_USE_TOUCH

////////////////////////////////////////////////////////////////////////////
// Backlight
////////////////////////////////////////////////////////////////////////////
#define ESP_PANEL_BOARD_USE_BACKLIGHT         (0)

////////////////////////////////////////////////////////////////////////////
// IO-Expander (nicht benötigt für dieses Board)
////////////////////////////////////////////////////////////////////////////
#define ESP_PANEL_BOARD_USE_EXPANDER          (0)

////////////////////////////////////////////////////////////////////////////
// Pflicht-Versionsangabe (nicht verändern, muss zur installierten
// ESP32_Display_Panel-Version passen)
////////////////////////////////////////////////////////////////////////////
#define ESP_PANEL_BOARD_CUSTOM_FILE_VERSION_MAJOR 1
#define ESP_PANEL_BOARD_CUSTOM_FILE_VERSION_MINOR 2
#define ESP_PANEL_BOARD_CUSTOM_FILE_VERSION_PATCH 0

#endif // ESP_PANEL_BOARD_DEFAULT_USE_CUSTOM
// *INDENT-ON*
