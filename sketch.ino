#include <Arduino.h>
#include <WiFi.h>
#include <HTTPClient.h>
#include <math.h>
#include "esp_camera.h"
#include "img_converters.h"

// ================= SETTINGS =================
#define ENABLE_WIFI_SYNC      1

const char* WIFI_SSID    = "Wokwi-GUEST";
const char* WIFI_PASS    = "";
const char* STATUS_TOPIC = "smart_room_101_demo";
const char* CMD_TOPIC    = "smart_room_101_demo_cmd";
const char* STATUS_URL   = "http://ntfy.sh/smart_room_101_demo";

// Hackathon demo scale: 1 real sec = 1 simulated min (1 slot = 15 s = 15 min)
// Production values: set to 900, 900, 900
const uint32_t SLOT_DURATION_SEC      = 15;   // Booking slot duration: 15 s (15 min in production)
const uint16_t NO_SHOW_TIMEOUT_SEC    = 15;   // No-show auto-cancel timeout: 15 s
const uint16_t AWAY_GRACE_TIMEOUT_SEC = 20;   // Away grace hold timeout after exit: 20 s
bool timeSynced = false;

const uint8_t  MAX_BOOKINGS           = 6;
const float    DOOR_THRESHOLD_CM      = 80.0f;
const uint32_t CROSSING_TIMEOUT_MS    = 6000;

// Camera vision algorithm parameters (32x24 grid = 768 cells of 10x10 px)
const int   GRID_W            = 32;
const int   GRID_H            = 24;
const int   GRID_SIZE         = GRID_W * GRID_H;
const float COLOR_DIFF_THRESH = 18.0f;
const float EDGE_DIFF_THRESH  = 9.0f;
const int   MIN_BLOB_CELLS    = 5;

// ================= XIAO ESP32-S3 PINS =================
const int PIN_LED_RED      = 1;   // D0 (Red LED)
const int PIN_LED_GREEN    = 2;   // D1 (Green LED)
const int PIN_OUTER_TRIG   = 3;   // D2 (HC-SR04 #1 Outer TRIG)
const int PIN_OUTER_ECHO   = 4;   // D3 (HC-SR04 #1 Outer ECHO)
const int PIN_INNER_TRIG   = 5;   // D4 (HC-SR04 #2 Inner TRIG)
const int PIN_INNER_ECHO   = 6;   // D5 (HC-SR04 #2 Inner ECHO)
const int PIN_BTN_CAL      = 8;   // D9 (Empty desk calibration button -> GND)
const int PIN_BTN_BOX      = 9;   // D10 (Lost & Found box trigger button -> GND)
const int PIN_BOARD_LED    = 21;  // Onboard status LED (Active LOW)

// ================= XIAO ESP32-S3 SENSE CAMERA PINS =================
#define PWDN_GPIO_NUM     -1
#define RESET_GPIO_NUM    -1
#define XCLK_GPIO_NUM     10
#define SIOD_GPIO_NUM     40
#define SIOC_GPIO_NUM     39
#define Y9_GPIO_NUM       48
#define Y8_GPIO_NUM       11
#define Y7_GPIO_NUM       12
#define Y6_GPIO_NUM       14
#define Y5_GPIO_NUM       16
#define Y4_GPIO_NUM       18
#define Y3_GPIO_NUM       17
#define Y2_GPIO_NUM       15
#define VSYNC_GPIO_NUM    38
#define HREF_GPIO_NUM     47
#define PCLK_GPIO_NUM     13

// ================= STRUCTS & STATES =================
enum RoomState {
  ROOM_FREE = 0,
  ROOM_RESERVED,
  ROOM_OCCUPIED,
  ROOM_AWAY,
  ROOM_LOST_ITEM
};

enum DoorState {
  DOOR_IDLE = 0,
  DOOR_OUTER_FIRST,
  DOOR_INNER_FIRST,
  DOOR_WAIT_CLEAR
};

enum SimWalkMode {
  SIM_NONE = 0,
  SIM_WALK_IN,
  SIM_WALK_OUT
};

struct CellFeat {
  float r, g, b;
  float edge;
};

struct Booking {
  String   user;
  uint32_t startSlot;
  uint32_t endSlot;
  bool     active;
  bool     checkedIn;
};

RoomState   roomState          = ROOM_FREE;
DoorState   doorState          = DOOR_IDLE;
SimWalkMode simWalk            = SIM_NONE;
uint8_t     peopleCount        = 0;
uint32_t    roomSec            = 0;     // Seconds of the day synced with local clock (0..86399)
uint16_t    noShowTimer        = 0;
uint16_t    awayTimer          = 0;
bool        itemAlertActive    = false;
uint32_t    bookingId          = 1;

// Camera buffers
bool     cameraReady           = false;
bool     hasBaseline           = false;
int      lastDiffCells         = 0;
CellFeat baselineGrid[GRID_SIZE];
CellFeat curGrid[GRID_SIZE];
uint8_t  changedMask[GRID_SIZE];
uint8_t  visitedMask[GRID_SIZE];
int16_t  bfsQueue[GRID_SIZE];

// Time-slot schedule (always sorted by startSlot)
Booking  bookings[MAX_BOOKINGS];
uint8_t  bookingCount          = 0;
String   currentOwner          = "None";
String   forgottenItemOwner    = "None";
String   lastEvent             = "System ready. Room is FREE.";

// Persistent incoming command stream from web dashboard
WiFiClient    cmdClient;
String        streamLineBuf      = "";
String        seenCmdIds[8];
uint8_t       seenCmdIdx         = 0;
unsigned long lastStreamRetry    = 0;
unsigned long lastStreamActivity = 0;
unsigned long lastWifiRetry      = 0;

unsigned long doorStateTime    = 0;
unsigned long simStartMs       = 0;
unsigned long last1sTick       = 0;
unsigned long lastBlinkTick    = 0;
unsigned long lastUsTick       = 0;
bool          blinkPhase       = false;
bool          prevOuterHit     = false;
bool          prevInnerHit     = false;

// Forward declarations
void evaluateScheduleNow();
void finalizeSessionAfterEmpty(const String& reasonPrefix);

// ================= UTILITIES =================
const char* stateToStr(RoomState st) {
  switch (st) {
    case ROOM_FREE:      return "FREE";
    case ROOM_RESERVED:  return "RESERVED";
    case ROOM_OCCUPIED:  return "OCCUPIED";
    case ROOM_AWAY:      return "AWAY";
    case ROOM_LOST_ITEM: return "LOST_ITEM";
    default:             return "FREE";
  }
}

String formatSimTime(uint32_t secOffset) {
  uint32_t s = secOffset % 86400UL;
  char buf[12];
  snprintf(buf, sizeof(buf), "%02lu:%02lu:%02lu",
           (unsigned long)(s / 3600UL),
           (unsigned long)((s % 3600UL) / 60UL),
           (unsigned long)(s % 60UL));
  return String(buf);
}

String formatSlotRange(uint32_t startSlot, uint32_t endSlot) {
  return formatSimTime(startSlot * SLOT_DURATION_SEC) + "-" +
         formatSimTime(endSlot * SLOT_DURATION_SEC);
}

String sanitizeText(String s) {
  s.trim();
  s.replace("\"", "");
  s.replace("\\", "");
  s.replace(":", "");
  s.replace("\r", "");
  s.replace("\n", "");
  if (s.length() > 22) s = s.substring(0, 22);
  return s;
}

String extractJsonStr(const String& line, const String& key) {
  int idx = line.indexOf(key);
  if (idx < 0) return "";
  int start = idx + key.length();
  int end = line.indexOf('"', start);
  if (end < 0) return "";
  return line.substring(start, end);
}

bool wasCmdSeen(const String& id) {
  if (id.length() == 0) return true;
  for (int i = 0; i < 8; i++) {
    if (seenCmdIds[i] == id) return true;
  }
  return false;
}

void markCmdSeen(const String& id) {
  if (id.length() == 0) return;
  seenCmdIds[seenCmdIdx] = id;
  seenCmdIdx = (seenCmdIdx + 1) % 8;
}

void updateLeds() {
  bool r = false, g = false;
  switch (roomState) {
    case ROOM_FREE:      g = true; break;
    case ROOM_RESERVED:  r = true; g = true; break;
    case ROOM_OCCUPIED:  r = true; break;
    case ROOM_AWAY:      r = blinkPhase; break;
    case ROOM_LOST_ITEM: g = true; r = blinkPhase; break;
  }
  digitalWrite(PIN_LED_RED,   r ? HIGH : LOW);
  digitalWrite(PIN_LED_GREEN, g ? HIGH : LOW);
  bool boardOn = (roomState == ROOM_OCCUPIED || roomState == ROOM_AWAY || roomState == ROOM_LOST_ITEM);
  digitalWrite(PIN_BOARD_LED, boardOn ? LOW : HIGH);
}

int findActiveBookingIdx() {
  for (uint8_t i = 0; i < bookingCount; i++) {
    if (bookings[i].active) return (int)i;
  }
  return -1;
}

String buildStatusJson() {
  String bJson = "[";
  for (uint8_t i = 0; i < bookingCount; i++) {
    if (i > 0) bJson += ",";
    bJson += "{\"user\":\"" + bookings[i].user + "\",";
    bJson += "\"start\":" + String(bookings[i].startSlot) + ",";
    bJson += "\"end\":" + String(bookings[i].endSlot) + ",";
    bJson += "\"range\":\"" + formatSlotRange(bookings[i].startSlot, bookings[i].endSlot) + "\",";
    bJson += "\"active\":" + String(bookings[i].active ? "true" : "false") + "}";
  }
  bJson += "]";

  int actIdx = findActiveBookingIdx();
  String curBooking = (actIdx >= 0)
    ? (bookings[actIdx].user + " (" + formatSlotRange(bookings[actIdx].startSlot, bookings[actIdx].endSlot) + ")")
    : "None";

  String json = "{";
  json += "\"room\":\"Room-101\",";
  json += "\"state\":\"" + String(stateToStr(roomState)) + "\",";
  json += "\"people\":" + String(peopleCount) + ",";
  json += "\"room_sec\":" + String(roomSec) + ",";
  json += "\"slot_sec\":" + String(SLOT_DURATION_SEC) + ",";
  json += "\"time_synced\":" + String(timeSynced ? "true" : "false") + ",";
  json += "\"clock\":\"" + formatSimTime(roomSec) + "\",";
  json += "\"no_show_timer\":" + String(noShowTimer) + ",";
  json += "\"away_timer\":" + String(awayTimer) + ",";
  json += "\"active_booking\":\"" + curBooking + "\",";
  json += "\"lost_item\":" + String(itemAlertActive ? "true" : "false") + ",";
  json += "\"cam_diff_cells\":" + String(lastDiffCells) + ",";
  json += "\"bookings\":" + bJson + ",";
  json += "\"event\":\"" + lastEvent + "\"";
  json += "}";
  return json;
}

void publishOnline(const String& title) {
  String payload = buildStatusJson();
  Serial.println("[STATUS] " + payload);

#if ENABLE_WIFI_SYNC
  if (WiFi.status() == WL_CONNECTED) {
    HTTPClient http;
    http.setTimeout(3000);
    http.begin(STATUS_URL);
    http.addHeader("Title", title);
    http.addHeader("Content-Type", "application/json");
    int code = http.POST(payload);
    if (code == 429) {
      Serial.println("[ONLINE] HTTP 429 (ntfy rate limit) - wait ~30s.");
    } else {
      Serial.printf("[ONLINE] Status HTTP %d\n", code);
    }
    http.end();
  }
#endif
}

void uploadPhotoOnline(camera_fb_t* fb, const String& title, const String& msg) {
#if ENABLE_WIFI_SYNC
  if (WiFi.status() != WL_CONNECTED || !fb || fb->len == 0) return;

  HTTPClient http;
  http.setTimeout(5000);
  http.begin(STATUS_URL);
  http.addHeader("Title", title);
  http.addHeader("Message", msg);
  http.addHeader("Filename", "forgotten_item.jpg");
  int code = http.sendRequest("PUT", fb->buf, fb->len);
  Serial.printf("[ONLINE] Photo upload (%u bytes) HTTP %d\n", (unsigned)fb->len, code);
  http.end();
#endif
}

// ================= CAMERA (RGB + EDGE GRADIENT + BFS CLUSTER) =================
bool initCamera() {
  camera_config_t config = {};
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer   = LEDC_TIMER_0;
  config.pin_d0       = Y2_GPIO_NUM;
  config.pin_d1       = Y3_GPIO_NUM;
  config.pin_d2       = Y4_GPIO_NUM;
  config.pin_d3       = Y5_GPIO_NUM;
  config.pin_d4       = Y6_GPIO_NUM;
  config.pin_d5       = Y7_GPIO_NUM;
  config.pin_d6       = Y8_GPIO_NUM;
  config.pin_d7       = Y9_GPIO_NUM;
  config.pin_xclk     = XCLK_GPIO_NUM;
  config.pin_pclk     = PCLK_GPIO_NUM;
  config.pin_vsync    = VSYNC_GPIO_NUM;
  config.pin_href     = HREF_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn     = PWDN_GPIO_NUM;
  config.pin_reset    = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_JPEG;
  config.frame_size   = FRAMESIZE_QVGA;
  config.jpeg_quality = 14;
  config.fb_count     = 1;
  config.grab_mode    = CAMERA_GRAB_LATEST;
  config.fb_location  = psramFound() ? CAMERA_FB_IN_PSRAM : CAMERA_FB_IN_DRAM;

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("[CAM] Init failed (0x%x)\n", err);
    return false;
  }
  Serial.println("[CAM] Camera initialized (QVGA JPEG).");
  return true;
}

bool computeFrameGrid(camera_fb_t* fb, CellFeat outGrid[GRID_SIZE]) {
  int w = (fb->width > 0)  ? fb->width  : 320;
  int h = (fb->height > 0) ? fb->height : 240;
  size_t rgbSize = (size_t)w * (size_t)h * 3;

  uint8_t* rgb = (uint8_t*)(psramFound() ? ps_malloc(rgbSize) : malloc(rgbSize));
  if (!rgb) return false;

  bool ok = fmt2rgb888(fb->buf, fb->len, fb->format, rgb);
  if (!ok) {
    free(rgb);
    return false;
  }

  int cellW = w / GRID_W;
  int cellH = h / GRID_H;
  float sumR = 0.0f, sumG = 0.0f, sumB = 0.0f;

  for (int gy = 0; gy < GRID_H; gy++) {
    for (int gx = 0; gx < GRID_W; gx++) {
      uint32_t accR = 0, accG = 0, accB = 0, accEdge = 0, cnt = 0;
      int y0 = gy * cellH;
      int x0 = gx * cellW;
      int y1 = (gy == GRID_H - 1) ? (h - 1) : (y0 + cellH);
      int x1 = (gx == GRID_W - 1) ? (w - 1) : (x0 + cellW);

      for (int y = y0; y < y1; y++) {
        for (int x = x0; x < x1; x++) {
          size_t idx  = ((size_t)y * w + x) * 3;
          size_t idxR = idx + 3;
          size_t idxD = idx + (size_t)w * 3;

          uint8_t r = rgb[idx];
          uint8_t g = rgb[idx + 1];
          uint8_t b = rgb[idx + 2];
          accR += r;
          accG += g;
          accB += b;

          int lum  = r + g + b;
          int lumR = rgb[idxR] + rgb[idxR + 1] + rgb[idxR + 2];
          int lumD = rgb[idxD] + rgb[idxD + 1] + rgb[idxD + 2];
          accEdge += (abs(lum - lumR) + abs(lum - lumD)) / 3;
          cnt++;
        }
      }

      CellFeat& c = outGrid[gy * GRID_W + gx];
      if (cnt > 0) {
        c.r    = (float)accR / cnt;
        c.g    = (float)accG / cnt;
        c.b    = (float)accB / cnt;
        c.edge = (float)accEdge / cnt;
      } else {
        c.r = c.g = c.b = c.edge = 0.0f;
      }
      sumR += c.r;
      sumG += c.g;
      sumB += c.b;
    }
  }
  free(rgb);

  float meanR = sumR / GRID_SIZE;
  float meanG = sumG / GRID_SIZE;
  float meanB = sumB / GRID_SIZE;
  for (int i = 0; i < GRID_SIZE; i++) {
    outGrid[i].r -= meanR;
    outGrid[i].g -= meanG;
    outGrid[i].b -= meanB;
  }
  return true;
}

camera_fb_t* grabFreshFrame() {
  if (!cameraReady) return NULL;
  for (int i = 0; i < 2; i++) {
    camera_fb_t* stale = esp_camera_fb_get();
    if (stale) esp_camera_fb_return(stale);
    delay(40);
  }
  return esp_camera_fb_get();
}

bool calibrateEmptyDesk() {
  if (!cameraReady) return false;

  memset(baselineGrid, 0, sizeof(baselineGrid));
  int validFrames = 0;

  for (int f = 0; f < 3; f++) {
    camera_fb_t* fb = grabFreshFrame();
    if (!fb) continue;
    bool ok = computeFrameGrid(fb, curGrid);
    esp_camera_fb_return(fb);
    if (ok) {
      for (int i = 0; i < GRID_SIZE; i++) {
        baselineGrid[i].r    += curGrid[i].r;
        baselineGrid[i].g    += curGrid[i].g;
        baselineGrid[i].b    += curGrid[i].b;
        baselineGrid[i].edge += curGrid[i].edge;
      }
      validFrames++;
    }
  }

  if (validFrames == 0) {
    Serial.println("[CAM] Calibration failed (no frames).");
    return false;
  }

  for (int i = 0; i < GRID_SIZE; i++) {
    baselineGrid[i].r    /= validFrames;
    baselineGrid[i].g    /= validFrames;
    baselineGrid[i].b    /= validFrames;
    baselineGrid[i].edge /= validFrames;
  }

  hasBaseline = true;
  lastDiffCells = 0;
  lastEvent = "Camera calibrated on empty desk (3-frame avg).";
  Serial.printf("[CAM] Baseline saved (%d frames).\n", validFrames);
  return true;
}

int findLargestBlob() {
  memset(visitedMask, 0, sizeof(visitedMask));
  int maxBlob = 0;
  const int dx[4] = { 1, -1, 0, 0 };
  const int dy[4] = { 0, 0, 1, -1 };

  for (int i = 0; i < GRID_SIZE; i++) {
    if (!changedMask[i] || visitedMask[i]) continue;

    int head = 0, tail = 0;
    bfsQueue[tail++] = i;
    visitedMask[i] = 1;

    while (head < tail) {
      int cur = bfsQueue[head++];
      int cx = cur % GRID_W;
      int cy = cur / GRID_W;

      for (int d = 0; d < 4; d++) {
        int nx = cx + dx[d];
        int ny = cy + dy[d];
        if (nx < 0 || nx >= GRID_W || ny < 0 || ny >= GRID_H) continue;
        int ni = ny * GRID_W + nx;
        if (changedMask[ni] && !visitedMask[ni]) {
          visitedMask[ni] = 1;
          bfsQueue[tail++] = ni;
        }
      }
    }
    if (tail > maxBlob) maxBlob = tail;
  }
  return maxBlob;
}

bool checkDeskWithCamera(const String& ownerForPhoto) {
  if (!cameraReady) return false;
  if (!hasBaseline) {
    calibrateEmptyDesk();
    return false;
  }

  camera_fb_t* fb = grabFreshFrame();
  if (!fb) return false;

  bool itemFound = false;
  if (computeFrameGrid(fb, curGrid)) {
    int totalChanged = 0;
    for (int i = 0; i < GRID_SIZE; i++) {
      float dr = fabsf(curGrid[i].r - baselineGrid[i].r);
      float dg = fabsf(curGrid[i].g - baselineGrid[i].g);
      float db = fabsf(curGrid[i].b - baselineGrid[i].b);
      float colorD = fmaxf(dr, fmaxf(dg, db));
      float edgeD  = fabsf(curGrid[i].edge - baselineGrid[i].edge);

      if (colorD > COLOR_DIFF_THRESH || edgeD > EDGE_DIFF_THRESH) {
        changedMask[i] = 1;
        totalChanged++;
      } else {
        changedMask[i] = 0;
      }
    }

    int maxBlob = findLargestBlob();
    lastDiffCells = maxBlob;
    Serial.printf("[CAM] Desk scan: total=%d, maxBlob=%d (thresh=%d)\n",
                  totalChanged, maxBlob, MIN_BLOB_CELLS);

    if (maxBlob >= MIN_BLOB_CELLS) {
      itemFound = true;
      uploadPhotoOnline(fb,
                        "Forgotten Item Snapshot",
                        "Camera detected item left by " + ownerForPhoto +
                        " (cluster: " + String(maxBlob) + " cells)");
    }
  }

  esp_camera_fb_return(fb);
  return itemFound;
}

// ================= TIME-SLOT SCHEDULING =================
void removeBookingAt(int idx) {
  if (idx < 0 || idx >= (int)bookingCount) return;
  for (int i = idx; i < (int)bookingCount - 1; i++) {
    bookings[i] = bookings[i + 1];
  }
  bookingCount--;
}

bool hasBookingOverlap(uint32_t startSlot, uint32_t endSlot) {
  for (uint8_t i = 0; i < bookingCount; i++) {
    if (startSlot < bookings[i].endSlot && bookings[i].startSlot < endSlot) {
      return true;
    }
  }
  return false;
}

uint32_t findNextFreeSlot(uint32_t minStart, uint32_t durationSlots) {
  uint32_t s = minStart;
  while (hasBookingOverlap(s, s + durationSlots)) {
    s++;
  }
  return s;
}

void insertBookingSorted(const Booking& b) {
  int pos = (int)bookingCount;
  while (pos > 0 && bookings[pos - 1].startSlot > b.startSlot) {
    bookings[pos] = bookings[pos - 1];
    pos--;
  }
  bookings[pos] = b;
  bookingCount++;
}

void cmdAddTimedBooking(String studentName, uint32_t startSlot, uint32_t endSlot) {
  if (bookingCount >= MAX_BOOKINGS) {
    lastEvent = "Schedule is full (max " + String(MAX_BOOKINGS) + ").";
    publishOnline("Schedule Full");
    return;
  }

  uint32_t curSlot = roomSec / SLOT_DURATION_SEC;
  if (endSlot <= startSlot || endSlot * SLOT_DURATION_SEC <= roomSec) {
    lastEvent = "Invalid time slot (already passed).";
    publishOnline("Booking Rejected");
    return;
  }

  if (hasBookingOverlap(startSlot, endSlot)) {
    lastEvent = "Conflict: " + formatSlotRange(startSlot, endSlot) + " is already booked!";
    publishOnline("Booking Conflict");
    return;
  }

  studentName = sanitizeText(studentName);
  if (studentName.length() == 0) {
    studentName = "Student #" + String(bookingId++);
  } else {
    bookingId++;
  }

  Booking b;
  b.user      = studentName;
  b.startSlot = startSlot;
  b.endSlot   = endSlot;
  b.active    = false;
  b.checkedIn = false;

  insertBookingSorted(b);

  lastEvent = "Booked " + b.user + " for " + formatSlotRange(b.startSlot, b.endSlot) + ".";
  Serial.println("[SCHED] " + lastEvent);

  // Activate immediately if the booked slot starts right now
  if (b.startSlot * SLOT_DURATION_SEC <= roomSec) {
    evaluateScheduleNow();
  } else {
    publishOnline("Booking Confirmed");
  }
}

void finalizeSessionAfterEmpty(const String& reasonPrefix) {
  int actIdx = findActiveBookingIdx();
  if (actIdx >= 0) {
    removeBookingAt(actIdx);
  }
  String leavingOwner = currentOwner;
  currentOwner = "None";
  noShowTimer = 0;
  awayTimer = 0;

  Serial.println("[CAM] Room empty. Scanning desk for forgotten items...");
  bool found = checkDeskWithCamera(leavingOwner);

  if (found) {
    itemAlertActive = true;
    forgottenItemOwner = leavingOwner;
    roomState = ROOM_LOST_ITEM;
    lastEvent = reasonPrefix + " ALERT: Camera detected item left by " + forgottenItemOwner + "!";
    publishOnline("Forgotten Item Alert");
  } else {
    roomState = ROOM_FREE;
    lastEvent = reasonPrefix + " Desk verified empty. Status: FREE.";
    publishOnline("Room Free");
    evaluateScheduleNow();
  }
}

void evaluateScheduleNow() {
  // 1. Check if the active booking has reached its end slot
  int actIdx = findActiveBookingIdx();
  if (actIdx >= 0) {
    uint32_t endSec = bookings[actIdx].endSlot * SLOT_DURATION_SEC;
    if (roomSec >= endSec) {
      String finishedUser = bookings[actIdx].user;
      String finishedRange = formatSlotRange(bookings[actIdx].startSlot, bookings[actIdx].endSlot);

      if (roomState == ROOM_RESERVED) {
        // Slot ended and user never arrived
        removeBookingAt(actIdx);
        noShowTimer = 0;
        roomState = ROOM_FREE;
        lastEvent = "Slot ended (no-show): " + finishedUser + " (" + finishedRange + ").";
        publishOnline("Booking Expired");
      } else if (roomState == ROOM_AWAY) {
        // User stepped out earlier and did not return before slot end -> scan for lost items
        finalizeSessionAfterEmpty("Slot " + finishedRange + " ended.");
        return;
      } else if (roomState == ROOM_OCCUPIED) {
        // People are still inside after slot end (keep camera off for privacy)
        removeBookingAt(actIdx);
        lastEvent = "Booking " + finishedRange + " (" + finishedUser + ") ended; room still occupied.";
        publishOnline("Booking Ended");
      } else {
        removeBookingAt(actIdx);
      }
    }
  }

  // 2. Remove any expired inactive bookings
  while (bookingCount > 0 && !bookings[0].active &&
         bookings[0].endSlot * SLOT_DURATION_SEC <= roomSec) {
    removeBookingAt(0);
  }

  // 3. Check if it is time to activate the next scheduled booking
  if (findActiveBookingIdx() < 0 && bookingCount > 0 && !itemAlertActive) {
    uint32_t startSec = bookings[0].startSlot * SLOT_DURATION_SEC;
    uint32_t endSec   = bookings[0].endSlot * SLOT_DURATION_SEC;

    if (roomSec >= startSec && roomSec < endSec) {
      bookings[0].active = true;
      uint32_t remainingSec = endSec - roomSec;
      String rng = formatSlotRange(bookings[0].startSlot, bookings[0].endSlot);

      if (peopleCount == 0) {
        roomState = ROOM_RESERVED;
        noShowTimer = (remainingSec < NO_SHOW_TIMEOUT_SEC) ? (uint16_t)remainingSec : NO_SHOW_TIMEOUT_SEC;
        awayTimer = 0;
        lastEvent = "Slot " + rng + " started for " + bookings[0].user +
                    ". Auto-cancel in " + String(noShowTimer) + "s.";
        publishOnline("Booking Started");
      } else {
        bookings[0].checkedIn = true;
        currentOwner = bookings[0].user;
        noShowTimer = 0;
        awayTimer = 0;
        roomState = ROOM_OCCUPIED;
        lastEvent = "Slot " + rng + " active for " + bookings[0].user + " (room occupied).";
        publishOnline("Booking Active");
      }
    }
  }
}

void setPeopleCount(uint8_t newCount, const String& source) {
  if (newCount == peopleCount) return;
  peopleCount = newCount;

  int actIdx = findActiveBookingIdx();

  if (peopleCount > 0) {
    if (roomState == ROOM_RESERVED && actIdx >= 0) {
      bookings[actIdx].checkedIn = true;
      currentOwner = bookings[actIdx].user;
      noShowTimer = 0;
      awayTimer = 0;
      roomState = ROOM_OCCUPIED;
      lastEvent = currentOwner + " arrived (" + source + ") for " +
                  formatSlotRange(bookings[actIdx].startSlot, bookings[actIdx].endSlot) + ".";
    } else if (roomState == ROOM_AWAY) {
      awayTimer = 0;
      roomState = ROOM_OCCUPIED;
      lastEvent = currentOwner + " returned (" + source + ")! Booking kept active.";
    } else {
      if (currentOwner == "None") currentOwner = "Walk-in Student";
      roomState = ROOM_OCCUPIED;
      lastEvent = "People inside: " + String(peopleCount) + " (" + source + ")";
    }
    publishOnline("Occupancy Update");
  } else {
    // Everyone left the room
    if (roomState == ROOM_OCCUPIED) {
      if (actIdx >= 0) {
        uint32_t endSec = bookings[actIdx].endSlot * SLOT_DURATION_SEC;
        if (roomSec < endSec) {
          uint32_t remainingSec = endSec - roomSec;
          roomState = ROOM_AWAY;
          awayTimer = (remainingSec < AWAY_GRACE_TIMEOUT_SEC) ? (uint16_t)remainingSec : AWAY_GRACE_TIMEOUT_SEC;
          lastEvent = currentOwner + " stepped out. Holding slot for " + String(awayTimer) + "s...";
          publishOnline("Room Temporarily Empty");
        } else {
          finalizeSessionAfterEmpty("Booking ended.");
        }
      } else {
        finalizeSessionAfterEmpty("Room vacated.");
      }
    }
  }
}

void cmdBoxDrop() {
  if (itemAlertActive) {
    itemAlertActive = false;
    String owner = (forgottenItemOwner != "None") ? forgottenItemOwner : "Previous Student";
    forgottenItemOwner = "None";

    lastEvent = "NOTIFY " + owner + ": Your forgotten item was placed in the Lost & Found box!";
    if (peopleCount == 0) {
      roomState = ROOM_FREE;
      publishOnline("Lost & Found Notification");
      evaluateScheduleNow();
    } else {
      publishOnline("Lost & Found Notification");
    }
  } else {
    lastEvent = "Lost & Found box opened (no pending forgotten item).";
    Serial.println("[INFO] " + lastEvent);
  }
}

void startSimWalk(bool entering) {
  simWalk = entering ? SIM_WALK_IN : SIM_WALK_OUT;
  simStartMs = millis();
  Serial.println(entering ? "[SIM] Virtual HC-SR04 walk IN..." : "[SIM] Virtual HC-SR04 walk OUT...");
}

// ================= LIVE WEB COMMAND STREAM =================
void executeWebCommand(String msg) {
  msg.trim();
  Serial.println("[WEB CMD] " + msg);

  if (msg.startsWith("BOOK:")) {
    // Format: BOOK:<Name>:<startSlot>:<endSlot> or legacy BOOK:<Name>
    String body = msg.substring(5);
    int c1 = body.indexOf(':');
    int c2 = (c1 >= 0) ? body.indexOf(':', c1 + 1) : -1;

    if (c1 >= 0 && c2 > c1) {
      String name = body.substring(0, c1);
      uint32_t sSlot = (uint32_t)body.substring(c1 + 1, c2).toInt();
      uint32_t eSlot = (uint32_t)body.substring(c2 + 1).toInt();
      cmdAddTimedBooking(name, sSlot, eSlot);
    } else {
      // Fallback format: next 2 free slots (30 s / 30 min)
      uint32_t curSlot = roomSec / SLOT_DURATION_SEC;
      uint32_t sSlot = findNextFreeSlot(curSlot, 2);
      cmdAddTimedBooking(body, sSlot, sSlot + 2);
    }
  } else if (msg == "WALK_IN") {
    startSimWalk(true);
  } else if (msg == "WALK_OUT") {
    startSimWalk(false);
  } else if (msg.startsWith("SET_TIME:")) {
    uint32_t sec = (uint32_t)msg.substring(9).toInt() % 86400UL;
    if (!timeSynced || bookingCount == 0) {
      roomSec = sec;
      timeSynced = true;
      Serial.println("[TIME] Synced to real time: " + formatSimTime(roomSec));
    }
    publishOnline("Time Synced");
  } else if (msg.startsWith("SYNC:")) {
    uint32_t sec = (uint32_t)msg.substring(5).toInt() % 86400UL;
    uint32_t diff = (roomSec > sec) ? (roomSec - sec) : (sec - roomSec);
    if (!timeSynced || (bookingCount == 0 && diff > 3)) {
      roomSec = sec;
      timeSynced = true;
    }
    publishOnline("Status Sync");
  } else if (msg == "SYNC") {
    publishOnline("Status Sync");
  } else if (msg == "CAL") {
    if (peopleCount == 0) {
      if (calibrateEmptyDesk()) publishOnline("Desk Calibrated");
    } else {
      Serial.println("[CAM] Cannot calibrate while room is occupied.");
    }
  }
}

bool connectCommandStream() {
#if ENABLE_WIFI_SYNC
  cmdClient.stop();
  streamLineBuf = "";
  Serial.print("[WEB] Connecting live command stream...");
  if (!cmdClient.connect("ntfy.sh", 80)) {
    Serial.println(" failed!");
    return false;
  }
  cmdClient.print(
    String("GET /") + CMD_TOPIC + "/json HTTP/1.1\r\n" +
    "Host: ntfy.sh\r\n" +
    "User-Agent: ESP32-SmartRoom\r\n" +
    "Connection: keep-alive\r\n\r\n"
  );
  Serial.println(" TCP connected.");
  lastStreamActivity = millis();
  return true;
#else
  return false;
#endif
}

void processCommandStream() {
#if ENABLE_WIFI_SYNC
  if (WiFi.status() != WL_CONNECTED) {
    if (millis() - lastWifiRetry >= 10000) {
      lastWifiRetry = millis();
      WiFi.reconnect();
    }
    return;
  }

  if (!cmdClient.connected()) {
    if (millis() - lastStreamRetry >= 8000) {
      lastStreamRetry = millis();
      connectCommandStream();
    }
    return;
  }

  if (millis() - lastStreamActivity > 100000) {
    cmdClient.stop();
    return;
  }

  while (cmdClient.available()) {
    char c = (char)cmdClient.read();
    lastStreamActivity = millis();

    if (c == '\n') {
      streamLineBuf.trim();
      if (streamLineBuf.length() > 0) {
        if (streamLineBuf.startsWith("HTTP/")) {
          Serial.println("[WEB] " + streamLineBuf);
          if (streamLineBuf.indexOf("200") < 0) {
            cmdClient.stop();
            lastStreamRetry = millis() + 15000;
            streamLineBuf = "";
            return;
          }
        } else if (streamLineBuf.indexOf("\"event\":\"open\"") >= 0) {
          Serial.println("[WEB] Command stream READY!");
        } else if (streamLineBuf.indexOf("\"event\":\"message\"") >= 0) {
          String id = extractJsonStr(streamLineBuf, "\"id\":\"");
          if (!wasCmdSeen(id)) {
            markCmdSeen(id);
            String msg = extractJsonStr(streamLineBuf, "\"message\":\"");
            executeWebCommand(msg);
          }
        }
      }
      streamLineBuf = "";
    } else if (c != '\r' && streamLineBuf.length() < 512) {
      streamLineBuf += c;
    }
  }
#endif
}

// ================= PEOPLE COUNTING (2x HC-SR04 + VIRTUAL WALK) =================
float readUltrasonicCm(int trigPin, int echoPin) {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  long duration = pulseIn(echoPin, HIGH, 20000);
  if (duration == 0) return 400.0f;
  return (duration * 0.0343f) / 2.0f;
}

void processDoorSensors() {
  float distOuter, distInner;

  if (simWalk != SIM_NONE) {
    unsigned long dt = millis() - simStartMs;
    if (dt < 450) {
      distOuter = (simWalk == SIM_WALK_IN) ? 35.0f : 200.0f;
      distInner = (simWalk == SIM_WALK_IN) ? 200.0f : 35.0f;
    } else if (dt < 950) {
      distOuter = (simWalk == SIM_WALK_IN) ? 200.0f : 35.0f;
      distInner = (simWalk == SIM_WALK_IN) ? 35.0f : 200.0f;
    } else {
      distOuter = 200.0f;
      distInner = 200.0f;
      if (doorState == DOOR_IDLE || dt > 2500) {
        simWalk = SIM_NONE;
      }
    }
  } else {
    distOuter = readUltrasonicCm(PIN_OUTER_TRIG, PIN_OUTER_ECHO);
    delay(25);
    distInner = readUltrasonicCm(PIN_INNER_TRIG, PIN_INNER_ECHO);
  }

  bool outerHit = (distOuter < DOOR_THRESHOLD_CM);
  bool innerHit = (distInner < DOOR_THRESHOLD_CM);

  bool outerRising = (outerHit && !prevOuterHit);
  bool innerRising = (innerHit && !prevInnerHit);

  switch (doorState) {
    case DOOR_IDLE:
      if (outerRising) {
        doorState = DOOR_OUTER_FIRST;
        doorStateTime = millis();
        Serial.printf("[DOOR] Outer (%.0f cm) -> waiting for Inner...\n", distOuter);
      } else if (innerRising) {
        doorState = DOOR_INNER_FIRST;
        doorStateTime = millis();
        Serial.printf("[DOOR] Inner (%.0f cm) -> waiting for Outer...\n", distInner);
      }
      break;

    case DOOR_OUTER_FIRST:
      if (innerRising) {
        Serial.println("[DOOR] Outer -> Inner: PERSON ENTERED (+1)");
        setPeopleCount(peopleCount + 1, "HC-SR04 IN");
        doorState = DOOR_WAIT_CLEAR;
      } else if (millis() - doorStateTime > CROSSING_TIMEOUT_MS) {
        doorState = DOOR_IDLE;
      }
      break;

    case DOOR_INNER_FIRST:
      if (outerRising) {
        Serial.println("[DOOR] Inner -> Outer: PERSON EXITED (-1)");
        if (peopleCount > 0) setPeopleCount(peopleCount - 1, "HC-SR04 OUT");
        doorState = DOOR_WAIT_CLEAR;
      } else if (millis() - doorStateTime > CROSSING_TIMEOUT_MS) {
        doorState = DOOR_IDLE;
      }
      break;

    case DOOR_WAIT_CLEAR:
      if (!outerHit && !innerHit) doorState = DOOR_IDLE;
      break;
  }

  prevOuterHit = outerHit;
  prevInnerHit = innerHit;
}

// ================= SERIAL COMMANDS =================
void handleSerial() {
  if (!Serial.available()) return;
  String cmd = Serial.readStringUntil('\n');
  cmd.trim();

  if (cmd == "book") {
    uint32_t s = findNextFreeSlot(roomSec / SLOT_DURATION_SEC, 2);
    cmdAddTimedBooking("", s, s + 2);
  } else if (cmd == "in")    startSimWalk(true);
  else if (cmd == "out")     startSimWalk(false);
  else if (cmd == "cal")     { if (calibrateEmptyDesk()) publishOnline("Desk Calibrated"); }
  else if (cmd == "box")     cmdBoxDrop();
  else if (cmd == "status")  publishOnline("Manual Status");
}

// ================= SETUP & LOOP =================
void setup() {
  Serial.begin(115200);
  delay(500);

  pinMode(PIN_LED_RED, OUTPUT);
  pinMode(PIN_LED_GREEN, OUTPUT);
  pinMode(PIN_BOARD_LED, OUTPUT);

  pinMode(PIN_OUTER_TRIG, OUTPUT);
  pinMode(PIN_OUTER_ECHO, INPUT);
  pinMode(PIN_INNER_TRIG, OUTPUT);
  pinMode(PIN_INNER_ECHO, INPUT);

  pinMode(PIN_BTN_CAL, INPUT_PULLUP);
  pinMode(PIN_BTN_BOX, INPUT_PULLUP);

  updateLeds();

  Serial.println("\n=== Smart Working Room (15s Timed Slots + Away Grace + Camera) ===");
  cameraReady = initCamera();

#if ENABLE_WIFI_SYNC
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  unsigned long t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 8000) {
    delay(250);
  }
  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("Wi-Fi Connected! IP: " + WiFi.localIP().toString());
    connectCommandStream();
  }
#endif

  if (cameraReady) calibrateEmptyDesk();
  publishOnline("System Boot");
}

void loop() {
  handleSerial();
  processCommandStream();

  static bool prevCal = HIGH, prevBox = HIGH;
  bool curCal = digitalRead(PIN_BTN_CAL);
  bool curBox = digitalRead(PIN_BTN_BOX);

  if (prevCal == HIGH && curCal == LOW) {
    if (calibrateEmptyDesk()) publishOnline("Desk Calibrated");
  }
  if (prevBox == HIGH && curBox == LOW) cmdBoxDrop();
  prevCal = curCal;
  prevBox = curBox;

  if (millis() - lastUsTick >= 120) {
    lastUsTick = millis();
    processDoorSensors();
  }

  if (millis() - lastBlinkTick >= 500) {
    lastBlinkTick = millis();
    blinkPhase = !blinkPhase;
    updateLeds();
  }

  // 1-second room clock tick + schedule timers
  if (millis() - last1sTick >= 1000) {
    last1sTick = millis();
    roomSec = (roomSec + 1) % 86400UL;

    // 1. Check start and end of scheduled time slots
    evaluateScheduleNow();

    // 2. No-show countdown timer
    if (roomState == ROOM_RESERVED && noShowTimer > 0) {
      noShowTimer--;
      if (noShowTimer == 0 && peopleCount == 0) {
        int actIdx = findActiveBookingIdx();
        String cancelledInfo = "Booking";
        if (actIdx >= 0) {
          cancelledInfo = bookings[actIdx].user + " (" +
                          formatSlotRange(bookings[actIdx].startSlot, bookings[actIdx].endSlot) + ")";
          removeBookingAt(actIdx);
        }
        roomState = ROOM_FREE;
        lastEvent = "NO-SHOW: " + cancelledInfo + " removed from schedule. Room is FREE!";
        publishOnline("Booking Auto-Cancelled");
        evaluateScheduleNow();
      }
    }
    // 3. Away grace hold timer after exit (20 s demo / 15 min production)
    else if (roomState == ROOM_AWAY && awayTimer > 0) {
      awayTimer--;
      if (awayTimer == 0 && peopleCount == 0) {
        finalizeSessionAfterEmpty("Booking released (empty timeout).");
      }
    }
  }

  delay(20);
}