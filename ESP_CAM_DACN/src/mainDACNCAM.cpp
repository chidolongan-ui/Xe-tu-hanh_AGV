
#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_camera.h>
#include <esp_http_server.h>
#include <img_converters.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <ObstacleVision.h>
// ======================================================
// 1. WIFI STA - KHONG PHAT WIFI RIENG
// ======================================================

const char* WIFI_NAME = "FL 4";
const char* WIFI_PASS = "66778899";

// MAC cua ESP32 chinh
const uint8_t MAIN_MAC[6] = {
  0x00, 0x70, 0x07,
  0xE5, 0xF8, 0xFC
};

// ======================================================
// 2. CAU HINH CAMERA
// ======================================================

constexpr int W = 160;
constexpr int H = 120;

constexpr int CENTER_X = 80;

constexpr int ROWS = 12;

const int ROW_Y[ROWS] = {
  115, 108, 101, 94,
  87, 80, 73, 66,
  59, 52, 45, 38
};

constexpr int MAX_SEGMENTS = 10;

constexpr int MIN_CONTRAST = 35;
constexpr int MIN_WHITE = 105;

constexpr int MIN_WIDTH = 3;
constexpr int MAX_WIDTH = 85;

constexpr int BRANCH_SEPARATION = 17;

// Xac nhan nhanh bang 2 anh lien tiep
constexpr int BRANCH_CONFIRM = 2;

// ======================================================
// 3. TOI UU FPS
// ======================================================

constexpr uint32_t CAPTURE_MS = 20;

constexpr uint32_t JPEG_IDLE_MS = 500;
constexpr uint32_t JPEG_LEARN_MS = 700;
constexpr uint32_t JPEG_AUTO_MS = 1000;

// false: uu tien toc do nhan dien khi AUTO
// true: van tao anh hien thi khi AUTO
constexpr bool JPEG_DURING_AUTO = false;

constexpr uint32_t VIEWER_TIMEOUT_MS = 3000;
constexpr uint32_t COMMAND_TIMEOUT = 1200;

constexpr size_t RAW_SIZE = W * H;
constexpr size_t JPEG_CAP = 32768;

constexpr bool MIRROR_IMAGE = false;
constexpr bool FLIP_IMAGE = false;

// ======================================================
// 4. GIAO THUC ESP-NOW V8
// ======================================================

constexpr uint32_t VMAGIC = 0x4C494E38;
constexpr uint32_t RMAGIC = 0x52544538;

constexpr uint8_t FLAG_NEAR = 0x01;
constexpr uint8_t FLAG_COMMIT = 0x02;
constexpr uint8_t FLAG_LEFT = 0x04;
constexpr uint8_t FLAG_RIGHT = 0x08;
constexpr uint8_t FLAG_READY = 0x10;
constexpr uint8_t FLAG_TARGET = 0x20;

struct __attribute__((packed)) Vision {
  uint32_t magic;
  uint32_t sequence;
  uint32_t session;

  int16_t errorMilli;
  int16_t curveMilli;

  uint8_t detected;
  uint8_t confidence;
  uint8_t widthPx;
  uint8_t flags;
  uint8_t zone;
  uint8_t mode;
};

struct __attribute__((packed)) Command {
  uint32_t magic;
  uint32_t sequence;
  uint32_t session;

  uint8_t zone;
  uint8_t mode;
  uint8_t allowBranch;
};

static_assert(sizeof(Vision) == 22, "Vision size");
static_assert(sizeof(Command) == 15, "Command size");

// ======================================================
// 5. CAU TRUC XU LY ANH
// ======================================================

struct Segment {
  int left;
  int right;
  int center;
  int width;
};

struct Scan {
  Segment lines[MAX_SEGMENTS];
  int count;
};

struct Path {
  bool ok;

  int start;
  int end;
  int length;

  int x[ROWS];

  int width;

  float cost;
  float lastSlope;
};

struct RouteState {
  uint32_t session = 0;

  uint8_t zone = 0;
  uint8_t mode = 0;

  int anchor = CENTER_X;

  float trunkSlope = 0;

  Path previous = {};

  bool committed = false;
  bool settled = false;

  int branchVotes = 0;
  int clearVotes = 0;
};

struct DebugData {
  uint8_t rowCount[ROWS];

  uint8_t pathRows;

  bool leftBranch;
  bool rightBranch;

  bool leftClose;
  bool rightClose;

  bool allowBranch;
  bool targetVisible;
};

struct Performance {
  float fps = 0;

  uint32_t frames = 0;
  uint32_t captureMs = 0;
  uint32_t processUs = 0;

  uint32_t frameGap = 0;
  uint32_t lastFrameAt = 0;

  uint32_t jpegMs = 0;
  uint32_t jpegFrames = 0;
  uint32_t jpegSkipped = 0;
  uint32_t lastImageAt = 0;

  uint32_t captureFail = 0;
  uint32_t txSkipped = 0;
};

// ======================================================
// 6. BIEN HE THONG
// ======================================================

portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

Command command = {};
Vision latest = {};

DebugData debugData = {};
Performance perf;

RouteState route;

Scan scans[ROWS];
Path graph[ROWS][MAX_SEGMENTS];

uint32_t sequence = 0;
uint32_t commandAt = 0;

bool netConnected = false;
bool radioOK = false;
bool pending = false;

uint32_t pendingAt = 0;

uint32_t ack = 0;
uint32_t fail = 0;

// Theo doi nguoi xem
bool viewerSeen = false;
uint32_t viewerAt = 0;

// Bo dem JPEG doc lap
uint8_t* rawBuffer = nullptr;
uint8_t* jpegBuffer = nullptr;

size_t jpegLength = 0;
uint32_t jpegId = 0;

bool jpegEnabled = false;

SemaphoreHandle_t rawFree = nullptr;
SemaphoreHandle_t rawReady = nullptr;
SemaphoreHandle_t jpegLock = nullptr;

httpd_handle_t web = nullptr;
httpd_handle_t stream = nullptr;

// ======================================================
// 7. KHOI TAO CAMERA AI THINKER
// ======================================================

bool initCamera() {
  camera_config_t c = {};

  c.ledc_channel = LEDC_CHANNEL_0;
  c.ledc_timer = LEDC_TIMER_0;

  c.pin_d0 = 5;
  c.pin_d1 = 18;
  c.pin_d2 = 19;
  c.pin_d3 = 21;

  c.pin_d4 = 36;
  c.pin_d5 = 39;
  c.pin_d6 = 34;
  c.pin_d7 = 35;

  c.pin_xclk = 0;
  c.pin_pclk = 22;

  c.pin_vsync = 25;
  c.pin_href = 23;

  c.pin_sccb_sda = 26;
  c.pin_sccb_scl = 27;

  c.pin_pwdn = 32;
  c.pin_reset = -1;

  c.xclk_freq_hz = 20000000;

  c.pixel_format = PIXFORMAT_GRAYSCALE;
  c.frame_size = FRAMESIZE_QQVGA;

  c.jpeg_quality = 12;

  // 1 framebuffer cho anh xam
  c.fb_count = 1;

  c.fb_location =
    psramFound()
    ? CAMERA_FB_IN_PSRAM
    : CAMERA_FB_IN_DRAM;

  c.grab_mode = CAMERA_GRAB_WHEN_EMPTY;

  esp_err_t err = esp_camera_init(&c);

  if (err != ESP_OK) {
    Serial.printf(
      "[CAM] Loi 0x%X\n", unsigned(err)
    );

    return false;
  }

  sensor_t* s = esp_camera_sensor_get();

  if (s) {
    s->set_hmirror(s, MIRROR_IMAGE ? 1 : 0);
    s->set_vflip(s, FLIP_IMAGE ? 1 : 0);

    s->set_contrast(s, 1);
  }

  Serial.println(
    "[CAM] QQVGA GRAYSCALE OK"
  );

  return true;
}

// ======================================================
// 8. NHAN LENH TU ESP32 CHINH
// ======================================================

void onCommand(const uint8_t* mac,
               const uint8_t* bytes,
               int len) {

  if (len != sizeof(Command) ||
      memcmp(mac, MAIN_MAC, 6) != 0) {

    return;
  }

  Command c;

  memcpy(&c, bytes, sizeof(c));

  if (c.magic != RMAGIC ||
      c.zone > 3 ||
      c.mode > 2 ||
      c.allowBranch > 1 ||
      (c.mode && !c.zone)) {

    return;
  }

  portENTER_CRITICAL(&mux);

  uint32_t now = millis();

  bool oldPacket =
    commandAt &&
    c.session == command.session &&
    int32_t(c.sequence - command.sequence) <= 0 &&
    now - commandAt < COMMAND_TIMEOUT;

  if (netConnected && !oldPacket) {
    command = c;
    commandAt = now;
  }

  portEXIT_CRITICAL(&mux);
}

// ======================================================
// 9. GUI ESP-NOW
// ======================================================

void onSent(const uint8_t*,
            esp_now_send_status_t result) {

  portENTER_CRITICAL(&mux);

  if (result == ESP_NOW_SEND_SUCCESS)
    ack++;
  else
    fail++;

  pending = false;

  portEXIT_CRITICAL(&mux);
}

bool initRadio() {
  if (esp_now_init() != ESP_OK)
    return false;

  esp_now_peer_info_t peer = {};

  memcpy(peer.peer_addr, MAIN_MAC, 6);

  peer.channel = 0;
  peer.ifidx = WIFI_IF_STA;
  peer.encrypt = false;

  if (esp_now_add_peer(&peer) != ESP_OK ||

      esp_now_register_recv_cb(
        onCommand
      ) != ESP_OK ||

      esp_now_register_send_cb(
        onSent
      ) != ESP_OK) {

    esp_now_deinit();
    return false;
  }

  Serial.println("[ESP-NOW] OK");

  return true;
}

void sendVision(const Vision& p) {
  portENTER_CRITICAL(&mux);

  bool available =
    radioOK && netConnected && !pending;

  if (available) {
    pending = true;
    pendingAt = millis();

  } else {
    perf.txSkipped++;
  }

  portEXIT_CRITICAL(&mux);

  // Bo qua anh cu neu radio dang gui
  if (!available)
    return;

  if (esp_now_send(
        MAIN_MAC,
        reinterpret_cast<const uint8_t*>(&p),
        sizeof(p)
      ) != ESP_OK) {

    portENTER_CRITICAL(&mux);
    pending = false;
    fail++;
    portEXIT_CRITICAL(&mux);
  }
}

// ======================================================
// 10. QUET VACH TRANG
// ======================================================

Scan scanRow(const camera_fb_t* fb, int y) {
  Scan s = {};

  uint8_t pixels[W];

  const uint8_t* a = fb->buf + (y - 1) * W;
  const uint8_t* b = fb->buf + y * W;
  const uint8_t* c = fb->buf + (y + 1) * W;

  int low = 255;
  int high = 0;

  // Trung binh 3 hang anh
  for (int x = 0; x < W; x++) {
    int value =
      (int(a[x]) + int(b[x]) + int(c[x])) / 3;

    pixels[x] = uint8_t(value);

    if (value < low) low = value;
    if (value > high) high = value;
  }

  int contrast = high - low;

  if (contrast < MIN_CONTRAST)
    return s;

  int threshold = max(
    MIN_WHITE,
    low + contrast * 60 / 100
  );

  int start = -1;

  for (int x = 0; x <= W; x++) {
    bool white =
      x < W && pixels[x] >= threshold;

    if (white && start < 0)
      start = x;

    if (!white && start >= 0) {
      int width = x - start;

      if (width >= MIN_WIDTH &&
          width <= MAX_WIDTH &&
          s.count < MAX_SEGMENTS) {

        Segment& line = s.lines[s.count++];

        line.left = start;
        line.right = x - 1;
        line.center = (start + x - 1) / 2;
        line.width = width;
      }

      start = -1;
    }
  }

  return s;
}

// ======================================================
// 11. HAM HO TRO
// ======================================================

Path emptyPath() {
  Path p = {};

  p.start = -1;
  p.end = -1;

  for (int i = 0; i < ROWS; i++)
    p.x[i] = -1;

  return p;
}

int intervalGap(const Segment& a,
                const Segment& b) {

  if (a.right < b.left)
    return b.left - a.right;

  if (b.right < a.left)
    return a.left - b.right;

  return 0;
}

int distanceToSegment(const Segment& s, int x) {
  if (x < s.left)
    return s.left - x;

  if (x > s.right)
    return x - s.right;

  return 0;
}

int firstX(const Path& p) {
  if (!p.ok || p.start < 0)
    return CENTER_X;

  return p.x[p.start];
}

int pointAt(const Path& p, int wanted) {
  if (!p.ok)
    return CENTER_X;

  int best = p.start;
  int distance = ROWS + 1;

  for (int i = 0; i < ROWS; i++) {
    if (p.x[i] < 0) continue;

    int d = abs(i - wanted);

    if (d < distance) {
      distance = d;
      best = i;
    }
  }

  return p.x[best];
}

// ======================================================
// 12. NOI CAC DOAN VACH LIEN TUC
// ======================================================

void buildGraph() {
  memset(graph, 0, sizeof(graph));

  int rootRow = -1;
  int rootIndex = -1;

  // Tim diem bat dau tu 3 hang gan xe
  for (int r = 0; r <= 2; r++) {
    int bestScore = 100000;

    for (int j = 0; j < scans[r].count; j++) {
      const Segment& s = scans[r].lines[j];

      int gap =
        distanceToSegment(s, route.anchor);

      int limit =
        route.committed ? 30 : 48;

      if (gap > limit)
        continue;

      int score =
        3 * gap +
        abs(s.center - route.anchor);

      if (route.committed &&
          route.previous.ok &&
          route.previous.x[r] >= 0) {

        score += abs(
          s.center - route.previous.x[r]
        );
      }

      if (score < bestScore) {
        bestScore = score;
        rootRow = r;
        rootIndex = j;
      }
    }

    if (rootIndex >= 0)
      break;
  }

  if (rootIndex < 0)
    return;

  Path root = emptyPath();

  root.ok = true;
  root.start = rootRow;
  root.end = rootRow;
  root.length = 1;

  root.x[rootRow] =
    scans[rootRow].lines[rootIndex].center;

  root.width =
    scans[rootRow].lines[rootIndex].width;

  graph[rootRow][rootIndex] = root;

  // Noi tu gan den xa
  for (int r = rootRow + 1; r < ROWS; r++) {
    for (int j = 0; j < scans[r].count; j++) {

      const Segment& dst = scans[r].lines[j];

      Path best = emptyPath();

      float bestScore = -1.0e9f;

      // Cho phep bo qua 1 hang nhieu
      for (int step = 1; step <= 2; step++) {
        int prev = r - step;

        if (prev < rootRow)
          continue;

        for (int k = 0;
             k < scans[prev].count;
             k++) {

          const Path& parent = graph[prev][k];

          if (!parent.ok)
            continue;

          const Segment& src =
            scans[prev].lines[k];

          int gap = intervalGap(src, dst);
          int dx = dst.center - src.center;

          if (gap > 14 * step ||
              abs(dx) > 38 * step) {

            continue;
          }

          float slope = float(dx) / step;

          float oldSlope =
            parent.length > 1
            ? parent.lastSlope : slope;

          float cost =
            parent.cost +
            0.10f * abs(dx) +
            0.15f * fabsf(slope - oldSlope);

          if (step == 2)
            cost += 3.0f;

          if (dst.width > 55)
            cost += 2.0f;

          if (route.committed &&
              route.previous.ok &&
              route.previous.x[r] >= 0) {

            cost += 0.15f * abs(
              dst.center - route.previous.x[r]
            );
          }

          int length = parent.length + 1;

          float score =
            length * 8.0f - cost;

          if (!best.ok || score > bestScore) {
            best = parent;

            best.end = r;
            best.length = length;

            best.x[r] = dst.center;

            best.lastSlope = slope;
            best.cost = cost;

            bestScore = score;
          }
        }
      }

      if (best.ok)
        graph[r][j] = best;
    }
  }
}

// ======================================================
// 13. TIM DUONG CHINH
// ======================================================

Path chooseMainPath() {
  Path best = emptyPath();

  float bestScore = -1.0e9f;

  for (int r = 0; r < ROWS; r++) {
    for (int j = 0; j < scans[r].count; j++) {

      const Path& p = graph[r][j];

      if (!p.ok || p.length < 2)
        continue;

      float first = firstX(p);

      float sum = 0;
      int count = 0;

      for (int k = p.start; k <= p.end; k++) {
        if (p.x[k] < 0)
          continue;

        float predicted =
          first +
          route.trunkSlope * (k - p.start);

        sum += fabsf(
          p.x[k] - predicted
        );

        count++;
      }

      float mean =
        count ? sum / count : 1000;

      float score =
        5.0f * p.length -
        1.10f * mean -
        0.20f * p.cost;

      if (!best.ok || score > bestScore) {
        best = p;
        bestScore = score;
      }
    }
  }

  return best;
}

// ======================================================
// 14. NHAN DIEN NHANH TRAI VA PHAI
// ======================================================

Path chooseSidePath(const Path& mainPath,
                    int side,
                    bool& close) {

  Path best = emptyPath();

  close = false;

  if (!mainPath.ok)
    return best;

  float bestScore = -1.0e9f;

  for (int r = 0; r < ROWS; r++) {
    for (int j = 0; j < scans[r].count; j++) {

      const Path& p = graph[r][j];

      if (!p.ok || p.length < 4)
        continue;

      int separated = 0;
      int maxSeparation = 0;

      bool closeCandidate = false;

      for (int k = 0; k < ROWS; k++) {
        if (p.x[k] < 0 ||
            mainPath.x[k] < 0) {

          continue;
        }

        int distance =
          side * (p.x[k] - mainPath.x[k]);

        if (distance >= BRANCH_SEPARATION) {
          separated++;

          maxSeparation =
            max(maxSeparation, distance);

          if (k <= 7)
            closeCandidate = true;
        }
      }

      // Nhanh phai tach biet tren nhieu hang
      if (separated < 2)
        continue;

      float score =
        p.length * 3.0f +
        0.40f * maxSeparation -
        0.25f * p.cost;

      if (closeCandidate)
        score += 30.0f;

      if (!best.ok || score > bestScore) {
        best = p;
        bestScore = score;
        close = closeCandidate;
      }
    }
  }

  return best;
}

// ======================================================
// 15. CANH BAO GAN PHAN NHANH
// ======================================================

bool earlyWarning() {
  int splitRows = 0;

  for (int r = 4; r < ROWS; r++) {
    const Scan& s = scans[r];

    if (s.count < 2)
      continue;

    int separation =
      s.lines[s.count - 1].center -
      s.lines[0].center;

    if (separation >= BRANCH_SEPARATION)
      splitRows++;
  }

  // Chi yeu cau giam toc
  // Khong duoc tu y chon nhanh
  return splitRows >= 2;
}

// ======================================================
// 16. KHOA NHANH DA CHON
// ======================================================

Path chooseLockedPath() {
  Path best = emptyPath();

  if (!route.previous.ok)
    return best;

  float bestScore = -1.0e9f;

  for (int r = 0; r < ROWS; r++) {
    for (int j = 0; j < scans[r].count; j++) {

      const Path& p = graph[r][j];

      if (!p.ok || p.length < 2)
        continue;

      int common = 0;

      float distance = 0;

      for (int k = 0; k < ROWS; k++) {
        if (p.x[k] < 0 ||
            route.previous.x[k] < 0) {

          continue;
        }

        common++;

        distance += abs(
          p.x[k] - route.previous.x[k]
        );
      }

      if (common < 2)
        continue;

      float mean = distance / common;

      if (mean > 28.0f)
        continue;

      if (!route.settled &&
          route.previous.length >= 6 &&
          p.length < 4) {

        continue;
      }

      float score =
        5.0f * p.length -
        1.60f * mean -
        0.25f * p.cost;

      if (!best.ok || score > bestScore) {
        best = p;
        bestScore = score;
      }
    }
  }

  return best;
}

// ======================================================
// 17. CAP NHAT HUONG DUONG CHINH
// ======================================================

void updateTrunk(const Path& p) {
  if (!p.ok || p.length < 5)
    return;

  int first = p.start;
  int second = -1;

  for (int i = first + 1;
       i <= min(first + 3, p.end);
       i++) {

    if (p.x[i] >= 0)
      second = i;
  }

  if (second < 0)
    return;

  float slope =
    float(p.x[second] - p.x[first]) /
    (second - first);

  slope = constrain(
    slope, -4.0f, 4.0f
  );

  route.trunkSlope +=
    0.25f * (slope - route.trunkSlope);
}

// ======================================================
// 18. TINH SAI SO CAMERA
// ======================================================

void calculateVision(const Path& p, Vision& v) {
  if (!p.ok || p.length < 2)
    return;

  int nearX = firstX(p);

  int midX = pointAt(
    p, min(p.start + 4, p.end)
  );

  int farX = pointAt(
    p, min(p.start + 8, p.end)
  );

  float center;

  if (route.committed) {
    center =
      0.25f * nearX +
      0.40f * midX +
      0.35f * farX;

  } else {
    center =
      0.45f * nearX +
      0.35f * midX +
      0.20f * farX;
  }

  float error =
    (center - CENTER_X) / (W / 2.0f);

  float curve =
    (farX - nearX) / (W / 2.0f);

  v.errorMilli = lroundf(
    1000 * constrain(error, -1.0f, 1.0f)
  );

  v.curveMilli = lroundf(
    1000 * constrain(curve, -1.0f, 1.0f)
  );

  v.detected = 1;

  if (p.length >= 6)
    v.confidence = 99;

  else if (p.length >= 4)
    v.confidence = 66;

  else
    v.confidence = 33;

  v.widthPx = constrain(
    p.width, 0, 160
  );
}

// ======================================================
// 19. THUAT TOAN NHAN DIEN CHINH V8
// ======================================================

Vision detect(const camera_fb_t* fb,
              Path& selected,
              DebugData& debug) {

  Vision v = {};

  v.magic = VMAGIC;
  v.sequence = ++sequence;

  portENTER_CRITICAL(&mux);

  Command c = command;
  uint32_t at = commandAt;
  bool connected = netConnected;

  portEXIT_CRITICAL(&mux);

  uint32_t now = millis();

  bool ready =
    connected &&
    at &&
    now - at < COMMAND_TIMEOUT &&
    c.mode >= 1 &&
    c.mode <= 2 &&
    c.zone >= 1 &&
    c.zone <= 3;

  selected = emptyPath();
  debug = {};

  if (ready) {
    // Tao phien moi khi LEARN hoac AUTO
    if (route.session != c.session ||
        route.mode != c.mode ||
        route.zone != c.zone) {

      route = RouteState{};

      route.session = c.session;
      route.zone = c.zone;
      route.mode = c.mode;

      Serial.printf(
        "[ROUTE] %s Kho %c\n",
        c.mode == 1 ? "LEARN" : "AUTO",
        'A' + c.zone - 1
      );
    }

    v.session = c.session;
    v.zone = c.zone;
    v.mode = c.mode;

    v.flags |= FLAG_READY;

    debug.allowBranch = c.allowBranch;

  } else {
    if (route.mode)
      route = RouteState{};

    v.session = c.session;
    v.zone = 0;
    v.mode = 0;
  }

  // Quet 12 hang anh
  for (int i = 0; i < ROWS; i++) {
    scans[i] = scanRow(fb, ROW_Y[i]);

    debug.rowCount[i] =
      scans[i].count;
  }

  buildGraph();

  Path mainPath = chooseMainPath();

  bool leftClose = false;
  bool rightClose = false;

  Path leftPath =
    chooseSidePath(mainPath, -1, leftClose);

  Path rightPath =
    chooseSidePath(mainPath, 1, rightClose);

  debug.leftBranch = leftPath.ok;
  debug.rightBranch = rightPath.ok;

  debug.leftClose = leftClose;
  debug.rightClose = rightClose;

  bool branchVisible =
    leftPath.ok || rightPath.ok;

  if (leftPath.ok)
    v.flags |= FLAG_LEFT;

  if (rightPath.ok)
    v.flags |= FLAG_RIGHT;

  if (branchVisible || earlyWarning())
    v.flags |= FLAG_NEAR;

  // ====================================================
  // SAU KHI KHOA NHANH
  // ====================================================

  if (route.committed) {
    v.flags |= FLAG_COMMIT;

    selected = chooseLockedPath();

    if (!branchVisible &&
        selected.ok &&
        selected.length >= 6) {

      route.clearVotes =
        min(10, route.clearVotes + 1);

      if (route.clearVotes >= 6)
        route.settled = true;

    } else {
      route.clearVotes = 0;
    }

  } else {
    selected = mainPath;

    if (!branchVisible)
      updateTrunk(mainPath);
  }

  // ====================================================
  // HOC VA CHON NHANH THEO KHO
  // ====================================================

  if (ready && !route.committed) {
    Path target = emptyPath();

    bool targetClose = false;

    // Kho A: nhanh trai
    if (route.zone == 1) {
      target = leftPath;
      targetClose = leftClose;
    }

    // Kho B: luon giu duong chinh
    if (route.zone == 2) {
      route.branchVotes = 0;
    }

    // Kho C: nhanh phai
    if (route.zone == 3) {
      target = rightPath;
      targetClose = rightClose;
    }

    bool targetValid =
      target.ok &&
      target.length >= 4 &&
      targetClose;

    debug.targetVisible = targetValid;

    if (targetValid)
      v.flags |= FLAG_TARGET;

    // LEARN:
    // ESP32 chinh cho phep ghi nhan nhanh kho.
    //
    // AUTO:
    // Chi cho phep khoa nhanh khi xe gan
    // vi tri re da hoc bang encoder.

    if (route.zone != 2 &&
        c.allowBranch &&
        targetValid) {

      route.branchVotes++;

    } else {
      route.branchVotes = 0;
    }

    if (route.branchVotes >= BRANCH_CONFIRM) {
      route.committed = true;
      route.settled = false;

      route.clearVotes = 0;

      selected = target;

      route.previous = target;

      v.flags |= FLAG_COMMIT;

      Serial.printf(
        "[BRANCH] %s Kho %c - COMMIT\n",
        route.mode == 1 ? "LEARN" : "AUTO",
        'A' + route.zone - 1
      );
    }
  }

  // ====================================================
  // GUI SAI SO
  // ====================================================

  if (selected.ok) {
    calculateVision(selected, v);

    route.previous = selected;
    route.anchor = firstX(selected);

    debug.pathRows = selected.length;

  } else if (!route.committed) {
    // Cho phep nhan lai vach gan tam anh
    route.anchor = CENTER_X;
  }

  // Khong tu y bao den kho khi mat vach.
  // ESP32 chinh dung theo moc encoder da hoc.

  return v;
}

// ======================================================
// 20. VE DUONG NHAN DIEN TREN BAN SAO ANH
// ======================================================

void drawTrack(uint8_t* pixels, const Path& selected) {
  for (int i = 0; i < ROWS; i++) {
    int y = ROW_Y[i];

    for (int x = 0; x < W; x += 5)
      pixels[y * W + x] = 135;

    for (int j = 0; j < scans[i].count; j++) {
      int x = scans[i].lines[j].center;

      for (int d = -2; d <= 2; d++) {
        int yy = constrain(y + d, 0, H - 1);

        pixels[yy * W + x] = 0;
      }
    }
  }

  if (selected.ok) {
    for (int i = 0; i < ROWS; i++) {
      if (selected.x[i] < 0)
        continue;

      int x = selected.x[i];
      int y = ROW_Y[i];

      for (int d = -3; d <= 3; d++) {
        int xx = constrain(x + d, 0, W - 1);
        int yy = constrain(y + d, 0, H - 1);

        pixels[y * W + xx] = 0;
        pixels[yy * W + x] = 0;
      }
    }
  }

  for (int y = 0; y < H; y += 5)
    pixels[y * W + CENTER_X] = 175;
}

// ======================================================
// 21. CAP PHAT BO DEM
// ======================================================

uint8_t* allocBuffer(size_t size) {
  uint8_t* p = nullptr;

  if (psramFound())
    p = static_cast<uint8_t*>(ps_malloc(size));

  if (!p)
    p = static_cast<uint8_t*>(malloc(size));

  return p;
}

void touchViewer() {
  portENTER_CRITICAL(&mux);

  viewerAt = millis();
  viewerSeen = true;

  portEXIT_CRITICAL(&mux);
}

// ======================================================
// 22. CHUYEN BAN SAO ANH SANG TASK JPEG
// ======================================================

void queueJPEG(const camera_fb_t* fb,
               const Path& selected,
               uint8_t mode) {

  static uint32_t last = 0;

  if (!jpegEnabled)
    return;

  if (mode == 2 && !JPEG_DURING_AUTO)
    return;

  portENTER_CRITICAL(&mux);

  uint32_t now = millis();

  bool viewer =
    netConnected &&
    viewerSeen &&
    now - viewerAt <= VIEWER_TIMEOUT_MS;

  portEXIT_CRITICAL(&mux);

  if (!viewer)
    return;

  uint32_t period =
    mode == 2 ? JPEG_AUTO_MS :
    mode == 1 ? JPEG_LEARN_MS :
                JPEG_IDLE_MS;

  if (now - last < period)
    return;

  last = now;

  // Khong cho JPEG lam cham task Vision
  if (xSemaphoreTake(rawFree, 0) != pdTRUE) {
    portENTER_CRITICAL(&mux);
    perf.jpegSkipped++;
    portEXIT_CRITICAL(&mux);

    return;
  }

  memcpy(rawBuffer, fb->buf, RAW_SIZE);

  drawTrack(rawBuffer, selected);

  xSemaphoreGive(rawReady);
}

// ======================================================
// 23. TASK JPEG CORE 0
// ======================================================

void jpegTask(void*) {
  for (;;) {
    if (xSemaphoreTake(
          rawReady,
          portMAX_DELAY
        ) != pdTRUE) {

      continue;
    }

    uint32_t started = millis();

    uint8_t* encoded = nullptr;
    size_t length = 0;

    bool ok = fmt2jpg(
      rawBuffer,
      RAW_SIZE,
      W,
      H,
      PIXFORMAT_GRAYSCALE,
      45,
      &encoded,
      &length
    );

    bool saved = false;

    if (ok &&
        encoded &&
        length &&
        length <= JPEG_CAP &&
        xSemaphoreTake(
          jpegLock,
          pdMS_TO_TICKS(20)
        ) == pdTRUE) {

      memcpy(jpegBuffer, encoded, length);

      jpegLength = length;
      jpegId++;

      xSemaphoreGive(jpegLock);

      saved = true;
    }

    free(encoded);

    portENTER_CRITICAL(&mux);

    perf.jpegMs = millis() - started;

    if (saved) {
      perf.jpegFrames++;
      perf.lastImageAt = millis();

    } else {
      perf.jpegSkipped++;
    }

    portEXIT_CRITICAL(&mux);

    xSemaphoreGive(rawFree);

    vTaskDelay(1);
  }
}

bool initJPEG() {
  rawBuffer = allocBuffer(RAW_SIZE);
  jpegBuffer = allocBuffer(JPEG_CAP);

  rawFree = xSemaphoreCreateBinary();
  rawReady = xSemaphoreCreateBinary();

  jpegLock = xSemaphoreCreateMutex();

  if (rawBuffer &&
      jpegBuffer &&
      rawFree &&
      rawReady &&
      jpegLock) {

    xSemaphoreGive(rawFree);

    if (xTaskCreatePinnedToCore(
          jpegTask,
          "JPEG",
          8192,
          nullptr,
          1,
          nullptr,
          0
        ) == pdPASS) {

      Serial.println("[JPEG] CORE 0 OK");

      return true;
    }
  }

  free(rawBuffer);
  free(jpegBuffer);

  rawBuffer = nullptr;
  jpegBuffer = nullptr;

  if (rawFree) vSemaphoreDelete(rawFree);
  if (rawReady) vSemaphoreDelete(rawReady);
  if (jpegLock) vSemaphoreDelete(jpegLock);

  rawFree = nullptr;
  rawReady = nullptr;
  jpegLock = nullptr;

  Serial.println(
    "[JPEG] Khong du RAM. Vision van chay."
  );

  return false;
}

size_t copyJPEG(uint8_t* out, uint32_t& id) {
  if (!jpegEnabled)
    return 0;

  if (xSemaphoreTake(
        jpegLock,
        pdMS_TO_TICKS(30)
      ) != pdTRUE) {

    return 0;
  }

  size_t length = jpegLength;

  if (length) {
    memcpy(out, jpegBuffer, length);
    id = jpegId;
  }

  xSemaphoreGive(jpegLock);

  return length;
}

// ======================================================
// 24. TASK VISION CORE 1
// ======================================================

void visionTask(void*) {
  uint32_t captureAt = 0;
  uint32_t fpsAt = millis();
  uint32_t frameCount = 0;

  for (;;) {
    uint32_t now = millis();

    if (now - captureAt < CAPTURE_MS) {
      vTaskDelay(1);
      continue;
    }

    captureAt = now;

    uint32_t captureStart = millis();

    camera_fb_t* frame = esp_camera_fb_get();

    uint32_t captureTime =
      millis() - captureStart;

    if (!frame) {
      portENTER_CRITICAL(&mux);
      perf.captureFail++;
      portEXIT_CRITICAL(&mux);

      vTaskDelay(1);
      continue;
    }

    bool valid =
      frame->format == PIXFORMAT_GRAYSCALE &&
      frame->width == W &&
      frame->height == H &&
      frame->len >= RAW_SIZE;

    if (!valid) {
      esp_camera_fb_return(frame);

      portENTER_CRITICAL(&mux);
      perf.captureFail++;
      portEXIT_CRITICAL(&mux);

      vTaskDelay(1);
      continue;
    }

    Path selected = emptyPath();
    DebugData debug = {};

    uint32_t started = micros();

    // Nhan dien
    Vision p = detect(
      frame, selected, debug
    );

    uint32_t processing =
      micros() - started;

    uint32_t finished = millis();

    frameCount++;

    portENTER_CRITICAL(&mux);

    latest = p;
    debugData = debug;

    perf.captureMs = captureTime;
    perf.processUs = processing;

    perf.frameGap =
      perf.frames
      ? finished - perf.lastFrameAt : 0;

    perf.lastFrameAt = finished;

    perf.frames++;

    if (finished - fpsAt >= 1000) {
      perf.fps =
        1000.0f * frameCount /
        (finished - fpsAt);

      frameCount = 0;
      fpsAt = finished;
    }

    portEXIT_CRITICAL(&mux);

    // Uu tien gui lenh dieu khien
    AGVObstacle::apply(p, frame);
    sendVision(p);

    // JPEG su dung bo dem rieng
    queueJPEG(frame, selected, p.mode);

    esp_camera_fb_return(frame);

    vTaskDelay(1);
  }
}

// ======================================================
// 25. GIAO DIEN WEB V8
// ======================================================

const char PAGE[] PROGMEM = R"HTML(
<!doctype html>
<html lang="vi">
<head>

<meta charset="utf-8">
<meta name="viewport"
content="width=device-width,initial-scale=1">

<title>AGV V8 Smart Learning</title>

<style>
body {
  background:#171b20;
  color:#f5f5f5;
  font:16px Arial;
  max-width:780px;
  margin:20px auto;
  padding:0 15px;
}
h2,p {
  text-align:center;
}
img {
  width:100%;
  border-radius:8px;
  image-rendering:pixelated;
  background:#292929;
}
.panel {
  padding:16px;
  border-radius:8px;
  background:#292f36;
  margin:14px 0;
}
pre {
  white-space:pre-wrap;
  line-height:1.6;
}
button {
  padding:10px 16px;
  cursor:pointer;
}
a {
  color:#70baff;
}
#mode {
  font-size:22px;
  font-weight:bold;
  color:#86efac;
}
</style>

</head>
<body>

<h2>AGV V8 SMART LEARNING</h2>

<p>Camera Only - Dual Core - WiFi STA</p>

<div class="panel">
<p id="mode">Đang chờ...</p>
<p id="zone"></p>
</div>

<img id="cam" alt="Đang chờ ảnh">

<p id="imageState"></p>

<p>
<button onclick="toggleImage()">
Bật / Tắt ảnh
</button>

<a id="stream" target="_blank">
MJPEG
</a>

 |

<a href="/status" target="_blank">
JSON
</a>
</p>

<div class="panel">
<pre id="info">Đang nhận dữ liệu...</pre>
</div>

<script>

const cam = document.getElementById("cam");
const info = document.getElementById("info");
const modeLabel = document.getElementById("mode");
const zoneLabel = document.getElementById("zone");
const imageState = document.getElementById("imageState");

let imageEnabled = true;
let timer = null;
let pauseAutoImage = false;

document.getElementById("stream").href =
  "http://" + location.hostname + ":81/stream";

function nextImage() {
  if (imageEnabled && !pauseAutoImage)
    cam.src = "/jpg?t=" + Date.now();
}

function schedule(ms) {
  clearTimeout(timer);

  if (imageEnabled && !pauseAutoImage)
    timer = setTimeout(nextImage, ms);
}

cam.onload = () => schedule(750);
cam.onerror = () => schedule(1200);

function toggleImage() {
  imageEnabled = !imageEnabled;

  clearTimeout(timer);

  if (imageEnabled)
    nextImage();

  else
    imageState.textContent = "Đã tắt tải ảnh";
}

nextImage();

async function update() {
  try {
    const s = await (
      await fetch("/status", {
        cache:"no-store"
      })
    ).json();

    const names = [
      "Đang chờ",
      "Đang LEARN",
      "Đang AUTO"
    ];

    const zones = [
      "Chưa chọn kho",
      "Kho A - Trái",
      "Kho B - Đi thẳng",
      "Kho C - Phải"
    ];

    modeLabel.textContent =
      s.frame_age_ms > 500
      ? "Camera không cập nhật"
      : names[s.mode];

    zoneLabel.textContent = zones[s.zone];

    const wasPaused = pauseAutoImage;

    pauseAutoImage =
      s.mode === 2 && !s.jpeg_auto;

    if (pauseAutoImage) {
      clearTimeout(timer);

      imageState.textContent =
        "AUTO: Tạm dừng ảnh để ưu tiên FPS";

    } else if (imageEnabled) {
      imageState.textContent =
        "Tuổi ảnh hiển thị: " +
        s.image_age_ms + " ms";

      if (wasPaused)
        nextImage();
    }

    info.textContent =
      "--- HIỆU NĂNG ---" +

      "\nFPS: " +
      Number(s.fps).toFixed(1) +

      "\nLấy ảnh: " +
      s.capture_ms + " ms" +

      "\nThuật toán: " +
      (s.process_us / 1000).toFixed(2) + " ms" +

      "\nKhoảng cách giữa ảnh: " +
      s.frame_gap + " ms" +

      "\nTuổi kết quả: " +
      s.frame_age_ms + " ms" +

      "\nJPEG: " +
      s.jpeg_ms + " ms" +

      "\n\n--- NHẬN DIỆN VẠCH ---" +

      "\nVạch: " + s.detected +

      "\nSai số: " + s.error +

      "\nĐộ cong: " + s.curve +

      "\nĐộ tin cậy: " + s.confidence +

      "\nHàng nhận diện: " +
      s.path_rows + "/12" +

      "\nNhánh trái: " +
      (s.left_branch ? "CÓ" : "KHÔNG") +

      "\nNhánh phải: " +
      (s.right_branch ? "CÓ" : "KHÔNG") +

      "\nNhánh trái gần: " +
      (s.left_close ? "CÓ" : "KHÔNG") +

      "\nNhánh phải gần: " +
      (s.right_close ? "CÓ" : "KHÔNG") +

      "\nCảnh báo giảm tốc: " +
      (s.near ? "CÓ" : "KHÔNG") +

      "\nCho phép rẽ theo lộ trình: " +
      (s.allow_branch ? "CÓ" : "KHÔNG") +

      "\nNhìn thấy nhánh đích: " +
      (s.target_visible ? "CÓ" : "KHÔNG") +

      "\nĐã khóa nhánh: " +
      (s.commit ? "CÓ" : "KHÔNG") +

      "\n\n--- KẾT NỐI ---" +

      "\nIP: " + s.ip +

      "\nRSSI: " + s.rssi + " dBm" +

      "\nChannel: " + s.channel +

      "\nFrames: " + s.frames +

      "\nACK: " + s.ack +

      "\nLỗi ESP-NOW: " + s.tx_fail +

      "\nGói bỏ qua: " + s.tx_skipped +

      "\nLỗi chụp ảnh: " + s.capture_fail;

  } catch(e) {
    info.textContent = "Mất kết nối camera";
  }

  setTimeout(update, 1000);
}

update();

</script>
</body>
</html>
)HTML";

// ======================================================
// 26. WEB TRANG CHU
// ======================================================

esp_err_t homePage(httpd_req_t* r) {
  httpd_resp_set_type(
    r, "text/html; charset=utf-8"
  );

  httpd_resp_set_hdr(
    r, "Cache-Control", "no-store"
  );

  return httpd_resp_send(
    r, PAGE, HTTPD_RESP_USE_STRLEN
  );
}

// ======================================================
// 27. STATUS JSON
// ======================================================

esp_err_t statusPage(httpd_req_t* r) {
  portENTER_CRITICAL(&mux);

  Vision p = latest;
  DebugData d = debugData;
  Performance f = perf;

  uint32_t a = ack;
  uint32_t e = fail;

  portEXIT_CRITICAL(&mux);

  uint32_t now = millis();

  uint32_t frameAge =
    f.frames
    ? now - f.lastFrameAt : 999999;

  uint32_t imageAge =
    f.jpegFrames
    ? now - f.lastImageAt : 999999;

  String ip = WiFi.localIP().toString();

  char json[1536];

  snprintf(
    json,
    sizeof(json),

    "{"
    "\"ip\":\"%s\","
    "\"rssi\":%d,"
    "\"channel\":%d,"
    "\"mode\":%u,"
    "\"zone\":%u,"
    "\"fps\":%.1f,"
    "\"frames\":%lu,"
    "\"capture_ms\":%lu,"
    "\"process_us\":%lu,"
    "\"frame_gap\":%lu,"
    "\"frame_age_ms\":%lu,"
    "\"image_age_ms\":%lu,"
    "\"jpeg_ms\":%lu,"
    "\"jpeg_frames\":%lu,"
    "\"jpeg_skipped\":%lu,"
    "\"jpeg_auto\":%s,"
    "\"capture_fail\":%lu,"
    "\"detected\":%u,"
    "\"error\":%d,"
    "\"curve\":%d,"
    "\"confidence\":%u,"
    "\"path_rows\":%u,"
    "\"left_branch\":%s,"
    "\"right_branch\":%s,"
    "\"left_close\":%s,"
    "\"right_close\":%s,"
    "\"near\":%s,"
    "\"allow_branch\":%s,"
    "\"target_visible\":%s,"
    "\"commit\":%s,"
    "\"ack\":%lu,"
    "\"tx_fail\":%lu,"
    "\"tx_skipped\":%lu"
    "}",

    ip.c_str(),

    int(WiFi.RSSI()),
    int(WiFi.channel()),

    unsigned(p.mode),
    unsigned(p.zone),

    frameAge > 1000 ? 0.0 : double(f.fps),

    (unsigned long)f.frames,
    (unsigned long)f.captureMs,
    (unsigned long)f.processUs,
    (unsigned long)f.frameGap,

    (unsigned long)frameAge,
    (unsigned long)imageAge,

    (unsigned long)f.jpegMs,
    (unsigned long)f.jpegFrames,
    (unsigned long)f.jpegSkipped,

    JPEG_DURING_AUTO ? "true" : "false",

    (unsigned long)f.captureFail,

    unsigned(p.detected),
    int(p.errorMilli),
    int(p.curveMilli),
    unsigned(p.confidence),
    unsigned(d.pathRows),

    d.leftBranch ? "true" : "false",
    d.rightBranch ? "true" : "false",

    d.leftClose ? "true" : "false",
    d.rightClose ? "true" : "false",

    p.flags & FLAG_NEAR ? "true" : "false",

    d.allowBranch ? "true" : "false",

    d.targetVisible ? "true" : "false",

    p.flags & FLAG_COMMIT ? "true" : "false",

    (unsigned long)a,
    (unsigned long)e,
    (unsigned long)f.txSkipped
  );

  httpd_resp_set_type(
    r, "application/json"
  );

  httpd_resp_set_hdr(
    r, "Cache-Control", "no-store"
  );

  return httpd_resp_send(
    r, json, HTTPD_RESP_USE_STRLEN
  );
}

// ======================================================
// 28. TRANG JPEG
// ======================================================

esp_err_t jpgPage(httpd_req_t* r) {
  touchViewer();

  if (!jpegEnabled) {
    httpd_resp_set_status(
      r, "503 Service Unavailable"
    );

    return httpd_resp_send(
      r, "JPEG unavailable",
      HTTPD_RESP_USE_STRLEN
    );
  }

  uint8_t* buf = allocBuffer(JPEG_CAP);

  if (!buf)
    return httpd_resp_send_500(r);

  uint32_t id = 0;

  size_t length = copyJPEG(buf, id);

  esp_err_t rc;

  if (length) {
    httpd_resp_set_type(r, "image/jpeg");

    httpd_resp_set_hdr(
      r, "Cache-Control", "no-store"
    );

    rc = httpd_resp_send(
      r,
      reinterpret_cast<const char*>(buf),
      length
    );

  } else {
    httpd_resp_set_status(
      r, "503 Service Unavailable"
    );

    rc = httpd_resp_send(
      r,
      "Dang cho JPEG",
      HTTPD_RESP_USE_STRLEN
    );
  }

  free(buf);

  return rc;
}

// ======================================================
// 29. LIVESTREAM
// ======================================================

esp_err_t streamPage(httpd_req_t* r) {
  if (!jpegEnabled)
    return httpd_resp_send_500(r);

  uint8_t* buf = allocBuffer(JPEG_CAP);

  if (!buf)
    return httpd_resp_send_500(r);

  esp_err_t rc = httpd_resp_set_type(
    r,
    "multipart/x-mixed-replace;boundary=frame"
  );

  uint32_t previous = 0;
  uint32_t last = millis();

  while (rc == ESP_OK &&
         WiFi.status() == WL_CONNECTED) {

    touchViewer();

    uint32_t id = 0;

    size_t length = copyJPEG(buf, id);

    if (!length || id == previous) {
      if (millis() - last > 5000)
        break;

      vTaskDelay(pdMS_TO_TICKS(80));

      continue;
    }

    previous = id;
    last = millis();

    char header[100];

    int bytes = snprintf(
      header,
      sizeof(header),

      "\r\n--frame\r\n"
      "Content-Type: image/jpeg\r\n"
      "Content-Length: %u\r\n\r\n",

      unsigned(length)
    );

    rc = httpd_resp_send_chunk(
      r, header, bytes
    );

    if (rc == ESP_OK) {
      rc = httpd_resp_send_chunk(
        r,
        reinterpret_cast<const char*>(buf),
        length
      );
    }

    vTaskDelay(pdMS_TO_TICKS(20));
  }

  free(buf);

  if (rc == ESP_OK)
    httpd_resp_send_chunk(r, nullptr, 0);

  return rc;
}

// ======================================================
// 30. KHOI TAO WEB SERVER
// ======================================================

void addPage(httpd_handle_t server,
             const char* path,
             esp_err_t (*handler)(httpd_req_t*)) {

  httpd_uri_t uri = {};

  uri.uri = path;
  uri.method = HTTP_GET;
  uri.handler = handler;

  if (httpd_register_uri_handler(
        server, &uri
      ) != ESP_OK) {

    Serial.printf(
      "[WEB] Loi %s\n", path
    );
  }
}

void startWeb() {
  httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();

  cfg.server_port = 80;
  cfg.stack_size = 8192;

  if (!web) {
    if (httpd_start(&web, &cfg) == ESP_OK) {

      addPage(web, "/", homePage);
      addPage(web, "/jpg", jpgPage);
      addPage(web, "/status", statusPage);

      Serial.println("[WEB] Port 80 OK");

    } else {
      web = nullptr;
    }
  }

  cfg.server_port = 81;
  cfg.ctrl_port++;

  if (!stream) {
    if (httpd_start(&stream, &cfg) == ESP_OK) {

      addPage(stream, "/stream", streamPage);

      Serial.println("[WEB] Stream OK");

    } else {
      stream = nullptr;
    }
  }
}

// ======================================================
// 31. IN LINK CAMERA
// ======================================================

void printLinks() {
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("[WIFI] Chua ket noi");
    return;
  }

  String ip = WiFi.localIP().toString();

  Serial.println();
  Serial.println("==========================");

  Serial.print("WiFi: ");
  Serial.println(WiFi.SSID());

  Serial.print("MAC: ");
  Serial.println(WiFi.macAddress());

  Serial.print("Channel: ");
  Serial.println(WiFi.channel());

  if (web) {
    Serial.printf(
      "Camera: http://%s/\n", ip.c_str()
    );

    Serial.printf(
      "Status: http://%s/status\n", ip.c_str()
    );
  }

  if (stream) {
    Serial.printf(
      "Stream: http://%s:81/stream\n",
      ip.c_str()
    );
  }

  Serial.println("==========================");
}

// ======================================================
// 32. SETUP
// ======================================================

void setup() {
  Serial.begin(115200);
  delay(300);

  Serial.println(
    "===== ESP32 CAM V8 SMART LEARNING ====="
  );

  setCpuFrequencyMhz(240);

  if (!initCamera()) {
    Serial.println("[ERROR] Camera");

    for (;;) delay(1000);
  }

  // JPEG Core 0
  jpegEnabled = initJPEG();

  // Chi ket noi WIFI
  WiFi.mode(WIFI_STA);
  WiFi.persistent(false);
  WiFi.setSleep(false);
  WiFi.setAutoReconnect(true);

  WiFi.begin(WIFI_NAME, WIFI_PASS);

  // Vision Core 1
  if (xTaskCreatePinnedToCore(
        visionTask,
        "Vision",
        8192,
        nullptr,
        2,
        nullptr,
        1
      ) != pdPASS) {

    Serial.println("[ERROR] VisionTask");

    for (;;) delay(1000);
  }

  Serial.println("[VISION] CORE 1 OK");
}

// ======================================================
// 33. LOOP WIFI + ESP-NOW + DEBUG
// ======================================================

void loop() {
  static bool wasConnected = false;

  static uint32_t wifiAt = 0;
  static uint32_t radioAt = 0;
  static uint32_t webAt = 0;
  static uint32_t printAt = 0;

  uint32_t now = millis();

  bool connected =
    WiFi.status() == WL_CONNECTED;

  portENTER_CRITICAL(&mux);

  netConnected = connected;

  if (!connected && wasConnected) {
    command = Command{};
    commandAt = 0;
  }

  bool ready = radioOK;

  bool stuck =
    radioOK &&
    pending &&
    now - pendingAt > 1000;

  if (stuck)
    radioOK = false;

  portEXIT_CRITICAL(&mux);

  // Khoi phuc radio neu mat callback
  if (stuck) {
    esp_now_deinit();

    portENTER_CRITICAL(&mux);
    pending = false;
    portEXIT_CRITICAL(&mux);

    ready = false;
    radioAt = now;

    Serial.println("[ESP-NOW] Reinitialize");
  }

  if (connected && !wasConnected) {
    startWeb();
    printLinks();

    webAt = millis();
  }

  if (!connected && wasConnected) {
    Serial.println("[WIFI] Disconnected");
  }

  wasConnected = connected;

  if (!connected &&
      now - wifiAt >= 5000) {

    wifiAt = now;
    WiFi.reconnect();
  }

  if (connected &&
      !ready &&
      now - radioAt >= 1000) {

    radioAt = now;

    bool ok = initRadio();

    portENTER_CRITICAL(&mux);

    radioOK = ok;

    portEXIT_CRITICAL(&mux);
  }

  if (connected &&
      (!web || !stream) &&
      millis() - webAt >= 5000) {

    webAt = millis();
    startWeb();
  }

  if (now - printAt >= 1500) {
    printAt = now;

    portENTER_CRITICAL(&mux);

    Vision p = latest;
    Performance f = perf;

    uint32_t a = ack;
    uint32_t e = fail;

    portEXIT_CRITICAL(&mux);

    Serial.printf(
      "MODE=%u ZONE=%u FPS=%.1f "
      "CAP=%lu PROCESS=%.2f "
      "LINE=%u ERR=%d CONF=%u "
      "COMMIT=%d ACK=%lu FAIL=%lu\n",

      unsigned(p.mode),
      unsigned(p.zone),

      f.fps,

      (unsigned long)f.captureMs,
      f.processUs / 1000.0f,

      unsigned(p.detected),
      int(p.errorMilli),
      unsigned(p.confidence),

      bool(p.flags & FLAG_COMMIT),

      (unsigned long)a,
      (unsigned long)e
    );
  }

  if (Serial.available()) {
    char c = Serial.read();

    if (c == 'I' || c == 'i')
      printLinks();
  }

  delay(5);
}
