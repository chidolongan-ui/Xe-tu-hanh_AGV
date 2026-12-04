#pragma once
#include <Arduino.h>
#include <esp_camera.h>

// AGV V8.4: canh bao vat can sang/rong trong anh grayscale QQVGA.
// Khong phai mo hinh AI nhan dang vat the, khong uoc luong khoang cach.
// Camera phai lap co dinh va nhin thay vung phia truoc xe.
namespace AGVObstacle {
constexpr uint32_t VISION_MAGIC = 0x4C494E39;
constexpr uint8_t OBSTACLE = 0x40;
constexpr int W = 160, H = 120;
constexpr int X0 = 32, X1 = 128;  // [X0,X1)
constexpr int Y0 = 60, Y1 = 116;  // [Y0,Y1)
constexpr int ROW_STEP = 4;
constexpr int MIN_BRIGHT = 110;
constexpr int MIN_CONTRAST = 45;
constexpr int MIN_WIDE = 44;
constexpr int MIN_OVERLAP = 28;
constexpr int MIN_ROWS = 4;
constexpr int CLEAR_FRAMES = 3;

inline bool validFrame(const camera_fb_t* fb) {
  return fb && fb->buf && fb->width == W && fb->height == H &&
         fb->format == PIXFORMAT_GRAYSCALE && fb->len >= W * H;
}

inline bool wideObject(const camera_fb_t* fb) {
  // Uoc luong do sang nen bang median mau o 2 mep anh.
  unsigned hist[256] = {};
  unsigned samples = 0;
  for (int y = Y0; y < Y1; y += 4) {
    for (int x = 4; x < 28; x += 4) {
      ++hist[fb->buf[y * W + x]]; ++samples;
    }
    for (int x = 132; x < 156; x += 4) {
      ++hist[fb->buf[y * W + x]]; ++samples;
    }
  }
  unsigned acc = 0;
  int floorLight = 0;
  for (; floorLight < 255; ++floorLight) {
    acc += hist[floorLight];
    if (acc * 2 >= samples) break;
  }
  int threshold = max(MIN_BRIGHT, floorLight + MIN_CONTRAST);
  // Neu anh qua sang, khong the phan biet nen/vat: canh bao bao thu.
  if (threshold > 255) return true;

  int consecutive = 0, prevL = 0, prevR = 0;
  for (int y = Y0; y < Y1; y += ROW_STEP) {
    int bestL = 0, bestR = -1, start = -1;
    for (int x = X0; x <= X1; ++x) {
      bool bright = false;
      if (x < X1) {
        int a = (int(fb->buf[(y-1)*W+x]) +
                 int(fb->buf[y*W+x]) +
                 int(fb->buf[(y+1)*W+x])) / 3;
        bright = a >= threshold;
      }
      if (bright && start < 0) start = x;
      if (!bright && start >= 0) {
        if (x-start > bestR-bestL+1) {
          bestL = start; bestR = x-1;
        }
        start = -1;
      }
    }
    if (bestR-bestL+1 < MIN_WIDE) {
      consecutive = 0; continue;
    }
    int overlap = min(bestR, prevR)-max(bestL, prevL)+1;
    consecutive = (consecutive && overlap >= MIN_OVERLAP)
                ? consecutive+1 : 1;
    prevL = bestL; prevR = bestR;
    if (consecutive >= MIN_ROWS) return true;
  }
  return false;
}

// Goi 1 lan / frame, SAU detect() va TRUOC sendVision()/ve overlay.
// P la struct Vision V8 (co magic, flags). Giu nguyen cac truong khac.
template<class P>
inline void apply(P& packet, const camera_fb_t* fb) {
  static bool blocked = true;
  static int clearFrames = 0;
  if (!validFrame(fb) || wideObject(fb)) {
    blocked = true; clearFrames = 0;
  } else {
    if (clearFrames < CLEAR_FRAMES) ++clearFrames;
    if (clearFrames >= CLEAR_FRAMES) blocked = false;
  }
  packet.magic = VISION_MAGIC;
  packet.flags = uint8_t((packet.flags & ~OBSTACLE) |
                         (blocked ? OBSTACLE : 0));
  if (!validFrame(fb)) packet.flags &= uint8_t(~0x10); // READY=0
}
} // namespace AGVObstacle
