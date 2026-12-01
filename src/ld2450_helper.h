/*
 * ld2450_helper.h — minimal HLK-LD2450 24 GHz mmWave radar frame parser
 *
 * The LD2450 reports up to 3 targets as X/Y coordinates (millimetres) in a
 * 30-byte UART frame at 256000 bps, 8N1:
 *
 *   AA FF 03 00 | t1 (8B) | t2 (8B) | t3 (8B) | 55 CC
 *
 *   per target:  X (2B) | Y (2B) | speed (2B) | distance resolution (2B)
 *   X, Y and speed are sign-magnitude: bit15 = 1 means negative,
 *   bits 14..0 are the magnitude.
 *
 * Coordinate system (sensor looking forward, sensor at origin):
 *   X = lateral offset, positive to the right,   unit mm
 *   Y = distance ahead, positive away            unit mm
 *
 * So the bearing of a target relative to the sensor's forward axis is
 * atan2(X, Y) — that is the pan offset for a turret whose pan axis is mounted
 * along the sensor's vertical axis.
 *
 * Header-only and dependency-free (Arduino `Stream` only) so it can be used
 * from main.cpp or unit-tested on a PC with a fake Stream.
 *
 * License: MIT
 */

#pragma once

#include <Arduino.h>
#include <math.h>

namespace ld2450 {

constexpr uint32_t kBaud = 256000;
constexpr size_t kTargetCount = 3;
constexpr size_t kTargetBytes = 8;
constexpr size_t kFrameLen = 4 + kTargetCount * kTargetBytes + 2;  // 30
constexpr uint8_t kHeader[4] = {0xAA, 0xFF, 0x03, 0x00};
constexpr uint8_t kTail0 = 0x55;
constexpr uint8_t kTail1 = 0xCC;

struct Target {
  bool valid = false;         // a target is present in this slot
  int16_t x_mm = 0;           // lateral offset, + right
  int16_t y_mm = 0;           // forward distance, + away
  int16_t speed_cms = 0;      // radial speed, + approaching
  uint16_t resolution_mm = 0; // distance resolution reported by the sensor
};

struct Frame {
  Target targets[kTargetCount];
  uint32_t stampMs = 0;
};

// Sign-magnitude decode used by every 2-byte field of the protocol.
inline int16_t decodeSigned(uint8_t lo, uint8_t hi) {
  uint16_t raw = (uint16_t)lo | ((uint16_t)hi << 8);
  int16_t magnitude = (int16_t)(raw & 0x7FFF);
  return (raw & 0x8000) ? (int16_t)(-magnitude) : magnitude;
}

// Bearing of a target in degrees, 0 = straight ahead, + = right.
// Returns NAN when the target sits exactly on the sensor.
inline float bearingDeg(const Target &t) {
  if (!t.valid) return NAN;
  if (t.x_mm == 0 && t.y_mm == 0) return NAN;
  return atan2f((float)t.x_mm, (float)t.y_mm) * 180.0f / (float)PI;
}

// Map a target bearing onto the pan servo angle, given the pan angle that
// corresponds to the sensor's forward axis (90 deg = straight ahead).
inline float panAngleFor(const Target &t, float panCenterDeg = 90.0f) {
  float bearing = bearingDeg(t);
  if (isnan(bearing)) return NAN;
  return panCenterDeg + bearing;
}

// Optional tilt estimate from range: a very small elevation angle keeps the
// target in frame at typical room distances. Not used unless you enable it.
inline float tiltHintDeg(const Target &t, float tiltCenterDeg = 90.0f,
                         float heightMm = 300.0f) {
  if (!t.valid || t.y_mm <= 0) return NAN;
  if (heightMm <= 0) return tiltCenterDeg;
  return tiltCenterDeg - atan2f(heightMm, (float)t.y_mm) * 180.0f / (float)PI;
}

// Nearest valid target in a frame, or an invalid Target when the frame is empty.
inline Target nearestTarget(const Frame &f) {
  Target best;
  long bestDist = -1;
  for (size_t i = 0; i < kTargetCount; i++) {
    const Target &t = f.targets[i];
    if (!t.valid) continue;
    long d = (long)t.x_mm * t.x_mm + (long)t.y_mm * t.y_mm;
    if (bestDist < 0 || d < bestDist) {
      bestDist = d;
      best = t;
    }
  }
  return best;
}

// Streaming parser: feed bytes, get whole frames out.
class Parser {
 public:
  void begin(Stream &serial) { serial_ = &serial; }

  // Drains the serial port and returns true when at least one frame was
  // decoded (the most recent one is written to `out`).
  bool poll(Frame &out) {
    if (!serial_) return false;
    bool got = false;
    while (serial_->available() > 0) {
      uint8_t b = (uint8_t)serial_->read();
      if (feedByte(b, out)) got = true;
    }
    return got;
  }

  // Push one byte into the state machine.
  bool feedByte(uint8_t byte, Frame &out) {
    if (len_ < kFrameLen) {
      buf_[len_++] = byte;
    } else {
      // Should not happen (frames are consumed at kFrameLen), but recover.
      len_ = 0;
      buf_[len_++] = byte;
    }

    // Resynchronise on the header whenever the start of the buffer is wrong.
    if (len_ >= 4) {
      while (len_ >= 4 && !headerAt(0)) {
        memmove(buf_, buf_ + 1, len_ - 1);
        len_--;
      }
    }

    if (len_ < kFrameLen) return false;

    bool ok = parseInto(buf_, out);
    len_ = 0;  // frames are fixed length; start fresh for the next one
    return ok;
  }

 private:
  static bool headerAt(const uint8_t *p) {
    return p[0] == kHeader[0] && p[1] == kHeader[1] && p[2] == kHeader[2] &&
           p[3] == kHeader[3];
  }

  bool headerAt(size_t offset) const {
    if (offset + 4 > len_) return false;
    return headerAt(buf_ + offset);
  }

  static bool parseInto(const uint8_t *raw, Frame &out) {
    if (!headerAt(raw)) return false;
    if (raw[kFrameLen - 2] != kTail0 || raw[kFrameLen - 1] != kTail1) return false;

    out.stampMs = millis();
    for (size_t i = 0; i < kTargetCount; i++) {
      const uint8_t *p = raw + 4 + i * kTargetBytes;
      Target &t = out.targets[i];
      t.x_mm = decodeSigned(p[0], p[1]);
      t.y_mm = decodeSigned(p[2], p[3]);
      t.speed_cms = decodeSigned(p[4], p[5]);
      t.resolution_mm = (uint16_t)((uint16_t)p[6] | ((uint16_t)p[7] << 8));
      // An all-zero slot means "no target"; Y <= 0 is not a usable position.
      t.valid = !(t.x_mm == 0 && t.y_mm == 0);
    }
    return true;
  }

  Stream *serial_ = nullptr;
  uint8_t buf_[kFrameLen];
  size_t len_ = 0;
};

}  // namespace ld2450
