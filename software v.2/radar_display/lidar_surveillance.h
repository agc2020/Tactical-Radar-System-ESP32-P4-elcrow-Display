#pragma once

#include <stdint.h>
#include <string.h>
#include <math.h>

// Fixed horizontal sensor, distances in mm. No Arduino/LVGL dependency.
// All calls belong to the UI task (under its LVGL lock).
namespace surveillance {
static const int BUCKETS = 720;
static const int MAX_TARGETS = 12;
static const uint32_t CAPTURE_MS = 2000;
static const uint32_t SAMPLE_MAX_AGE_MS = 250;
static const uint32_t TARGET_HOLD_MS = 600;
static const uint16_t MIN_CHANGE_MM = 250;
static const float RELATIVE_CHANGE = 0.04f;
static const int MIN_CLUSTER_POINTS = 3;

struct Sample {
  uint16_t distanceMm;
  uint8_t intensity;
  uint32_t lastSeenMs;
};

struct Target {
  float xMm, yMm; // LiDAR coordinates: x = sin(angle), y = cos(angle)
  uint32_t lastSeenMs;
  bool valid;
};

enum State { IDLE, CAPTURING, READY, INSUFFICIENT_REFERENCE };

inline int angleBucket(uint16_t angleHundredths) {
  return ((angleHundredths + 25U) / 50U) % BUCKETS;
}

class Detector {
 public:
  Detector() : state_(IDLE), startedMs_(0), lastProcessMs_(0), validBins_(0) {
    memset(reference_, 0, sizeof(reference_));
    memset(capture_, 0, sizeof(capture_));
    resetEvidence();
  }

  void beginCapture(uint32_t now) {
    state_ = CAPTURING;
    startedMs_ = now;
    validBins_ = 0;
    memset(reference_, 0, sizeof(reference_));
    memset(capture_, 0, sizeof(capture_));
    resetEvidence();
  }

  void stop() { state_ = IDLE; resetEvidence(); }
  State state() const { return state_; }
  uint16_t reference(int b) const { return reference_[b]; }
  int validBins() const { return validBins_; }
  const Target &target(int i) const { return targets_[i]; }
  bool active(int i, uint32_t now) const {
    return targets_[i].valid && now - targets_[i].lastSeenMs <= TARGET_HOLD_MS;
  }
  int targetCount(uint32_t now) const {
    int count = 0;
    for (int i = 0; i < MAX_TARGETS; ++i) if (active(i, now)) ++count;
    return count;
  }

  void update(const Sample *samples, uint32_t now) {
    if (state_ == CAPTURING) {
      for (int b = 0; b < BUCKETS; ++b) {
        const Sample &s = samples[b];
        if (!fresh(s, now) || s.lastSeenMs == observedMs_[b] ||
            uint32_t(s.lastSeenMs - startedMs_) > uint32_t(now - startedMs_)) continue;
        observedMs_[b] = s.lastSeenMs;
        CaptureBin &c = capture_[b];
        if (c.count == 255) continue;
        if (c.count == 0) { c.low = s.distanceMm; c.high = s.distanceMm; }
        if (s.distanceMm < c.low) c.low = s.distanceMm;
        if (s.distanceMm > c.high) c.high = s.distanceMm;
        c.sum += s.distanceMm;
        ++c.count;
      }
      if (now - startedMs_ >= CAPTURE_MS) finishCapture(samples, now);
      return;
    }
    if (state_ != READY || now - lastProcessMs_ < 100) return;
    lastProcessMs_ = now;

    // Repeated observations, rather than repeated render frames, confirm a change.
    for (int b = 0; b < BUCKETS; ++b) {
      candidate_[b] = false;
      const Sample &s = samples[b];
      if (!fresh(s, now)) { evidence_[b] = 0; continue; }
      uint16_t background = reference_[b];
      if (!background) { evidence_[b] = 0; continue; }
      // Neighbour minimum avoids false targets at wall/object edges.
      for (int offset = -2; offset <= 2; ++offset) {
        const uint16_t d = reference_[(b + offset + BUCKETS) % BUCKETS];
        if (d && d < background) background = d;
      }
      const float tolerance = fmaxf(MIN_CHANGE_MM, background * RELATIVE_CHANGE);
      const bool foreground = s.distanceMm + tolerance < background;
      if (s.lastSeenMs != observedMs_[b]) {
        if (s.lastSeenMs - observedMs_[b] > SAMPLE_MAX_AGE_MS) evidence_[b] = 0;
        observedMs_[b] = s.lastSeenMs;
        if (foreground) { if (evidence_[b] < 3) ++evidence_[b]; }
        else evidence_[b] = 0;
      }
      candidate_[b] = foreground && evidence_[b] >= 3;
    }
    memset(matched_, 0, sizeof(matched_));

    // Begin after a gap: a cluster crossing 359.5/0 degrees stays one target.
    int start = 0;
    for (int b = 0; b < BUCKETS; ++b) {
      if (!candidate_[b]) { start = (b + 1) % BUCKETS; break; }
    }
    float sumX = 0, sumY = 0, previousX = 0, previousY = 0;
    int points = 0, lastStep = -10;
    uint32_t newestAge = SAMPLE_MAX_AGE_MS;
    for (int step = 0; step < BUCKETS; ++step) {
      const int b = (start + step) % BUCKETS;
      if (!candidate_[b]) continue;
      const float a = b * (3.14159265358979323846f / 360.0f);
      const float x = sinf(a) * samples[b].distanceMm;
      const float y = cosf(a) * samples[b].distanceMm;
      const float dx = x - previousX, dy = y - previousY;
      const float joinMm = 350.0f + 0.02f * samples[b].distanceMm;
      if (points && (step - lastStep > 3 || dx*dx + dy*dy > joinMm*joinMm)) {
        emit(sumX, sumY, points, now - newestAge, now);
        points = 0; sumX = sumY = 0; newestAge = SAMPLE_MAX_AGE_MS;
      }
      sumX += x; sumY += y; ++points;
      const uint32_t age = now - samples[b].lastSeenMs;
      if (age < newestAge) newestAge = age;
      previousX = x; previousY = y; lastStep = step;
    }
    emit(sumX, sumY, points, now - newestAge, now);
  }

 private:
  struct CaptureBin { uint32_t sum; uint16_t low, high; uint8_t count; };
  State state_;
  uint32_t startedMs_, lastProcessMs_;
  int validBins_;
  uint16_t reference_[BUCKETS];
  CaptureBin capture_[BUCKETS];
  uint32_t observedMs_[BUCKETS];
  uint8_t evidence_[BUCKETS];
  bool candidate_[BUCKETS], matched_[MAX_TARGETS];
  Target targets_[MAX_TARGETS];

  static bool fresh(const Sample &s, uint32_t now) {
    return s.lastSeenMs != 0 && s.distanceMm != 0 &&
           now - s.lastSeenMs <= SAMPLE_MAX_AGE_MS;
  }
  void resetEvidence() {
    memset(observedMs_, 0, sizeof(observedMs_));
    memset(evidence_, 0, sizeof(evidence_));
    memset(candidate_, 0, sizeof(candidate_));
    memset(matched_, 0, sizeof(matched_));
    memset(targets_, 0, sizeof(targets_));
    lastProcessMs_ = 0;
  }
  void finishCapture(const Sample *samples, uint32_t now) {
    for (int b = 0; b < BUCKETS; ++b) {
      const CaptureBin &c = capture_[b];
      if (c.count < 3 || !fresh(samples[b], now)) continue;
      const uint16_t mean = uint16_t(c.sum / c.count);
      // Moving objects during capture leave unstable bins unknown.
      if (c.high - c.low > fmaxf(150.0f, mean * 0.03f)) continue;
      reference_[b] = mean;
      ++validBins_;
    }
    state_ = validBins_ >= 180 ? READY : INSUFFICIENT_REFERENCE;
    resetEvidence();
  }
  void emit(float sumX, float sumY, int count, uint32_t seenMs, uint32_t now) {
    if (count < MIN_CLUSTER_POINTS) return;
    const float x = sumX / count, y = sumY / count;
    const float gate = 700.0f;
    float bestDistance = gate * gate;
    int best = -1;
    for (int i = 0; i < MAX_TARGETS; ++i) {
      if (matched_[i] || !active(i, now)) continue;
      const float dx = x - targets_[i].xMm, dy = y - targets_[i].yMm;
      if (dx*dx + dy*dy < bestDistance) { best = i; bestDistance = dx*dx + dy*dy; }
    }
    if (best < 0) {
      for (int i = 0; i < MAX_TARGETS; ++i) {
        if (!matched_[i] && !active(i, now)) { best = i; break; }
      }
    }
    if (best >= 0) {
      targets_[best] = { x, y, seenMs, true };
      matched_[best] = true;
    }
  }
};
} // namespace surveillance
