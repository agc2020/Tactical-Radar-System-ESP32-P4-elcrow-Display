#pragma once

#include <math.h>

// Screen coordinates: x right, y down. Positive rotation is clockwise.
// This only changes the view; sensor/reference coordinates remain untouched.
namespace map_view {
static constexpr float kPi = 3.14159265358979323846f;
static constexpr float MIN_RANGE_MM = 2000.0f;
static constexpr float MAX_RANGE_MM = 50000.0f;
static constexpr float MIN_FINGER_DISTANCE_PX = 40.0f;

struct Point { float x, y; };
struct View { float rangeMm, angleDeg, originX, originY; };

constexpr float boundedRange(float range) {
  return range < MIN_RANGE_MM ? MIN_RANGE_MM :
         range > MAX_RANGE_MM ? MAX_RANGE_MM : range;
}

// GT911's point order can change. Treat the finger segment as unoriented,
// preventing a 180-degree jump when the two reported points swap places.
constexpr float shortRotation(float angle) {
  return angle > kPi/2.0f ? angle - kPi : angle < -kPi/2.0f ? angle + kPi : angle;
}

// Keep the same map location under the moving finger midpoint while scaling
// and rotating. The actual clamped scale must be used at the zoom limits.
constexpr Point anchoredOrigin(Point origin, Point previousCenter, Point center,
                               float scale, float cosAngle, float sinAngle) {
  return Point{
    center.x + scale * (cosAngle*(origin.x-previousCenter.x) - sinAngle*(origin.y-previousCenter.y)),
    center.y + scale * (sinAngle*(origin.x-previousCenter.x) + cosAngle*(origin.y-previousCenter.y))
  };
}

class Gestures {
 public:
  void reset() { previousCount_ = 0; }

  bool update(const Point *points, int count, View &view) {
    if (count < 1 || count > 2) { reset(); return false; }
    if (count != previousCount_) {
      remember(points, count);
      return false; // Rebase when adding/removing a finger; never jump.
    }

    Point previousCenter = previous_[0];
    Point center = points[0];
    float range = view.rangeMm;
    float rotation = 0.0f;
    if (count == 2) {
      previousCenter = {(previous_[0].x+previous_[1].x)*0.5f,
                        (previous_[0].y+previous_[1].y)*0.5f};
      center = {(points[0].x+points[1].x)*0.5f, (points[0].y+points[1].y)*0.5f};
      const float oldX = previous_[1].x - previous_[0].x;
      const float oldY = previous_[1].y - previous_[0].y;
      const float newX = points[1].x - points[0].x;
      const float newY = points[1].y - points[0].y;
      const float oldDistance = sqrtf(oldX*oldX + oldY*oldY);
      const float newDistance = sqrtf(newX*newX + newY*newY);
      if (oldDistance >= MIN_FINGER_DISTANCE_PX && newDistance >= MIN_FINGER_DISTANCE_PX) {
        range = boundedRange(view.rangeMm * oldDistance / newDistance);
        rotation = shortRotation(atan2f(oldX*newY - oldY*newX, oldX*newX + oldY*newY));
      }
    }

    const Point origin = anchoredOrigin({view.originX, view.originY}, previousCenter,
        center, view.rangeMm / range, cosf(rotation), sinf(rotation));
    const bool changed = origin.x != view.originX || origin.y != view.originY ||
                         range != view.rangeMm || rotation != 0.0f;
    view.originX = origin.x;
    view.originY = origin.y;
    view.rangeMm = range;
    if (rotation != 0.0f) {
      view.angleDeg = fmodf(view.angleDeg + rotation*180.0f/kPi, 360.0f);
      if (view.angleDeg < 0.0f) view.angleDeg += 360.0f;
    }
    remember(points, count);
    return changed;
  }

 private:
  int previousCount_ = 0;
  Point previous_[2] = {};
  void remember(const Point *points, int count) {
    previousCount_ = count;
    for (int i = 0; i < count; ++i) previous_[i] = points[i];
  }
};
} // namespace map_view
