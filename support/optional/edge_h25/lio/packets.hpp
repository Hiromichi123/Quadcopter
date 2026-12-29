#pragma once
#include <cstdint>

// Little-endian x86_64 -> aarch64. No simulated vehicle pose in this protocol.
namespace mid {
constexpr int rate = 200, points = 20000;
constexpr uint64_t imu_ns = 5000000, scan_ns = 100000000;
struct Point {
  float x, y, z;
};
struct Sample {
  uint64_t time_ns;
  Point acc_g, gyro;
  uint32_t count, magic;
};
constexpr uint32_t signature = 0x4d494434;
static_assert(sizeof(Sample) == 40 && sizeof(Point) == 12);
} // namespace mid
