#pragma once

#include <pybind11/numpy.h>

#include <cmath>
#include <cstdint>
#include <random>
#include <unordered_map>
#include <vector>

// One independent observation per scan. A full revolution in a fixed position
// doesn't multiply memory or turn a single moving return into a static wall.
class Voxels {
  struct Sample {
    float x = 0, y = 0, z = 0;
    uint32_t scan = 0, hits = 0;
  };
  std::unordered_map<uint64_t, Sample> cells_;
  // Reservoir sampling gives every mapped voxel equal preview probability.
  // Element addresses survive unordered_map rehashing. No entries are erased.
  std::vector<const Sample*> display_;
  std::minstd_rand random_{42};
  static constexpr size_t display_limit_ = 65000;
  uint32_t scan_ = 0;
  static constexpr size_t limit_ = 1600000;

 public:
  Voxels() = default;
  Voxels(const Voxels&) = delete;
  Voxels& operator=(const Voxels&) = delete;
  void add(
      const pybind11::array_t<float, pybind11::array::c_style | pybind11::array::forcecast>& points) {
    auto a = points.unchecked<2>();
    if (a.shape(1) != 3) throw std::invalid_argument("expected XYZ");
    pybind11::gil_scoped_release release;
    ++scan_;
    for (int i = 0; i < a.shape(0); ++i) {
      float x = a(i, 0), y = a(i, 1), z = a(i, 2);
      if (!(std::abs(x) < 38.f && std::abs(y) < 38.f && z > -3.f && z < 5.f)) continue;
      auto code = [](float f) { return uint64_t(2048 + int(std::floor(f / .03f))); };
      auto& c = cells_[(code(x) << 24) + (code(y) << 12) + code(z)];
      if (c.scan == scan_) continue;
      if (cells_.size() > limit_) throw std::length_error("map voxel budget exceeded");
      if (!c.hits) {
        if (display_.size() < display_limit_)
          display_.push_back(&c);
        else {
          const size_t replace = std::uniform_int_distribution<size_t>(0, cells_.size() - 1)(random_);
          if (replace < display_limit_) display_[replace] = &c;
        }
      }
      c.scan = scan_;
      ++c.hits;
      c.x += (x - c.x) / c.hits;
      c.y += (y - c.y) / c.hits;
      c.z += (z - c.z) / c.hits;
    }
  }
  size_t size() const { return cells_.size(); }
  pybind11::array_t<float> preview() const {
    pybind11::array_t<float> result({static_cast<int>(display_.size()), 3});
    auto a = result.mutable_unchecked<2>();
    int i = 0;
    for (const auto* c : display_) {
      a(i, 0) = c->x;
      a(i, 1) = c->y;
      a(i++, 2) = c->z;
    }
    return result;
  }
  pybind11::array_t<float> points(uint32_t hits) const {
    int n = 0;
    for (auto& it : cells_) n += it.second.hits >= hits;
    pybind11::array_t<float> result({n, 3});
    auto a = result.mutable_unchecked<2>();
    int i = 0;
    for (auto& it : cells_) {
      auto& c = it.second;
      if (c.hits < hits) continue;
      a(i, 0) = c.x;
      a(i, 1) = c.y;
      a(i++, 2) = c.z;
    }
    return result;
  }
};
