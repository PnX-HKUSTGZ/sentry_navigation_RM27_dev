#pragma once
#include "sentry/world.hpp"
#include <memory>

namespace sentry {
struct Correlation {
  struct Voxel {int x,y,z;};
  struct Cuda;
  std::unique_ptr<Cuda> cuda;
  std::string backend, reason;
  explicit Correlation(bool use_cuda);
  ~Correlation();
  // Output is [yaw][station]. Each value is an integer, so the CPU and
  // CUDA paths are exactly comparable even for ties and edge cells.
  std::vector<int> run(const Volume& volume,const std::vector<Voxel>& stations,
                       const std::vector<Voxel>& rays,int headings);
};
}  // namespace sentry
