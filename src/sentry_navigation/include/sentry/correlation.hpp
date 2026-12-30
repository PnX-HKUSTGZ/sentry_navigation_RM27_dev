#pragma once
#include "sentry/world.hpp"
#include <memory>

namespace sentry {
struct Correlation {
  struct Voxel {int x,y,z;};
  struct Cuda;
  std::unique_ptr<Cuda> cuda;
  std::string backend, reason;
  // If supplied, the caller owns this immutable scoring volume throughout
  // the lifetime of the accelerator. General callers still upload per run.
  explicit Correlation(bool use_cuda,const Volume* fixed=nullptr);
  ~Correlation();
  // Output is [yaw][station]. Each value is an integer, so the CPU and
  // CUDA paths are exactly comparable even for ties and edge cells.
  std::vector<int> run(const Volume& volume,const std::vector<Voxel>& stations,
                       const std::vector<Voxel>& rays,int headings);
};
}  // namespace sentry
