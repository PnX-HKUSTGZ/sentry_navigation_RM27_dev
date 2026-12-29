// Header-free CUDA C++ for Clang's NVPTX backend. Keep the ABI in sync with
// Correlation::Voxel. All threads of a block read the same rotated scan.
struct Voxel { int x, y, z; };
extern "C" __attribute__((global)) void correlate(
    const unsigned char* __restrict__ field, const Voxel* __restrict__ stations,
    const Voxel* __restrict__ offsets, int* __restrict__ result,
    int w, int h, int d, int count, int samples) {
  const int i = __nvvm_read_ptx_sreg_ctaid_x()*__nvvm_read_ptx_sreg_ntid_x() +
                __nvvm_read_ptx_sreg_tid_x();
  const int heading = __nvvm_read_ptx_sreg_ctaid_y();
  if (i >= count) return;
  const Voxel p = stations[i];
  offsets += heading*samples;
  int score = 0;
  for (int j=0; j<samples; ++j) {
    const Voxel v = offsets[j];
    const int x = p.x+v.x, y = p.y+v.y, z = p.z+v.z;
    if (unsigned(x)<unsigned(w) && unsigned(y)<unsigned(h) && unsigned(z)<unsigned(d))
      score += field[x+w*(y+h*z)];
  }
  result[heading*count+i] = score;
}
