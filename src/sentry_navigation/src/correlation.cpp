#include "sentry/correlation.hpp"
#include <dlfcn.h>
#include <stdexcept>
#ifdef SENTRY_CUDA
#include "search_ptx.hpp"
#endif

namespace sentry {
#ifdef SENTRY_CUDA
// Only the stable driver ABI is required. No CUDA runtime, system install or
// CUDA context is needed in CPU mode. Release all resources on partial failure.
struct Correlation::Cuda {
  using Ptr = unsigned long long;
  void* lib = nullptr;
  void* context = nullptr;
  void* module = nullptr;
  void* kernel = nullptr;
  int device=0;
  Ptr field=0, points=0, offsets=0, output=0;
  size_t sizes[4]{};
  template<class... A> int call(const char* name,A... a) const {
    using Fn = int(*)(A...);
    const auto f = reinterpret_cast<Fn>(dlsym(lib,name));
    return f? f(a...) : -1;
  }
  template<class... A> void check(const char* name,A... a) const {
    const int rc=call(name,a...);
    if(rc) throw std::runtime_error(std::string(name)+" failed ("+std::to_string(rc)+")");
  }
  void initialize(){
    lib=dlopen("libcuda.so.1",RTLD_NOW|RTLD_LOCAL);
    if(!lib) throw std::runtime_error("libcuda.so.1 missing");
    check("cuInit",0u);
    check("cuDeviceGet",&device,0);
    check("cuDevicePrimaryCtxRetain",&context,device);
    check("cuCtxSetCurrent",context);
    check("cuModuleLoadData",&module,static_cast<const void*>(search_ptx));
    check("cuModuleGetFunction",&kernel,module,"correlate");
  }
  void reserve(Ptr& p,size_t i,size_t bytes,const void* data=nullptr){
    if(sizes[i]<bytes){
      if(p) check("cuMemFree_v2",p);
      p=0; sizes[i]=0;
      check("cuMemAlloc_v2",&p,bytes);
      sizes[i]=bytes;
    }
    if(data) check("cuMemcpyHtoD_v2",p,data,bytes);
  }
  void launch(const Volume& v,const std::vector<Voxel>& stations,const std::vector<Voxel>& rays,
              int headings,std::vector<int>& scores){
    static_assert(sizeof(Voxel)==12);
    check("cuCtxSetCurrent",context);
    reserve(field,0,v.scores.size(),v.scores.data());
    reserve(points,1,stations.size()*sizeof(Voxel),stations.data());
    reserve(offsets,2,rays.size()*sizeof(Voxel),rays.data());
    reserve(output,3,scores.size()*sizeof(int));
    int w=v.dims.x(),h=v.dims.y(),d=v.dims.z(),count=int(stations.size()),samples=int(rays.size())/headings;
    void* args[]={&field,&points,&offsets,&output,&w,&h,&d,&count,&samples};
    check("cuLaunchKernel",kernel,unsigned((count+127)/128),unsigned(headings),1u,128u,1u,1u,0u,
          static_cast<void*>(nullptr),args,static_cast<void**>(nullptr));
    check("cuMemcpyDtoH_v2",static_cast<void*>(scores.data()),output,scores.size()*sizeof(int));
  }
  ~Cuda(){
    if(context){
      call("cuCtxSetCurrent",context);
      for(Ptr p:{field,points,offsets,output}) if(p) call("cuMemFree_v2",p);
      if(module) call("cuModuleUnload",module);
      call("cuDevicePrimaryCtxRelease_v2",device);
    }
    if(lib) dlclose(lib);
  }
};
#else
struct Correlation::Cuda {};
#endif
Correlation::Correlation(bool use_cuda):backend("cpu") {
  if(!use_cuda) return;
#ifdef SENTRY_CUDA
  try {
    cuda=std::make_unique<Cuda>();
    cuda->initialize();
    backend="cuda";
  } catch(const std::exception& e) {
    reason=e.what(); cuda.reset();
  }
#else
  reason="CUDA search disabled at build time";
#endif
}
Correlation::~Correlation()=default;

std::vector<int> Correlation::run(const Volume& v,const std::vector<Voxel>& stations,
                                 const std::vector<Voxel>& rays,int headings) {
  if(headings<=0 || rays.empty() || rays.size()%headings || stations.empty())
    throw std::invalid_argument("empty or incomplete search");
  int count=int(stations.size()),samples=int(rays.size())/headings;
  std::vector<int> scores(size_t(headings)*count);
#ifdef SENTRY_CUDA
  if(cuda) {
    try {
      cuda->launch(v,stations,rays,headings,scores);
      return scores;
    } catch(const std::exception& e) {
      reason=e.what();
      cuda.reset(); backend="cpu";
    }
  }
#endif
  const int w=v.dims.x(),h=v.dims.y(),d=v.dims.z();
#ifdef _OPENMP
#pragma omp parallel for schedule(static) num_threads(6)
#endif
  for(int k=0;k<headings;++k){
    for(int i=0;i<count;++i){
      const auto p=stations[i];
      int total=0;
      for(int j=k*samples;j<(k+1)*samples;++j){
        const auto r=rays[j];
        const int x=p.x+r.x,y=p.y+r.y,z=p.z+r.z;
        if(unsigned(x)<unsigned(w) && unsigned(y)<unsigned(h) && unsigned(z)<unsigned(d))
          total+=v.scores[x+w*(y+h*z)];
      }
      scores[k*count+i]=total;
    }
  }
  return scores;
}
}  // namespace sentry
