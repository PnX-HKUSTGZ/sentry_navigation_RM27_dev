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
  const Volume* resident=nullptr;
  template<class... A> int call(const char* name,A... a) const {
    using Fn = int(*)(A...);
    const auto f = reinterpret_cast<Fn>(dlsym(lib,name));
    return f? f(a...) : -1;
  }
  template<class... A> void check(const char* name,A... a) const {
    const int rc=call(name,a...);
    if(rc) throw std::runtime_error(std::string(name)+" failed ("+std::to_string(rc)+")");
  }
  void initialize(const Volume* fixed){
    lib=dlopen("libcuda.so.1",RTLD_NOW|RTLD_LOCAL);
    if(!lib) throw std::runtime_error("libcuda.so.1 missing");
    check("cuInit",0u);
    check("cuDeviceGet",&device,0);
    check("cuDevicePrimaryCtxRetain",&context,device);
    check("cuCtxSetCurrent",context);
    check("cuModuleLoadData",&module,static_cast<const void*>(search_ptx));
    check("cuModuleGetFunction",&kernel,module,"correlate");
    if(fixed && !fixed->scores.empty()){
      reserve(field,0,fixed->scores.size(),fixed->scores.data());
      resident=fixed;
    }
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
    if(&v!=resident){
      resident=nullptr;
      reserve(field,0,v.scores.size(),v.scores.data());
    }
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
Correlation::Correlation(bool use_cuda,[[maybe_unused]] const Volume* fixed):backend("cpu") {
  if(!use_cuda) return;
#ifdef SENTRY_CUDA
  try {
    cuda=std::make_unique<Cuda>();
    cuda->initialize(fixed);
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
  // Adjacent search stations share a row and floor height in the coarse
  // map. Sum these hypotheses together instead of checking y and z at
  // every cell. Rays outside the map contribute zero, as on the GPU.
  // Small holes in the stride-two grid are cheaper to scan than to
  // split. Only scatter scores into the original candidate indices.
  struct Line {int begin,end,span;};
  std::vector<Line> lines;
  int max_span=1;
  int min_z=stations.front().z,max_z=min_z;
  for(int i=0;i<count;){
    const auto p=stations[i];
    min_z=std::min(min_z,p.z);
    max_z=std::max(max_z,p.z);
    int end=i+1;
    while(end<count){
      const auto q=stations[end];
      const int stride=q.x-stations[end-1].x;
      if(q.y!=p.y || q.z!=p.z || stride<2 || stride>20 || stride%2) break;
      ++end;
    }
    const int span=1+(stations[end-1].x-p.x)/2;
    lines.push_back({i,end,span});
    max_span=std::max(max_span,span);
    i=end;
  }
#ifdef _OPENMP
#pragma omp parallel for schedule(static) num_threads(6)
#endif
  for(int k=0;k<headings;++k){
    // Integer sums are order-independent. Remove only rays that miss
    // every occupied floor, then restrict each row to its valid y range.
    std::vector<Voxel> ordered(rays.begin()+k*samples,rays.begin()+(k+1)*samples);
    std::erase_if(ordered,[&](Voxel r){return r.z+max_z<0 || r.z+min_z>=d;});
    std::sort(ordered.begin(),ordered.end(),[](Voxel a,Voxel b){
      return a.y!=b.y?a.y<b.y:a.z!=b.z?a.z<b.z:a.x<b.x;
    });
    std::vector<int> row(max_span);
    int last_y=0;
    auto begin_ray=ordered.begin(),end_ray=ordered.end();
    for(const auto& line:lines){
      const auto p=stations[line.begin];
      std::fill_n(row.begin(),line.span,0);
      if(!line.begin || last_y!=p.y){
        const auto below=[](Voxel a,int y){return a.y<y;};
        begin_ray=std::lower_bound(ordered.begin(),ordered.end(),-p.y,below);
        end_ray=std::lower_bound(begin_ray,ordered.end(),h-p.y,below);
        last_y=p.y;
      }
      for(auto it=begin_ray;it!=end_ray;++it){
        const auto r=*it;
        const int y=p.y+r.y,z=p.z+r.z;
        if(unsigned(z)>=unsigned(d)) continue;
        const int x=p.x+r.x;
        if(x>=w || x+2*(line.span-1)<0) continue;
        // 0 <= x + 2*u < w, including odd offsets and clipped boundaries.
        const int first=std::max(0,(1-x)/2);
        const int last=std::min(line.span,(w+1-x)/2);
        const auto* values=v.scores.data()+w*(y+h*z);
#ifdef _OPENMP
#pragma omp simd
#endif
        for(int u=first;u<last;++u) row[u]+=values[x+2*u];
      }
      for(int i=line.begin;i<line.end;++i)
        scores[k*count+i]=row[(stations[i].x-p.x)/2];
    }
  }
  return scores;
}
}  // namespace sentry
