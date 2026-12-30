#include "sentry/world.hpp"
#include <nlohmann/json.hpp>
#include <opencv2/imgproc.hpp>

namespace sentry {
void World::reservePerimeter(){
  int left=w,right=-1,lower=h,upper=-1;
  for(int i=0;i<w*h;++i) if(!terrain[i].blocked){
    left=std::min(left,i%w); right=std::max(right,i%w);
    lower=std::min(lower,i/w); upper=std::max(upper,i/w);
  }
  // The visual returns may extend over the field edge. Leave one
  // registration cell and one raster cell, based entirely on this
  // prior's resolution and support, in the four outermost directions.
  perimeter.resize(w*h);
  for(int i=0;i<w*h;++i)
    perimeter[i]=i%w<left+2 || i%w>right-2 || i/w<lower+2 || i/w>upper-2;
}

void World::distances() {
  cv::Mat input(h,w,CV_8UC1);
  for(int i=0;i<w*h;++i) input.data[i]=excluded(i)?0:1;
  clearance.resize(w*h);
  cv::Mat result(h,w,CV_32FC1,clearance.data());
  cv::distanceTransform(input,result,cv::DIST_L2,cv::DIST_MASK_PRECISE);
  for(auto& c:clearance) c*=res;
}

World::World(const Path& folder) {
  using json=nlohmann::json;
  const auto m=json::parse(std::ifstream(folder/"terrain.json"));
  const auto vec=[](const json& a)->V2{return V2(a.at(0).get<double>(),a.at(1).get<double>());};
  w=m.at("width"); h=m.at("height"); res=m.at("resolution"); origin=vec(m.at("origin"));
  mode=m.at("mode");
  if(m.at("version")!=1 || m.at("frame")!="map" || w<1 || w>2000 || h<1 || h>2000 ||
     !(res>0 && res<1)) throw std::runtime_error("unsupported terrain metadata");
  terrain=readBinary<Cell>(folder/"terrain.bin",w*h);
  for(const auto& c:terrain)
    if(!std::isfinite(c.z+c.headroom+c.slope+c.blocked)) throw std::runtime_error("nonfinite terrain");
  for(const auto& g:m.at("gates"))
    gates.push_back({vec(g.at("center")),vec(g.at("axis")),g.at("length"),g.at("width"),
                     g.at("floor"),g.at("clearance"),g.value("face_spacing",0.)});
  reservePerimeter();
  distances();
  auto& v=volume;
  const auto& s=m.at("surfaces");
  v.res=s.at("resolution");
  for(int i=0;i<3;++i){
    v.origin[i]=s.at("origin").at(i);
    v.dims[i]=s.at("size").at(i);
  }
  if((v.dims.array()<=0).any() || (v.dims.array()>1000).any() ||
     v.dims.prod()>50000000 || !(v.res>0.) || s.at("count").get<size_t>()>2000000)
    throw std::runtime_error("bad volume");
  v.planes=readBinary<Plane>(folder/"planes.bin",s.at("count"));
  v.nearest=readBinary<int32_t>(folder/"nearest.bin",v.dims.prod());
  v.scores=readBinary<uint8_t>(folder/"scores.bin",v.dims.prod());
  for(int i:v.nearest) if(i < -1 || i>=int(v.planes.size())) throw std::runtime_error("bad plane id");
  measurePassages();
}

void World::measurePassages(){
  for(auto& gate:gates){
    // Estimate the wall-to-wall distance from the current navigation prior.
    // Raster inflation makes "width" too narrow to infer a missing jamb.
    std::vector<float> sides[2];
    std::vector<float> rails[2][2];
    for(const auto& plane:volume.planes){
      const V3 point=plane.point().cast<double>();
      const V2 xy=point.head<2>();
      const double u=gate.lateral(xy),s=gate.along(xy),h=point.z()-gate.floor;
      if(std::abs(std::abs(u)-gate.width*.5)>.148) continue;
      // Compare to the local running surface in the centre of the lane.
      // The top of a landing may itself be at the height of a low wall.
      int i=cell(gate.center+s*gate.axis);
      if(i>=0 && !terrain[i].blocked){
        const double rise=point.z()-terrain[i].z;
        if(rise>.062 && rise<.243) rails[s>0][u>0].push_back(std::abs(s));
      }
      if(h<.067 || h>.224 || std::abs(s)>gate.length*.5+.22) continue;
      sides[u>0].push_back(std::abs(u));
    }
    for(int direction=0;direction<2;++direction){
      // End the restricted lane where the pair of parallel walls ends.
      // A lone wall may continue along the whole field. Bridge small gaps
      // from the decimated prior but never merge distant structures.
      double end=std::numeric_limits<double>::infinity();
      for(auto& rail:rails[direction]) std::sort(rail.begin(),rail.end());
      for(int side=0;side<2;++side){
        const auto& rail=rails[direction][side];
        const auto& opposite=rails[direction][1-side];
        // A missing run of planes on one face is not a wall end if
        // the terrain still contains both continuous edges and the
        // opposite rail has independent 3D returns throughout the gap.
        const auto supported=[&](double a,double b){
          if(opposite.empty()) return false;
          // These are plane centres, not the edges of their occupied
          // cells. Count up to half a cell at each end when *both*
          // fragments have depth. A lone return at the far end cannot
          // extend the lane. Still check the entire interval below.
          constexpr double max_hole=.40;
          if(b-a>max_hole){
            const double cell_span=std::min(res,.05);
            if(b-a>max_hole+cell_span) return false;
            const auto witness=[&](double lo,double hi){
              const auto it=std::lower_bound(rail.begin(),rail.end(),lo);
              return it!=rail.end() && *it<=hi;
            };
            if(!witness(a-.12,a-.5*cell_span) ||
               !witness(b+.5*cell_span,b+.12)) return false;
          }
          const V2 lateral=normal(gate.axis);
          for(double s=a+.25*res;s<b;s+=.5*res){
            const auto other=std::lower_bound(opposite.begin(),opposite.end(),s-.12);
            if(other==opposite.end() || *other>s+.12) return false;
            const V2 lane=gate.center+(direction?s:-s)*gate.axis;
            const int i=cell(lane);
            if(i<0 || terrain[i].blocked) return false;
            for(double sign:{-1.,1.}){
              bool solid=false;
              for(double offset:{-.5*res,0.,.5*res,res,1.5*res}){
                int j=cell(lane+sign*(gate.width*.5+offset)*lateral);
                if(j>=0 && terrain[j].blocked){solid=true;break;}
              }
              if(!solid) return false;
            }
          }
          return true;
        };
        double last=.5*gate.length;
        for(float s:rail){
          if(s-last>.235 && !supported(last,s)) break;
          last=std::max(last,double(s));
        }
        end=std::min(end,last);
      }
      (direction?gate.plus_wall:gate.minus_wall)=end;
    }
    if(gate.face_spacing>0 || std::min(sides[0].size(),sides[1].size())<3) continue;
    double distance=0;
    bool supported=true;
    for(auto& v:sides){
      auto edge=v.begin()+v.size()/5;
      std::nth_element(v.begin(),edge,v.end());
      // A short jamb may have only three representatives in the decimated
      // prior. Never let one isolated point establish the missing face.
      if(v.size()<=4 && std::count_if(v.begin(),v.end(),[&](float u){
           return std::abs(u-*edge)<.026;
         })<2) supported=false;
      distance+=*edge;
    }
    if(supported && distance>=gate.width-.035 && distance<gate.width+.135){
      gate.face_spacing=distance;
      gate.sparse_span=std::min(sides[0].size(),sides[1].size())<=4;
    }
  }
}
}  // namespace sentry
