#pragma once
#include "sentry/common.hpp"

namespace sentry {
struct Cell { float z, headroom, slope, blocked; };
struct Gate {
  V2 center, axis;
  double length, width, floor, clearance;
  double face_spacing=0; // measured jamb spacing, separate from conservative grid width
  // Distances along -axis and +axis, measured independently. length is
  // only the roof depth. The side walls may extend much farther.
  double minus_wall=0,plus_wall=0;
  bool sparse_span=false;  // One jamb has very few supporting prior returns.
  double extent(double side) const {return std::max(.5*length,side<0?minus_wall:plus_wall);}
  bool confined(const V2& p,double pad) const {
    const double d=along(p);
    return std::abs(d)<extent(d)+pad && std::abs(lateral(p))<.5*width;
  }
  double lateral(const V2& p) const {return (p-center).dot(normal(axis));}
  double along(const V2& p) const {return (p-center).dot(axis);}
};
struct Plane {
  float p[3], n[3], weight;
  Eigen::Map<const Eigen::Vector3f> point() const {return Eigen::Map<const Eigen::Vector3f>(p);}
  Eigen::Map<const Eigen::Vector3f> direction() const {return Eigen::Map<const Eigen::Vector3f>(n);}
};
struct Volume {
  V3 origin;
  Eigen::Vector3i dims;
  double res;
  std::vector<Plane> planes;
  std::vector<int32_t> nearest;
  std::vector<uint8_t> scores;
  int lookup(const V3& p) const {
    const auto v = ((p-origin)/res).eval();
    if((v.array()<0).any() || (v.array()>=dims.cast<double>().array()).any()) return -1;
    return int(v.x())+dims.x()*(int(v.y())+dims.y()*int(v.z()));
  }
  const Plane* near(const V3& p) const {
    const int i=lookup(p);
    if(i<0 || nearest[i]<0) return nullptr;
    return &planes[nearest[i]];
  }
};

struct World {
  World() = default;
  explicit World(const Path& folder);
  V2 origin;
  int w=0,h=0;
  double res=0;
  std::string mode;
  std::vector<Cell> terrain;
  std::vector<float> clearance;
  std::vector<Gate> gates;
  Volume volume;
  int index(int x,int y) const {return x<0||x>=w||y<0||y>=h?-1:x+w*y;}
  int cell(const V2& p) const {
    const V2 v=(p-origin)/res;
    if(!(v.x()>=0 && v.x()<w && v.y()>=0 && v.y()<h)) return -1;
    // Plane coordinates such as origin + 199*res can round to 198.99999...
    // when a one-cell drawing shift is applied. Use a consistent half-open
    // convention without moving points outside the validated world.
    return std::min(w-1,int(v.x()+1.e-10))+w*std::min(h-1,int(v.y()+1.e-10));
  }
  V2 center(int i) const {return origin+res*V2(i%w+.5,i/w+.5);}
  double clear(const V2& p) const {const int i=cell(p); return i<0?0:clearance[i];}
  // Floor coverage in a supplied drawing is not evidence that a vehicle
  // can touch its outer edge. This mask is separate from measured cells.
  std::vector<uint8_t> perimeter;
  void reservePerimeter();
  bool excluded(int i) const {
    return i<0 || i>=w*h || terrain[i].blocked || (!perimeter.empty() && perimeter[i]);
  }
  void distances();
  void measurePassages();
};
}  // namespace sentry
