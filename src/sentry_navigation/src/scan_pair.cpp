#include "sentry/scan_pair.hpp"
#include "sentry/localizer.hpp"
#include <array>
#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>
#include <nanoflann.hpp>

namespace sentry {
namespace {
struct Points {
  const Cloud& points;
  size_t kdtree_get_point_count() const {return points.size();}
  float kdtree_get_pt(size_t i,size_t j) const {return points[i][j];}
  template<class Box> bool kdtree_get_bbox(Box&) const {return false;}
};
using Tree=nanoflann::KDTreeSingleIndexAdaptor<nanoflann::L2_Simple_Adaptor<float,Points>,Points,3,uint32_t>;
using M6=Eigen::Matrix<double,6,6>;
using V6=Eigen::Matrix<double,6,1>;

std::vector<V3> normals(const Tree& tree,const Cloud& cloud,bool strict=false){
  std::vector<V3> result(cloud.size(),V3::Zero());
  constexpr size_t k=8;
  for(size_t j=0;j<cloud.size();++j){
    uint32_t indexes[k];float distances[k];
    const float radius=strict?.42f:.32f;
    if(tree.knnSearch(cloud[j].data(),k,indexes,distances)!=k || distances[k-1]>radius*radius) continue;
    V3 sum=V3::Zero();
    Eigen::Matrix3d cov=Eigen::Matrix3d::Zero();
    for(uint32_t i:indexes){
      const V3 v=(cloud[i]-cloud[j]).cast<double>();
      sum+=v;
      cov.noalias()+=v*v.transpose();
    }
    cov.noalias()-=(sum*sum.transpose())/k;
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(cov);
    if(solver.info()!=Eigen::Success) continue;
    const auto& a=solver.eigenvalues();
    if(a[1]<(strict?.003:.001) || a[0]>(strict?.012:.085)*a[1]) continue;
    result[j]=solver.eigenvectors().col(0);
  }
  return result;
}
}

std::optional<Q> exposureLevel(const Cloud& scan,double joint){
  if(scan.size()<350 || !std::isfinite(joint)) return {};
  const Q rotation=mount(joint).q;
  Cloud nearby;
  nearby.reserve(scan.size());
  for(const auto& p:scan){
    if(!p.allFinite()) return {};
    if(p.squaredNorm()<.8*.8 || p.squaredNorm()>14.*14.) continue;
    nearby.push_back(p);
  }
  // One large planar patch can itself be a ramp. This is a starting
  // direction for a full six-axis search, never a gravity measurement.
  const Cloud points=sampleScan(nearby,.055,3600);
  if(points.size()<320) return {};
  const Points data{points};
  const Tree tree(3,data,nanoflann::KDTreeSingleIndexAdaptorParams(12));
  const auto surface=normals(tree,points,true);
  constexpr int n=19;
  std::array<int,n*n> bins{};
  std::vector<std::pair<V2,V2>> faces;
  for(size_t i=0;i<surface.size();++i){
    V3 up=rotation*surface[i];
    if(std::abs(up.z())<.92) continue;
    if(up.z()<0.) up=-up;
    const V2 xy=(rotation*points[i].cast<double>()).head<2>();
    if(xy.norm()<.8) continue;
    faces.emplace_back(up.head<2>(),xy);
    const int u=9+int(std::round(20.*up.x())),v=9+int(std::round(20.*up.y()));
    ++bins[n*u+v];
  }
  if(faces.size()<48) return {};
  const int mode=std::max_element(bins.begin(),bins.end())-bins.begin();
  V2 mean=.05*V2(mode/n-9,mode%n-9);
  for(int step=0;step<4;++step){
    V2 sum=V2::Zero(),lo=V2::Constant(100.),hi=-lo;
    double weights=0.;
    int count=0;
    for(const auto& [normal,p]:faces){
      const double d2=(normal-mean).squaredNorm();
      if(d2>.065*.065) continue;
      const double w=1./(1.+d2/(.037*.037));
      sum+=normal*w;weights+=w;
      lo=lo.cwiseMin(p);hi=hi.cwiseMax(p);
      ++count;
    }
    if(count<40 || count*3<int(faces.size()) || (hi-lo).norm()<1.25) return {};
    mean=sum/weights;
  }
  if(mean.norm()>.36) return {};
  const double z=std::sqrt(1.-mean.squaredNorm());
  return Q(1.+z,mean.y(),-mean.x(),0.).normalized();
}

AxisFit wallAxes(const Cloud& scan,const Q& rotation){
  AxisFit result;
  if(scan.size()<80) return result;
  const Points points{scan};
  const Tree tree(3,points,nanoflann::KDTreeSingleIndexAdaptorParams(12));
  const auto surface=normals(tree,scan,true);
  std::vector<std::pair<double,V2>> angles;
  const auto r=rotation.toRotationMatrix();
  constexpr double degree=kPi/180.;
  for(size_t i=0;i<scan.size();++i){
    if(surface[i].isZero()) continue;
    const V3 n=r*surface[i];
    if(std::abs(n.z())>=.11) continue;
    const V2 p=(r*scan[i].cast<double>()).head<2>();
    if(p.squaredNorm()<.75*.75) continue;
    ++result.vertical;
    const double a=std::remainder(std::atan2(n.y(),n.x()),kPi/2.);
    if(std::abs(a)<=6.*degree) angles.emplace_back(a,p);
  }
  if(angles.size()<32) return result;
  // Local vertical faces of long, orthogonal field structures provide
  // direction independently of their imprecise positions on the drawing.
  auto middle=angles.begin()+angles.size()/2;
  std::nth_element(angles.begin(),middle,angles.end(),
                  [](const auto& a,const auto& b){return a.first<b.first;});
  double error=middle->first;
  for(int step=0;step<4;++step){
    double sum=0,weight=0;
    for(const auto& e:angles){
      const double d=(e.first-error)/(1.25*degree);
      const double w=1./(1.+d*d);
      weight+=w;sum+=w*e.first;
    }
    error=sum/weight;
  }
  V2 lo=V2::Constant(100),hi=-lo;
  std::vector<int> tiles;
  for(const auto& [a,p]:angles) if(std::abs(a-error)<1.60*degree){
    ++result.inliers;
    lo=lo.cwiseMin(p);hi=hi.cwiseMax(p);
    tiles.push_back(256*int(std::floor(p.x()/.38))+int(std::floor(p.y()/.38)));
  }
  std::sort(tiles.begin(),tiles.end());
  result.tiles=std::unique(tiles.begin(),tiles.end())-tiles.begin();
  result.span=tiles.empty()?0.:(hi-lo).norm();
  result.error=error;
  return result;
}

static PairMatch solvePair(const Cloud& last,const Pose& reference,
                           const Cloud& scan,const Pose& initial,bool assess_horizontal,
                           bool anchor){
  PairMatch out;
  out.pose=initial;
  if(last.size()<100 || scan.size()<100) return out;
  const Points points{last};
  const Tree tree(3,points,nanoflann::KDTreeSingleIndexAdaptorParams(12));
  const auto surface=normals(tree,last);
  const Pose start=reference.inverse()*initial;
  Pose current=start;
  M6 observed;
  // Permit slow convergence along a weak axis for the bidirectional
  // brake check only. Keep ordinary odometry's iteration budget.
  const int iterations=!anchor?22:assess_horizontal?12:7;
  bool converged=false;
  std::array<Pose,4> tail;
  for(int it=0;it<iterations;++it){
    const auto rotation=current.q.toRotationMatrix();
    M6 h=M6::Zero();
    V6 b=V6::Zero();
    double squared=0.;
    int pairs=0;
    for(const auto& v:scan){
      const V3 d=rotation*v.cast<double>(),p=d+current.p;
      const Eigen::Vector3f query=p.cast<float>();
      uint32_t i;float dist;
      if(tree.knnSearch(query.data(),1,&i,&dist)!=1 || dist>(it<2?.28*.28:.18*.18)) continue;
      const auto& n=surface[i];
      if(n.isZero())continue;
      const double e=n.dot(p-last[i].cast<double>());
      const double weight=1./(1.+e*e/(it<2?.0036:.000625)+dist/.0324);
      V6 j;j.head<3>()=n;j.tail<3>()=d.cross(n);
      h.selfadjointView<Eigen::Lower>().rankUpdate(j,weight);
      b.noalias()-=weight*e*j;
      if(std::abs(e)<.06){squared+=e*e;++pairs;}
    }
    out.pairs=pairs;
    out.support=double(pairs)/scan.size();
    out.residual=pairs?std::sqrt(squared/pairs):1.;
    const Eigen::Matrix3d r=reference.q.toRotationMatrix();
    const Eigen::Matrix3d spatial=r*h.topLeftCorner<3,3>().selfadjointView<Eigen::Lower>()*r.transpose();
    out.planar=.5*(spatial(0,0)+spatial(1,1)-
                      std::hypot(spatial(0,0)-spatial(1,1),2.*spatial(1,0)))/scan.size();
    if(assess_horizontal) observed=h.selfadjointView<Eigen::Lower>();
    if(pairs<65 || it+1==iterations) break;
    // Always damp the numerical step. Regularize the solution towards
    // the start only if the start was a measured prior. A deliberately
    // perturbed seed would otherwise pull the fit along its weak axis.
    h.diagonal().head<3>().array()+=2.;
    h.diagonal().tail<3>().array()+=15.;
    if(anchor){
      b.head<3>()+=2.*(start.p-current.p);
      const Q err=start.q*current.q.conjugate();
      b.tail<3>()+=30.*std::copysign(1.,err.w())*err.vec();
    }
    const V6 delta=h.ldlt().solve(b);
    if(!delta.allFinite() || delta.norm()>.30) {out.pairs=0;break;}
    current.p+=delta.head<3>();
    current.q=(expQ(delta.tail<3>())*current.q).normalized();
    if(delta.squaredNorm()<1.e-9){converged=true;break;}
    if(!anchor){
      // The nearest index can alternate between two nearly coincident
      // returns. Require the entire last four iterates to agree to
      // 1 mm and 0.5 mrad, not just one small step or a net change.
      tail[it%tail.size()]=current;
      if(it>=int(tail.size())-1){
        bool compact=true;
        for(size_t i=1;i<tail.size();++i) for(size_t j=0;j<i;++j)
          if((tail[i].p-tail[j].p).squaredNorm()>=1.e-6 ||
              tail[i].q.angularDistance(tail[j].q)>=.0005) compact=false;
        if(compact){converged=true;break;}
      }
    }
  }
  if(!anchor && !converged) return {};
  out.pose=reference*current;
  if(assess_horizontal && out.valid()){
    // Use the unregularized normal matrix. The prior used for the ICP
    // update must not manufacture evidence in a featureless corridor.
    Eigen::LDLT<M6> factor(observed);
    if(factor.info()==Eigen::Success && factor.vectorD().minCoeff()>1.e-6){
      Eigen::Matrix<double,6,2> directions=Eigen::Matrix<double,6,2>::Zero();
      directions.topRows<3>()=reference.q.toRotationMatrix().topRows<2>().transpose();
      const Eigen::Matrix2d cov=directions.transpose()*factor.solve(directions);
      const double worst=.5*(cov.trace()+std::hypot(cov(0,0)-cov(1,1),2.*cov(1,0)));
      if(worst>0. && std::isfinite(worst)) out.horizontal_info=1./worst;
    }
  }
  return out;
}

PairMatch registerPair(const Cloud& last,const Pose& reference,
                       const Cloud& scan,const Pose& initial,bool assess_horizontal){
  return solvePair(last,reference,scan,initial,assess_horizontal,true);
}

PairMatch unanchoredPair(const Cloud& last,const Pose& reference,
                         const Cloud& scan,const Pose& initial){
  return solvePair(last,reference,scan,initial,true,false);
}
} // namespace sentry
