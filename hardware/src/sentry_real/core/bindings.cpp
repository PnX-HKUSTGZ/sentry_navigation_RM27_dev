#include <pybind11/eigen.h>
#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <opencv2/core.hpp>

#include "sentry/localizer.hpp"
#include "sentry/face_motion.hpp"
#include "sentry/planner.hpp"
#include "voxels.hpp"

namespace py = pybind11;
using namespace sentry;
using Points = py::array_t<float, py::array::c_style | py::array::forcecast>;
using XYZW = Eigen::Vector4d;
using Dynamic = Eigen::Matrix<double, Eigen::Dynamic, 5, Eigen::RowMajor>;

namespace {
Q rotation(const XYZW& q) {
  if (!q.allFinite() || std::abs(q.norm() - 1.) > .005) throw std::invalid_argument("bad quaternion");
  return Q(q.normalized());
}

Cloud cloud(const Points& points) {
  auto a = points.unchecked<2>();
  if (a.shape(1) != 3 || a.shape(0) > 250000) throw std::invalid_argument("bad scan dimensions");
  Cloud scan;
  scan.reserve(a.shape(0));
  for (int i = 0; i < a.shape(0); ++i) scan.emplace_back(a(i, 0), a(i, 1), a(i, 2));
  return scan;
}

py::dict describe(const Match& m) {
  py::dict d;
  d["p"] = m.pose.p;
  d["q"] = m.pose.q.coeffs();
  d["quality"] = m.quality;
  d["rmse"] = m.rmse;
  d["valid"] = m.valid();
  d["inliers"] = m.inliers;
  d["weak"] = m.weak_direction;
  d["matches"] = m.matches;
  return d;
}

PlannerConfig lockedConfig(double speed, double braking) {
  if (!(speed >= .02 && speed <= .6 && braking >= .05 && braking <= 1.))
    throw std::invalid_argument("invalid commissioning limits");
  // Keep route timing on the same scale as the low-speed field controller.
  PlannerConfig config;
  config.speed = config.approach_speed = speed;
  config.slope_speed = .58 * speed;
  config.braking = braking;
  config.spin_rate = 0.;
  config.sweep = false;
  config.gate_profile = false;
  return config;
}

struct Engine {
  World world;
  Localizer loc;
  Pose mount;
  double base_height;
  bool cuda;
  Planner planner;

  static World load(const std::string& directory) {
    World w(directory);
    if (w.mode != "real" || !w.gates.empty() || w.res < .029 || w.res > .081 || !w.origin.allFinite() ||
        !w.volume.origin.allFinite() || w.volume.planes.empty())
      throw std::invalid_argument("not a real, upright-only map");
    return w;
  }

  Engine(const std::string& folder, const V3& imu, bool gpu, double height, double speed, double braking)
      : world(load(folder)),
        loc(world, gpu),
        mount{imu, Q::Identity()},
        base_height(height),
        cuda(gpu),
        planner(world, lockedConfig(speed, braking)) {
    if (height != .080) throw std::invalid_argument("unsupported chassis height");
    if (!imu.allFinite() || imu.norm() > .75) throw std::invalid_argument("invalid IMU mount");
  }

  py::dict acquire(const Points& raw, const XYZW& q) {
    const auto scan = cloud(raw);
    const Q body = rotation(q);
    const Q level = rz(-yaw(body)) * body;
    SearchResult r;
    {
      py::gil_scoped_release release;
      // The logical IMU axes are already roll-compensated in the driver.
      // side=0 searches all traversable stations and all 120 headings.
      r = loc.acquireMounted(scan, mount, base_height, level, cuda, 0);
    }
    auto d = describe(r.best);
    d["confident"] = r.confident();
    d["reason"] = r.reason;
    d["alternative"] = r.alternative;
    d["sectors"] = r.support.sectors;
    d["backend"] = loc.backend();
    d["fallback"] = loc.fallback();
    d["hypotheses"] = r.hypotheses;
    d["ms"] = r.search_ms + r.refine_ms;
    return d;
  }

  py::dict refine(const Points& raw, const V3& p, const XYZW& q) {
    const auto scan = cloud(raw);
    const Pose guess{p, rotation(q)};
    if (!p.allFinite()) throw std::invalid_argument("invalid predicted position");
    Match m;
    RaySupport visibility;
    {
      py::gil_scoped_release release;
      auto sampled = sampleScan(scan, .06, 2400);
      m = loc.align(sampled, guess, false);
      if (m.valid()) visibility = loc.visibility(sampled, m.pose);
    }
    auto d = describe(m);
    d["visible"] = visibility.bearingDiversity() && !visibility.occluded();
    d["sectors"] = visibility.sectors;
    return d;
  }

  py::dict route(const V2& start, const V2& end, double heading, const Dynamic& obstacles) {
    if (!start.allFinite() || !end.allFinite() || !std::isfinite(heading) || !obstacles.allFinite() ||
        obstacles.rows() > 512)
      throw std::invalid_argument("invalid route inputs");
    std::vector<Track> tracks;
    for (int i = 0; i < obstacles.rows(); ++i) {
      Track o;
      o.id = i + 1;
      o.hits = 3;
      o.p = obstacles.row(i).head<2>();
      o.v = obstacles.row(i).segment<2>(2);
      o.radius = obstacles(i, 4);
      if (o.radius <= 0 || o.radius > 5 || o.p.norm() > 200 || o.v.norm() > 10)
        throw std::invalid_argument("invalid obstacle");
      tracks.push_back(o);
    }
    Plan plan;
    {
      py::gil_scoped_release release;
      if (!planner.poseClear(start, heading))
        plan.error = "START_BLOCKED";
      else if (!planner.poseClear(end, heading))
        plan.error = "GOAL_BLOCKED";
      else
        plan = planner.plan(start, end, tracks, 0., -1, heading, heading);
    }
    if (plan.crossing || plan.departure || plan.approach || plan.parked || plan.lane || plan.yielding ||
        (plan.valid() && (plan.points.back().p - end).norm() > .01)) {
      plan.points.clear();
      plan.error = "INCOMPLETE_PATH";
    }
    // V313 may price a manoeuvre that requires turning. The field control
    // contract only permits translation. Check every chord at the actual
    // lock angle, including the part from the current pose to the first point.
    bool level = true;
    V2 previous = start;
    for (const auto& point : plan.points) {
      if (!point.p.allFinite() || world.cell(point.p) < 0 ||
          !planner.fixedHeading(previous, point.p, heading)) {
        plan.error = "LOCKED_HEADING_BLOCKED";
        break;
      }
      if (std::abs(world.terrain[world.cell(point.p)].z - world.terrain[world.cell(start)].z) > .05)
        level = false;
      previous = point.p;
    }
    if (!plan.error.empty()) plan.points.clear();
    Eigen::MatrixXd result(plan.points.size(), 2);
    for (size_t i = 0; i < plan.points.size(); ++i) result.row(i) = plan.points[i].p;
    py::dict d;
    d["path"] = result;
    d["error"] = plan.error;
    d["level"] = level;
    return d;
  }
};
}  // namespace

PYBIND11_MODULE(_real_core, m) {
  m.attr("core_version") = SENTRY_CORE_VERSION;
#ifdef SENTRY_CUDA
  m.attr("cuda_search") = true;
#else
  m.attr("cuda_search") = false;
#endif
  cv::setNumThreads(2);
  // Only original returns from one unsplit component may provide face
  // evidence. The field controller uses it as an additional veto only.
  py::class_<FaceMotion>(m, "FaceMotion")
      .def(py::init<>())
      .def("observe", [](FaceMotion& self, const Points& xy, const V2& ego, double stamp) {
        auto a = xy.unchecked<2>();
        if (a.shape(1) != 2 || a.shape(0) > 24000 || !ego.allFinite() ||
            !std::isfinite(stamp) || stamp < 0.)
          throw std::invalid_argument("bad face observation");
        std::vector<V2> returns;
        returns.reserve(a.shape(0));
        for (int i = 0; i < a.shape(0); ++i) returns.emplace_back(a(i, 0), a(i, 1));
        const auto face = FaceProfile::measure(returns, ego);
        V2 normal = V2::Zero();
        if (face.axis >= 0) normal[face.axis] = face.sign;
        return self.advance(face, normal, stamp);
      });
  py::class_<Voxels>(m, "Voxels")
      .def(py::init<>())
      .def("add", &Voxels::add)
      .def("__len__", &Voxels::size)
      .def("points", &Voxels::points)
      .def("preview", &Voxels::preview);
  py::class_<Engine>(m, "Engine")
      .def(py::init<const std::string&, const V3&, bool, double, double, double>(),
           py::arg("directory"), py::arg("imu"), py::arg("gpu"), py::arg("base_height") = .080,
           py::arg("max_speed") = .25, py::arg("braking") = .40)
      .def("acquire", &Engine::acquire)
      .def("refine", &Engine::refine)
      .def("route", &Engine::route)
      .def("clear", [](Engine& e, const V2& a, const V2& b, double yaw) {
        return a.allFinite() && b.allFinite() && std::isfinite(yaw) &&
               e.planner.fixedHeading(a, b, yaw);
      });
}
