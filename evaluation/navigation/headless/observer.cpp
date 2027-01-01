// Only for the fixed set of scripted vehicles in a single demo world.
// Configure one original odometry plugin per model, but pass the immutable
// PostUpdate snapshot to all of them from a single Gazebo system.
#include <gz/plugin/Loader.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/System.hh>
#include <sdf/Element.hh>
#include <memory>
#include <stdexcept>
#include <vector>

namespace rm27_demo {
using namespace gz::sim;
using Readers = std::vector<std::weak_ptr<ISystemPostUpdate>>;

// Configure runs on the simulation thread between iterations. Store the
// group in the dispatcher, so restarting a world cannot reuse its readers.
static std::weak_ptr<Readers> current;

class Dispatcher final : public System, public ISystemConfigure, public ISystemPostUpdate {
  std::shared_ptr<Readers> readers;
public:
  void Configure(const Entity &, const std::shared_ptr<const sdf::Element> &,
                 EntityComponentManager &, EventManager &) override {
    if (!current.expired()) throw std::runtime_error("multiple shuttle dispatchers");
    readers = std::make_shared<Readers>();
    current = readers;
  }

  void PostUpdate(const UpdateInfo &info, const EntityComponentManager &ecm) override {
    for (const auto &entry : *readers)
      if (auto reader = entry.lock()) reader->PostUpdate(info, ecm);
  }
};

class Reader final : public System, public ISystemConfigure {
  gz::plugin::Loader loader;
  std::shared_ptr<ISystemPostUpdate> reader;
public:
  void Configure(const Entity &entity, const std::shared_ptr<const sdf::Element> &sdf,
                 EntityComponentManager &ecm, EventManager &events) override {
    const auto group = current.lock();
    if (!group) throw std::runtime_error("shuttle dispatcher missing");
    const auto library = sdf->Get<std::string>("observer_library");
    if (loader.LoadLib(library).empty()) throw std::runtime_error("cannot load " + library);
    auto plugin = loader.Instantiate("rm_27_stimulation::GroundTruthOdometrySystem");
    if (!plugin) throw std::runtime_error("missing frozen odometry plugin");
    auto *config = plugin->QueryInterface<ISystemConfigure>();
    reader = plugin->QueryInterfaceSharedPtr<ISystemPostUpdate>();
    if (!config || !reader) throw std::runtime_error("unexpected odometry plugin interfaces");
    config->Configure(entity, sdf, ecm, events);
    group->push_back(reader);
  }
};
}
GZ_ADD_PLUGIN(rm27_demo::Dispatcher, gz::sim::System, gz::sim::ISystemConfigure,
              gz::sim::ISystemPostUpdate)
GZ_ADD_PLUGIN(rm27_demo::Reader, gz::sim::System, gz::sim::ISystemConfigure)
