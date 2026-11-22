#include "nav_sim_tools/scene.hpp"

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <optional>
#include <random>
#include <string_view>

#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/odometry.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/World.hh>
#include <gz/transport/Node.hh>

namespace warehouse::scene {

/** Move kinematic props on simulation time and publish evaluation-only world poses. */
class SceneSystem final : public gz::sim::System,
                          public gz::sim::ISystemConfigure,
                          public gz::sim::ISystemPreUpdate,
                          public gz::sim::ISystemPostUpdate {
public:
  void Configure(const gz::sim::Entity &world, const std::shared_ptr<const sdf::Element> &,
                 gz::sim::EntityComponentManager &, gz::sim::EventManager &) override {
    world_ = gz::sim::World(world);
    const char *enable = std::getenv("WAREHOUSE_DYNAMIC");
    enabled_ = enable && std::string_view(enable) == "true";
    const char *autostart = std::getenv("WAREHOUSE_DYNAMIC_AUTOSTART");
    requested_.store(autostart && std::string_view(autostart) == "true");
    const char *seed = std::getenv("WAREHOUSE_SEED");
    std::mt19937 rng(seed ? static_cast<unsigned>(std::strtoul(seed, nullptr, 10)) : 42U);
    start_delay_s_ = std::uniform_real_distribution<double>(2.0, 4.0)(rng);
    block_delay_s_ = std::uniform_real_distribution<double>(6.0, 12.0)(rng);
    moving_phase_ = std::uniform_real_distribution<double>(0.0, 6.283185307179586)(rng);
    block_x_m_ = std::uniform_real_distribution<double>(-0.05, 0.05)(rng);
    block_y_m_ = std::uniform_int_distribution<int>(0, 1)(rng) == 0 ? -1.0 : 1.0;
    node_.Subscribe("/warehouse/start_dynamics", &SceneSystem::start, this);
    robot_pub_ = node_.Advertise<gz::msgs::Odometry>("/warehouse/ground_truth/odom");
    moving_pub_ = node_.Advertise<gz::msgs::Odometry>("/warehouse/ground_truth/moving_box");
    blocker_pub_ = node_.Advertise<gz::msgs::Odometry>("/warehouse/ground_truth/blocking_box");
  }

  void PreUpdate(const gz::sim::UpdateInfo &info, gz::sim::EntityComponentManager &ecm) override {
    if (info.paused || !enabled_ || !requested_.load()) {
      return;
    }
    const double now = std::chrono::duration<double>(info.simTime).count();
    if (!epoch_s_) {
      epoch_s_ = now;
    }
    const double elapsed = now - *epoch_s_;
    if (elapsed >= start_delay_s_) {
      const double y = kMovingBox.y_m + 0.64 * std::sin(0.85 * elapsed + moving_phase_);
      position(kMovingBox, kMovingBox.x_m, y, ecm);
    }
    if (elapsed >= block_delay_s_ && !blocked_) {
      position(kBlockingBox, block_x_m_, block_y_m_, ecm);
      blocked_ = true;
    }
  }

  void PostUpdate(const gz::sim::UpdateInfo &info,
                  const gz::sim::EntityComponentManager &ecm) override {
    constexpr auto period = std::chrono::milliseconds(20);
    if (info.paused || info.simTime < next_publish_) {
      return;
    }
    next_publish_ = info.simTime + period;
    publish("turtlebot3_burger", robot_pub_, info, ecm);
    publish(kMovingBox.name, moving_pub_, info, ecm);
    publish(kBlockingBox.name, blocker_pub_, info, ecm);
  }

private:
  void start(const gz::msgs::Boolean &msg) {
    if (msg.data()) {
      requested_.store(true);
    }
  }

  void position(const Box &box, double x, double y, gz::sim::EntityComponentManager &ecm) const {
    const gz::sim::Model model(world_.ModelByName(ecm, std::string(box.name)));
    if (model.Valid(ecm)) {
      model.SetWorldPoseCmd(ecm, gz::math::Pose3d(x, y, box.height_m * 0.5, 0, 0, 0));
    }
  }

  void publish(std::string_view name, const gz::transport::Node::Publisher &publisher,
               const gz::sim::UpdateInfo &info, const gz::sim::EntityComponentManager &ecm) const {
    const auto entity = world_.ModelByName(ecm, std::string(name));
    if (entity == gz::sim::kNullEntity) {
      return;
    }
    const auto pose = gz::sim::worldPose(entity, ecm);
    const auto seconds = std::chrono::duration_cast<std::chrono::seconds>(info.simTime);
    const auto nanoseconds =
        std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime - seconds);
    gz::msgs::Odometry message;
    auto *header = message.mutable_header();
    header->mutable_stamp()->set_sec(seconds.count());
    header->mutable_stamp()->set_nsec(static_cast<int>(nanoseconds.count()));
    auto *frame = header->add_data();
    frame->set_key("frame_id");
    frame->add_value("warehouse_world");
    auto *child = header->add_data();
    child->set_key("child_frame_id");
    child->add_value(std::string(name));
    auto *position = message.mutable_pose()->mutable_position();
    position->set_x(pose.X());
    position->set_y(pose.Y());
    position->set_z(pose.Z());
    auto *orientation = message.mutable_pose()->mutable_orientation();
    orientation->set_x(pose.Rot().X());
    orientation->set_y(pose.Rot().Y());
    orientation->set_z(pose.Rot().Z());
    orientation->set_w(pose.Rot().W());
    publisher.Publish(message);
  }

  gz::sim::World world_{gz::sim::kNullEntity};
  gz::transport::Node node_;
  gz::transport::Node::Publisher robot_pub_;
  gz::transport::Node::Publisher moving_pub_;
  gz::transport::Node::Publisher blocker_pub_;
  std::atomic<bool> requested_{false};
  bool enabled_ = false;
  bool blocked_ = false;
  std::optional<double> epoch_s_;
  std::chrono::steady_clock::duration next_publish_{};
  double start_delay_s_ = 0.0;
  double block_delay_s_ = 0.0;
  double moving_phase_ = 0.0;
  double block_x_m_ = 0.0;
  double block_y_m_ = 0.0;
};

} // namespace warehouse::scene

GZ_ADD_PLUGIN(warehouse::scene::SceneSystem, gz::sim::System, gz::sim::ISystemConfigure,
              gz::sim::ISystemPreUpdate, gz::sim::ISystemPostUpdate)
GZ_ADD_PLUGIN_ALIAS(warehouse::scene::SceneSystem, "warehouse::scene::SceneSystem")
