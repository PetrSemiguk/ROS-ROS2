// ConveyorPlugin: a moving belt with a feeder and a pick-zone stop, for the MuJoCo sorting cell.
//
// What it does (physics thread, before every step):
//   * feeder:  every cube body (name starts with "cube_", has a free joint) is a part in the
//              magazine. At start all of them are parked off-scene; then, while the belt runs and
//              the entry is clear, a random one is put on the belt at spawn_y with a random yaw.
//   * belt:    cubes resting on the belt are carried along +Y at belt_speed.
//   * stop:    when a cube on the belt reaches stop_y (the pick zone in the camera view) the whole
//              belt stops, like a photo-eye on a real line. Once the robot has lifted that cube
//              the belt starts again.
// ROS: std_msgs/Bool on /conveyor/enable turns the whole thing on/off (parameter autostart).

#include <algorithm>
#include <atomic>
#include <cmath>
#include <random>
#include <string>
#include <vector>

#include <mujoco/mujoco.h>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>

#include "mujoco_ros2_control_plugins/mujoco_ros2_control_plugins_base.hpp"

namespace ur5e_mujoco
{

class ConveyorPlugin : public mujoco_ros2_control_plugins::MuJoCoROS2ControlPluginBase
{
public:
  bool init(rclcpp::Node::SharedPtr node, const mjModel* model, mjData* /*data*/) override
  {
    node_ = node;
    model_ = model;
    speed_ = param("belt_speed", 0.15);         // m/s along +Y
    belt_x_ = param("belt_x", 0.5);             // belt centre line
    half_width_ = param("belt_half_width", 0.15);
    belt_top_ = param("belt_top", 0.20);
    belt_y_min_ = param("belt_y_min", -2.0);
    belt_y_max_ = param("belt_y_max", 2.0);
    spawn_y_ = param("spawn_y", -1.0);          // out of the camera view
    stop_y_ = param("stop_y", -0.15);           // pick zone: in the camera view, not under the waiting arm
    gap_ = param("spawn_gap", 0.6);             // min distance between parts on the belt
    jitter_ = param("spawn_x_jitter", 0.04);
    count_ = static_cast<int>(param<int64_t>("spawn_count", 0));  // 0 = every cube in the magazine
    const auto seed = param<int64_t>("seed", 0);                   // 0 = different order every run
    rng_.seed(seed ? static_cast<unsigned>(seed) : std::random_device{}());
    enabled_ = param<bool>("autostart", true);

    for (int b = 0; b < model->nbody; ++b)
    {
      const char* name = mj_id2name(model, mjOBJ_BODY, b);
      if (!name || std::string(name).rfind("cube_", 0) != 0 || model->body_jntnum[b] != 1 ||
          model->jnt_type[model->body_jntadr[b]] != mjJNT_FREE)
      {
        continue;
      }
      const int j = model->body_jntadr[b];
      parts_.push_back({ name, model->jnt_qposadr[j], model->jnt_dofadr[j] });
    }
    if (parts_.empty())
    {
      RCLCPP_ERROR(node_->get_logger(), "ConveyorPlugin: no free 'cube_*' bodies in the MJCF");
      return false;
    }
    if (count_ <= 0 || count_ > static_cast<int>(parts_.size()))
    {
      count_ = static_cast<int>(parts_.size());
    }
    enable_sub_ = node_->create_subscription<std_msgs::msg::Bool>(
        "/conveyor/enable", 10, [this](std_msgs::msg::Bool::ConstSharedPtr m) { enabled_ = m->data; });
    RCLCPP_INFO(node_->get_logger(),
                "ConveyorPlugin ready: %zu cubes in the magazine, feeding %d, belt %.2f m/s, stop at y=%.2f, %s",
                parts_.size(), count_, speed_, stop_y_, enabled_ ? "running" : "waiting for /conveyor/enable");
    return true;
  }

  void pre_step(mjData* d) override
  {
    if (!enabled_)
    {
      return;
    }
    if (!started_)
    {
      park_all(d);
      started_ = true;
    }

    // belt state: stopped while a part sits in the pick zone
    bool stop = false;
    double nearest_entry = 1e9;  // distance from spawn_y to the closest part on the belt
    for (auto& p : parts_)
    {
      p.on_belt = !p.parked && on_belt(d->qpos + p.qposadr);
      if (p.on_belt)
      {
        const double y = d->qpos[p.qposadr + 1];
        // hysteresis: once stopped, small pushes by the fingers must not restart the belt
        stop = stop || y >= (stopped_ ? stop_y_ - 0.05 : stop_y_);
        nearest_entry = std::min(nearest_entry, std::abs(y - spawn_y_));
      }
    }
    if (stop != stopped_)
    {
      stopped_ = stop;
      RCLCPP_INFO(node_->get_logger(), stop ? "conveyor: part in pick zone, belt stopped" : "conveyor: belt running");
    }

    if (!stopped_)
    {
      // carry the parts: horizontal velocity = belt, no spin around Z; gravity/contacts keep Z
      for (auto& p : parts_)
      {
        if (p.on_belt)
        {
          mjtNum* v = d->qvel + p.dofadr;
          v[0] = 0.0;
          v[1] = speed_;
          v[5] = 0.0;
        }
      }
      // feeder: next part when the entry is clear
      if (spawned_ < count_ && nearest_entry > gap_)
      {
        spawn(d);
      }
    }
  }

  void on_reset(mjData* /*data*/) override
  {
    started_ = false;
    stopped_ = false;
    spawned_ = 0;
  }

  void cleanup() override
  {
    enable_sub_.reset();
    node_.reset();
  }

private:
  struct Part
  {
    std::string name;
    int qposadr;
    int dofadr;
    bool parked = false;
    bool on_belt = false;
  };

  // parameters live under mujoco_plugins.<plugin name>.* (see config/conveyor.yaml)
  template <typename T>
  T param(const std::string& name, const T& def)
  {
    const std::string ns = node_->get_sub_namespace();
    const std::string full = ns.empty() ? name : "mujoco_plugins." + ns + "." + name;
    if (!node_->has_parameter(full))
    {
      node_->declare_parameter(full, def);
    }
    return node_->get_parameter(full).template get_value<T>();
  }

  bool on_belt(const mjtNum* q) const
  {
    return std::abs(q[0] - belt_x_) < half_width_ && q[1] > belt_y_min_ && q[1] < belt_y_max_ &&
           q[2] > belt_top_ && q[2] < belt_top_ + 0.035;  // resting on the belt, not lifted by the robot
  }

  void park_all(mjData* d)
  {
    // magazine: a row on the floor behind the robot, out of reach and out of the camera view
    for (size_t i = 0; i < parts_.size(); ++i)
    {
      mjtNum* q = d->qpos + parts_[i].qposadr;
      q[0] = -1.2;
      q[1] = -0.9 + 0.15 * static_cast<double>(i);
      q[2] = 0.021;
      q[3] = 1.0;
      q[4] = q[5] = q[6] = 0.0;
      mju_zero(d->qvel + parts_[i].dofadr, 6);
      parts_[i].parked = true;
    }
    spawned_ = 0;
    RCLCPP_INFO(node_->get_logger(), "conveyor: %zu cubes parked in the magazine", parts_.size());
  }

  void spawn(mjData* d)
  {
    std::vector<Part*> free;
    for (auto& p : parts_)
    {
      if (p.parked)
      {
        free.push_back(&p);
      }
    }
    if (free.empty())
    {
      spawned_ = count_;
      return;
    }
    Part* p = free[std::uniform_int_distribution<size_t>(0, free.size() - 1)(rng_)];
    const double x = belt_x_ + std::uniform_real_distribution<double>(-jitter_, jitter_)(rng_);
    const double yaw = std::uniform_real_distribution<double>(-M_PI / 4, M_PI / 4)(rng_);
    mjtNum* q = d->qpos + p->qposadr;
    q[0] = x;
    q[1] = spawn_y_;
    q[2] = belt_top_ + 0.0205;
    q[3] = std::cos(yaw / 2);
    q[4] = q[5] = 0.0;
    q[6] = std::sin(yaw / 2);
    mjtNum* v = d->qvel + p->dofadr;
    mju_zero(v, 6);
    v[1] = speed_;
    p->parked = false;
    ++spawned_;
    RCLCPP_INFO(node_->get_logger(), "conveyor: %s on the belt (%d/%d), yaw %.0f deg", p->name.c_str(), spawned_,
                count_, yaw * 180.0 / M_PI);
  }

  rclcpp::Node::SharedPtr node_;
  const mjModel* model_ = nullptr;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr enable_sub_;
  std::vector<Part> parts_;
  std::mt19937 rng_;
  std::atomic<bool> enabled_{ true };
  bool started_ = false;
  bool stopped_ = false;
  int spawned_ = 0;
  int count_ = 0;
  double speed_, belt_x_, half_width_, belt_top_, belt_y_min_, belt_y_max_, spawn_y_, stop_y_, gap_, jitter_;
};

}  // namespace ur5e_mujoco

PLUGINLIB_EXPORT_CLASS(ur5e_mujoco::ConveyorPlugin, mujoco_ros2_control_plugins::MuJoCoROS2ControlPluginBase)
