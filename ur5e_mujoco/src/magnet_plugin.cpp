// MagnetPlugin: the MuJoCo counterpart of the Gazebo DetachableJoint "magnet" used by ur5e_sorter.
//
// Same ROS interface for every cube: publish std_msgs/Empty on
//   /sorter/attach_<color>   -> the cube is rigidly carried by the tool body from now on
//   /sorter/detach_<color>   -> the cube is released and falls
// The pose of the cube relative to the tool is frozen at the moment of attach (like DetachableJoint).
//
// Implementation: a kinematic override in pre_step(): while attached, the cube's free joint is set
// to tool_pose * relative_pose before every physics step, with zero velocity.

#include <array>
#include <atomic>
#include <memory>
#include <string>
#include <vector>

#include <mujoco/mujoco.h>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/empty.hpp>

#include "mujoco_ros2_control_plugins/mujoco_ros2_control_plugins_base.hpp"

namespace ur5e_mujoco
{

class MagnetPlugin : public mujoco_ros2_control_plugins::MuJoCoROS2ControlPluginBase
{
public:
  bool init(rclcpp::Node::SharedPtr node, const mjModel* model, mjData* /*data*/) override
  {
    node_ = node;
    model_ = model;
    tool_id_ = mj_name2id(model, mjOBJ_BODY, kToolBody);
    if (tool_id_ < 0)
    {
      RCLCPP_ERROR(node_->get_logger(), "MagnetPlugin: body '%s' not found in the MJCF", kToolBody);
      return false;
    }
    for (const std::string color : { "red", "green", "blue" })
    {
      auto obj = std::make_unique<Object>();
      obj->color = color;
      const int body = mj_name2id(model, mjOBJ_BODY, ("cube_" + color).c_str());
      if (body < 0 || model->body_jntnum[body] != 1 || model->jnt_type[model->body_jntadr[body]] != mjJNT_FREE)
      {
        RCLCPP_WARN(node_->get_logger(), "MagnetPlugin: no free body 'cube_%s', skipping", color.c_str());
        continue;
      }
      const int jnt = model->body_jntadr[body];
      obj->body = body;
      obj->qposadr = model->jnt_qposadr[jnt];
      obj->dofadr = model->jnt_dofadr[jnt];
      Object* raw = obj.get();
      obj->attach_sub = node_->create_subscription<std_msgs::msg::Empty>(
          "/sorter/attach_" + color, 10, [raw](std_msgs::msg::Empty::ConstSharedPtr) { raw->request = kAttach; });
      obj->detach_sub = node_->create_subscription<std_msgs::msg::Empty>(
          "/sorter/detach_" + color, 10, [raw](std_msgs::msg::Empty::ConstSharedPtr) { raw->request = kDetach; });
      objects_.push_back(std::move(obj));
    }
    RCLCPP_INFO(node_->get_logger(), "MagnetPlugin ready: %zu cubes, tool body '%s', topics /sorter/{attach,detach}_<color>",
                objects_.size(), kToolBody);
    return true;
  }

  // Physics thread, right before every mj_step(), on the live data.
  void pre_step(mjData* d) override
  {
    bool any = false;
    for (auto& o : objects_)
    {
      any = any || o->attached || o->request != kNone;
    }
    if (!any)
    {
      return;
    }
    mj_kinematics(model_, d);  // fresh body poses for the current qpos
    const mjtNum* tp = d->xpos + 3 * tool_id_;
    const mjtNum* tq = d->xquat + 4 * tool_id_;

    for (auto& o : objects_)
    {
      const int req = o->request.exchange(kNone);
      if (req == kAttach && !o->attached)
      {
        // relative pose of the cube in the tool frame, frozen from now on
        mjtNum diff[3], tq_inv[4];
        mju_sub3(diff, d->xpos + 3 * o->body, tp);
        mju_negQuat(tq_inv, tq);
        mju_rotVecQuat(o->rel_pos.data(), diff, tq_inv);
        mju_mulQuat(o->rel_quat.data(), tq_inv, d->xquat + 4 * o->body);
        o->attached = true;
        RCLCPP_INFO(node_->get_logger(), "magnet: cube_%s attached", o->color.c_str());
      }
      else if (req == kDetach && o->attached)
      {
        o->attached = false;
        mju_zero(d->qvel + o->dofadr, 6);
        RCLCPP_INFO(node_->get_logger(), "magnet: cube_%s released", o->color.c_str());
      }

      if (o->attached)
      {
        mjtNum* qpos = d->qpos + o->qposadr;  // x y z qw qx qy qz
        mjtNum offset[3];
        mju_rotVecQuat(offset, o->rel_pos.data(), tq);
        mju_add3(qpos, tp, offset);
        mju_mulQuat(qpos + 3, tq, o->rel_quat.data());
        mju_normalize4(qpos + 3);
        mju_zero(d->qvel + o->dofadr, 6);
      }
    }
  }

  void on_reset(mjData* /*data*/) override
  {
    for (auto& o : objects_)
    {
      o->attached = false;
      o->request = kNone;
    }
  }

  void cleanup() override
  {
    objects_.clear();
    node_.reset();
  }

private:
  static constexpr const char* kToolBody = "tool0";
  static constexpr int kNone = 0;
  static constexpr int kAttach = 1;
  static constexpr int kDetach = 2;

  struct Object
  {
    std::string color;
    int body = -1;
    int qposadr = 0;
    int dofadr = 0;
    bool attached = false;          // physics thread only
    std::atomic<int> request{ kNone };  // set by ROS callbacks, consumed in pre_step
    std::array<mjtNum, 3> rel_pos{};
    std::array<mjtNum, 4> rel_quat{ 1, 0, 0, 0 };
    rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr attach_sub;
    rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr detach_sub;
  };

  rclcpp::Node::SharedPtr node_;
  const mjModel* model_ = nullptr;
  int tool_id_ = -1;
  std::vector<std::unique_ptr<Object>> objects_;
};

}  // namespace ur5e_mujoco

PLUGINLIB_EXPORT_CLASS(ur5e_mujoco::MagnetPlugin, mujoco_ros2_control_plugins::MuJoCoROS2ControlPluginBase)
