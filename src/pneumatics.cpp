#include <gazebo/common/Events.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/Collision.hh>
#include <gazebo/physics/Joint.hh>
#include <gazebo/physics/Model.hh>
#include <gazebo/physics/SurfaceParams.hh>
#include <gazebo_ros/node.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

#include <mutex>
#include <string>
#include <utility>

#include "actuator.hpp"
#include "skin.hpp"

namespace hdu
{
using Pose = ignition::math::Pose3d;
using Twist = geometry_msgs::msg::Twist;
using Array = std_msgs::msg::Float64MultiArray;
using Scalar = std_msgs::msg::Float64;
using String = std_msgs::msg::String;
using Odom = nav_msgs::msg::Odometry;
using Joints = sensor_msgs::msg::JointState;
using TF = tf2_msgs::msg::TFMessage;
template<typename T> using Publisher = typename rclcpp::Publisher<T>::SharedPtr;

class Pneumatics final : public gazebo::ModelPlugin
{
  struct Command
  {
    bool direct{false};
    double speed{0}, turn{0};
    Pressures valves{};
  };
  gazebo_ros::Node::SharedPtr node_;
  Publisher<Array> pressures_pub_;
  Publisher<String> phase_pub_;
  Publisher<Scalar> strain_pub_;
  Publisher<Odom> odom_pub_;
  Publisher<Joints> joints_pub_;
  Publisher<TF> tf_pub_;
  std::array<gazebo::physics::LinkPtr, 4> plate_;
  std::array<gazebo::physics::FrictionPyramidPtr, 4> pads_;
  std::array<gazebo::physics::JointPtr, 3> slides_, bends_;
  Skin skin_;
  bool animate_ = true;
  double period_ = 4, supply_ = 21, grip_ = 40, delay_ = 0;
  int cycles_ = 4;
  double prev_ = -1, epoch_ = 0, next_pub_ = 0, last_cmd_ = -10;
  Pressures measured_{};
  Command initial_, active_, pending_;
  bool fresh_ = false, manual_ = false;
  std::mutex mutex_;
  rclcpp::Subscription<Twist>::SharedPtr velocity_sub_;
  rclcpp::Subscription<Array>::SharedPtr valve_sub_;
  gazebo::event::ConnectionPtr connection_;

public:
  void Load(gazebo::physics::ModelPtr model, sdf::ElementPtr sdf) override
  {
    node_ = gazebo_ros::Node::Get(sdf);
    if (!node_) return;
    period_ = sdf->Get<double>("period");
    cycles_ = sdf->Get<int>("cycles");
    supply_ = sdf->Get<double>("pressure_kpa");
    grip_ = sdf->Get<double>("grip_kpa");
    delay_ = sdf->Get<double>("delay");
    animate_ = sdf->Get<bool>("animate");
    initial_.speed = sdf->Get<double>("speed");
    initial_.turn = sdf->Get<double>("turn");
    active_ = initial_;

    for (int i = 0; i < 4; ++i) {
      plate_[i] = model->GetLink("c" + std::to_string(3 - i));
      const auto pad = plate_[i] ? plate_[i]->GetCollision("pad") : nullptr;
      if (!pad || !(pads_[i] = pad->GetSurface()->FrictionPyramid())) {
        RCLCPP_ERROR(node_->get_logger(), "Expected four ODE pad collisions.");
        return;
      }
      if (i < 3) {
        slides_[i] = model->GetJoint("slide_" + std::to_string(i + 1));
        bends_[i] = model->GetJoint("bend_" + std::to_string(i + 1));
        if (!slides_[i] || !bends_[i]) {
          RCLCPP_ERROR(node_->get_logger(), "Missing slide or bend joint.");
          return;
        }
      }
    }
    if (animate_) skin_.load(plate_);
    pressures_pub_ = node_->create_publisher<Array>("pressure_kpa", 5);
    phase_pub_ = node_->create_publisher<String>("phase", 5);
    strain_pub_ = node_->create_publisher<Scalar>("strain", 5);
    odom_pub_ = node_->create_publisher<Odom>("odom", 5);
    joints_pub_ = node_->create_publisher<Joints>("joint_states", 5);
    tf_pub_ = node_->create_publisher<TF>("/tf", 10);
    velocity_sub_ = node_->create_subscription<Twist>("cmd_vel", 1,
      [this](Twist::ConstSharedPtr msg) {
        if (!std::isfinite(msg->linear.x) || !std::isfinite(msg->angular.z)) return;
        Command cmd;
        cmd.speed = std::clamp(msg->linear.x / reference_speed, -1., 1.);
        cmd.turn = std::clamp(msg->angular.z / reference_turn, -1., 1.);
        queue(cmd);
      });
    valve_sub_ = node_->create_subscription<Array>("valves_kpa", 1,
      [this](Array::ConstSharedPtr msg) {
        if (msg->data.size() != 4) {
          RCLCPP_WARN(node_->get_logger(), "Expected [rear, left, right, front] kPa.");
          return;
        }
        Command cmd;
        cmd.direct = true;
        for (int i = 0; i < 4; ++i) {
          if (!std::isfinite(msg->data[i])) return;
          cmd.valves[i] = std::clamp(msg->data[i], 0., (i == 0 || i == 3) ? 40. : 25.);
        }
        queue(cmd);
      });
    connection_ = gazebo::event::Events::ConnectWorldUpdateBegin(
      [this](const gazebo::common::UpdateInfo & info) {step(info.simTime);});
    RCLCPP_INFO(node_->get_logger(), "HDU crawler ready. %.1f kPa supply, %.2f s/cycle.", supply_, period_);
  }

  void Reset() override
  {
    std::lock_guard<std::mutex> guard(mutex_);
    active_ = initial_;
    manual_ = fresh_ = false;
    measured_.fill(0.);
    prev_ = -1;
  }

private:
  void queue(const Command & cmd)
  {
    std::lock_guard<std::mutex> guard(mutex_);
    pending_ = cmd;
    fresh_ = true;
  }

  Demand target(double t)
  {
    std::lock_guard<std::mutex> guard(mutex_);
    if (fresh_) {
      // Repeated messages must not restart the gait clock.
      if (!manual_ || active_.direct != pending_.direct ||
        active_.speed * pending_.speed <= 0 || t - last_cmd_ > 1.0)
      {
        epoch_ = t;
      }
      active_ = pending_;
      manual_ = true;
      last_cmd_ = t;
      fresh_ = false;
    }
    if (manual_) {
      if (t - last_cmd_ > 1.0) return {{}, "watchdog"};
      if (active_.direct) return {active_.valves, "manual"};
    }
    if (t < epoch_) return {{}, "settling"};
    const double cycle = (t - epoch_) / period_;
    if (!manual_ && cycles_ && cycle >= cycles_) return {{}, "complete"};
    return gait(cycle, active_.speed, active_.turn, supply_, grip_);
  }

  void step(const gazebo::common::Time & now)
  {
    const double t = now.Double();
    if (t < prev_) Reset();
    if (prev_ < 0) {
      epoch_ = t + delay_;
      next_pub_ = prev_ = t;
    }
    const auto cmd = target(t);
    fill(measured_, cmd.pressure, t - prev_);
    prev_ = t;
    for (int i = 0; i < 4; ++i) {
      const double grip = i == 0 ? measured_[REAR] : (i == 3 ? measured_[FRONT] : 0.);
      const double mu = friction(grip, plate_[i]->RelativeLinearVel().X());
      pads_[i]->SetMuPrimary(mu);
      pads_[i]->SetMuSecondary(mu);
    }
    for (int i = 0; i < 3; ++i) {
      const auto & x = slides_[i];
      const auto & q = bends_[i];
      const auto [force, torque] = wrench(measured_, x->Position(0), q->Position(0),
        x->GetVelocity(0), q->GetVelocity(0));
      x->SetForce(0, force);
      q->SetForce(0, torque);
    }
    if (t + 1e-9 >= next_pub_) {
      next_pub_ = t + 0.04;
      if (animate_) skin_.update(measured_);
      publish(now, cmd.phase);
    }
  }

  void publish(const gazebo::common::Time & now, const char * phase)
  {
    const auto stamp = rclcpp::Time(now.sec, now.nsec, RCL_ROS_TIME);
    Array p;
    p.data.assign(measured_.begin(), measured_.end());
    pressures_pub_->publish(p);
    String state;
    state.data = phase;
    phase_pub_->publish(state);
    Joints joints;
    joints.header.stamp = stamp;
    for (int i = 0; i < 3; ++i) {
      for (const auto & j : {slides_[i], bends_[i]}) {
        joints.name.push_back(j->GetName());
        joints.position.push_back(j->Position(0));
        joints.velocity.push_back(j->GetVelocity(0));
      }
    }
    joints_pub_->publish(joints);
    Scalar strain;
    strain.data = slides_[1]->Position(0) / 0.050;
    strain_pub_->publish(strain);

    TF transforms;
    auto tf = [&](const std::string & parent, const std::string & child, const Pose & pose) {
      geometry_msgs::msg::TransformStamped msg;
      msg.header.stamp = stamp;
      msg.header.frame_id = parent;
      msg.child_frame_id = child;
      msg.transform.translation.x = pose.Pos().X();
      msg.transform.translation.y = pose.Pos().Y();
      msg.transform.translation.z = pose.Pos().Z();
      msg.transform.rotation.x = pose.Rot().X();
      msg.transform.rotation.y = pose.Rot().Y();
      msg.transform.rotation.z = pose.Rot().Z();
      msg.transform.rotation.w = pose.Rot().W();
      transforms.transforms.push_back(msg);
    };
    const auto rear = plate_[0]->WorldPose();
    tf("odom", "base_link", rear);
    for (int i = 1; i < 4; ++i) {
      tf("base_link", "c" + std::to_string(3 - i), rear.Inverse() * plate_[i]->WorldPose());
    }
    tf("c0", "imu_link", Pose(0.055, 0, 0, 0, 0, 0));
    tf("c0", "laser", Pose(0.071, 0, 0.031, 0, 0, 0));
    tf("c0", "camera_optical_frame", Pose(0.123, 0, -0.004, -1.570796327, 0, -1.570796327));
    tf_pub_->publish(transforms);

    Odom odom;
    odom.header.stamp = stamp;
    odom.header.frame_id = "odom";
    odom.child_frame_id = "base_link";
    odom.pose.pose.position.x = rear.Pos().X();
    odom.pose.pose.position.y = rear.Pos().Y();
    odom.pose.pose.position.z = rear.Pos().Z();
    odom.pose.pose.orientation = transforms.transforms.front().transform.rotation;
    const auto v = plate_[0]->RelativeLinearVel();
    const auto w = plate_[0]->RelativeAngularVel();
    odom.twist.twist.linear.x = v.X();
    odom.twist.twist.linear.y = v.Y();
    odom.twist.twist.linear.z = v.Z();
    odom.twist.twist.angular.x = w.X();
    odom.twist.twist.angular.y = w.Y();
    odom.twist.twist.angular.z = w.Z();
    odom_pub_->publish(odom);
  }
};

GZ_REGISTER_MODEL_PLUGIN(Pneumatics)
}  // namespace hdu
