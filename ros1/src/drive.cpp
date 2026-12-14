// Gazebo Classic 11 / ROS Noetic。上层控制器负责分配目标值，这里只操作物理关节。
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <boost/function.hpp>
#include <gazebo/gazebo.hh>
#include <gazebo/common/Events.hh>
#include <gazebo/physics/physics.hh>
#include <geometry_msgs/Twist.h>
#include <nav_msgs/Odometry.h>
#include <ros/callback_queue.h>
#include <ros/ros.h>
#include <ros/spinner.h>
#include <sensor_msgs/JointState.h>
#include <std_msgs/Float64.h>

namespace gazebo {
class QinglanDrive final : public ModelPlugin {
  using Clock = std::chrono::steady_clock;
  using Pose = ignition::math::Pose3d;
  using Values = std::array<double, 4>;

 public:
  ~QinglanDrive() override {
    begin_.reset();
    end_.reset();
    pause_.reset();
    queue_.disable();
    if (spinner_) spinner_->stop();
    if (node_) node_->shutdown();
  }

  void Load(physics::ModelPtr model, sdf::ElementPtr sdf) override {
    if (!ros::isInitialized()) {
      gzerr << "qinglan_drive requires libgazebo_ros_api_plugin.so\n";
      return;
    }
    kind_ = sdf->Get<std::string>("kind");
    if (kind_ != "rover" && kind_ != "car" && kind_ != "quad" && kind_ != "plane") {
      gzerr << "qinglan_drive: invalid kind " << kind_ << "\n";
      return;
    }
    world_ = model->GetWorld();
    base_ = model->GetLink("base_link");
    if (!base_) {
      gzerr << "qinglan_drive: missing base_link in " << model->GetName() << "\n";
      return;
    }
    base_frame_ = model->GetName() + "/base_link";
    ground_ = kind_ == "rover" || kind_ == "car";
    if (sdf->HasElement("command_timeout")) timeout_ = sdf->Get<double>("command_timeout");
    if (sdf->HasElement("wheel_separation")) track_ = sdf->Get<double>("wheel_separation");
    if (sdf->HasElement("wheel_radius")) radius_ = sdf->Get<double>("wheel_radius");
    for (double x : {timeout_, track_, radius_}) {
      if (!(x > 0 && std::isfinite(x))) {
        gzerr << "qinglan_drive: invalid command_timeout, wheel_separation or wheel_radius\n";
        return;
      }
    }
    if (kind_ == "rover") names_ = {"left_wheel_joint", "right_wheel_joint"};
    if (kind_ == "car") names_ = {"steer_left", "steer_right", "wheel_rl", "wheel_rr"};
    if (kind_ == "plane") names_ = {"gimbal_yaw", "gimbal_pitch"};
    for (const auto &name : names_) {
      auto joint = model->GetJoint(name);
      if (!joint) {
        gzerr << "qinglan_drive: missing joint " << name << " in " << model->GetName() << "\n";
        return;
      }
      joints_.push_back(joint);
    }

    node_.reset(new ros::NodeHandle());
    node_->setCallbackQueue(&queue_);
    truth_ = node_->advertise<nav_msgs::Odometry>("/" + kind_ + "/sim_odom", 3);
    if (ground_) odom_ = node_->advertise<nav_msgs::Odometry>("/" + kind_ + "/odom", 3);
    if (kind_ == "plane")
      states_ = node_->advertise<sensor_msgs::JointState>("/plane/gimbal/joint_states", 3);
    if (kind_ == "rover") {
      subscriptions_.push_back(node_->subscribe("/rover/drive", 1, &QinglanDrive::Drive, this,
                                                ros::TransportHints().tcpNoDelay()));
    } else {
      for (size_t i = 0; i < names_.size(); ++i) {
        const std::string topic = kind_ == "car" ? "/car/actuator/" + names_[i] :
            (i == 0 ? "/plane/gimbal/yaw_cmd" : "/plane/gimbal/pitch_cmd");
        boost::function<void(const std_msgs::Float64::ConstPtr &)> receive =
            [this, i](const std_msgs::Float64::ConstPtr &msg) {
              std::lock_guard<std::mutex> lock(mutex_);
              if (!std::isfinite(msg->data)) {
                if (ground_) ClearLocked();
                return;
              }
              targets_[i] = msg->data;
              received_[i] = Clock::now();
            };
        subscriptions_.push_back(node_->subscribe<std_msgs::Float64>(
            topic, 1, receive, ros::VoidConstPtr(), ros::TransportHints().tcpNoDelay()));
      }
    }

    // 独立回调队列持续消费消息。暂停和恢复均清空车辆指令，避免恢复时执行旧速度。
    if (ground_) {
      pause_ = event::Events::ConnectPause([this](bool) {
        std::lock_guard<std::mutex> lock(mutex_);
        ClearLocked();
      });
    }
    if (!subscriptions_.empty()) {
      spinner_.reset(new ros::AsyncSpinner(1, &queue_));
      spinner_->start();
    }
    begin_ = event::Events::ConnectWorldUpdateBegin(
        [this](const common::UpdateInfo &info) { BeforeStep(info); });
    end_ = event::Events::ConnectWorldUpdateEnd([this]() { AfterStep(); });
    ROS_INFO_STREAM("qinglan_drive ready: " << model->GetName() << " (" << kind_ << ")");
  }

  void Reset() override {
    std::lock_guard<std::mutex> lock(mutex_);
    ClearLocked();
    reset_ = true;
  }

 private:
  void ClearLocked() {
    targets_.fill(0.0);
    received_.fill(Clock::time_point{});
  }

  void Drive(const geometry_msgs::Twist::ConstPtr &msg) {
    std::lock_guard<std::mutex> lock(mutex_);
    const double v = msg->linear.x;
    const double half = msg->angular.z * track_ / 2.0;
    // SDF 中两根轮轴均沿 +Y，正偏航时右轮更快。
    targets_[0] = (v - half) / radius_;
    targets_[1] = (v + half) / radius_;
    if (!std::isfinite(targets_[0]) || !std::isfinite(targets_[1])) {
      ClearLocked();
      return;
    }
    received_[0] = received_[1] = Clock::now();
  }

  static int64_t Nanos(const common::Time &stamp) {
    return static_cast<int64_t>(stamp.sec) * 1000000000LL + stamp.nsec;
  }

  void BeforeStep(const common::UpdateInfo &info) {
    Values goal;
    bool reset;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      reset = reset_ || Nanos(info.simTime) < last_ns_;
      reset_ = false;
      if (reset) ClearLocked();
      goal = targets_;
      if (ground_) {
        const auto now = Clock::now();
        // 全部驱动通道都必须有效，任一通道中断即制动，云台角度允许单次设置后保持。
        for (size_t i = 0; i < joints_.size(); ++i) {
          if (received_[i] == Clock::time_point{} ||
              std::chrono::duration<double>(now - received_[i]).count() >= timeout_) {
            goal.fill(0.0);
            break;
          }
        }
      }
    }
    if (reset) {
      origin_ = base_->WorldPose();
      last_ns_ = -1;
    }
    for (size_t i = 0; i < joints_.size(); ++i) {
      const auto &joint = joints_[i];
      const bool servo = kind_ == "plane" || (kind_ == "car" && i < 2);
      double rate = goal[i];
      if (servo) {
        const double pos = std::max(joint->LowerLimit(0), std::min(joint->UpperLimit(0), goal[i]));
        const double limit = kind_ == "plane" ? joint->GetVelocityLimit(0) : 1.5;
        rate = std::max(-limit, std::min(limit, 15.0 * (pos - joint->Position(0))));
      }
      // ODE 有限扭矩电机保留轮胎打滑和碰撞效应。重置会清空 fmax，逐步重新设置。
      const double effort = kind_ == "plane" ? 0.05 : (kind_ == "rover" ? 5.0 : 12.0);
      joint->SetParam("fmax", 0, effort);
      joint->SetParam("vel", 0, rate);
    }
  }

  static void SetPose(nav_msgs::Odometry &msg, const Pose &pose) {
    auto &p = msg.pose.pose;
    p.position.x = pose.Pos().X();
    p.position.y = pose.Pos().Y();
    p.position.z = pose.Pos().Z();
    p.orientation.x = pose.Rot().X();
    p.orientation.y = pose.Rot().Y();
    p.orientation.z = pose.Rot().Z();
    p.orientation.w = pose.Rot().W();
  }

  void AfterStep() {
    const auto sim = world_->SimTime();
    const int64_t ns = Nanos(sim);
    if (last_ns_ >= 0 && ns >= last_ns_ && ns - last_ns_ < 20000000LL) return;
    last_ns_ = ns;
    const auto pose = base_->WorldPose();
    // 使用 link 原点而非质心的速度，按 Odometry 约定将世界系速度旋转到车体系。
    const auto v = pose.Rot().RotateVectorReverse(base_->WorldLinearVel());
    const auto w = pose.Rot().RotateVectorReverse(base_->WorldAngularVel());
    nav_msgs::Odometry msg;
    msg.header.stamp = ros::Time(sim.sec, sim.nsec);
    msg.header.frame_id = "world";
    msg.child_frame_id = base_frame_;
    SetPose(msg, pose);
    msg.twist.twist.linear.x = v.X();
    msg.twist.twist.linear.y = v.Y();
    msg.twist.twist.linear.z = v.Z();
    msg.twist.twist.angular.x = w.X();
    msg.twist.twist.angular.y = w.Y();
    msg.twist.twist.angular.z = w.Z();
    truth_.publish(msg);
    if (ground_) {
      // 差速车相对初始刚体位姿归零，包含初始航向。四轮车沿用场景坐标。
      if (kind_ == "rover") SetPose(msg, origin_.Inverse() * pose);
      msg.header.frame_id = "odom";
      msg.child_frame_id = "base_link";
      odom_.publish(msg);
    } else if (kind_ == "plane") {
      sensor_msgs::JointState state;
      state.header.stamp = msg.header.stamp;
      state.name = names_;
      for (const auto &joint : joints_) {
        state.position.push_back(joint->Position(0));
        state.velocity.push_back(joint->GetVelocity(0));
      }
      states_.publish(state);
    }
  }

  std::string kind_, base_frame_;
  physics::WorldPtr world_;
  physics::LinkPtr base_;
  std::vector<std::string> names_;
  std::vector<physics::JointPtr> joints_;
  Pose origin_;
  int64_t last_ns_ = -1;
  bool ground_ = false;
  bool reset_ = true;
  double track_ = 0.478, radius_ = 0.110, timeout_ = 0.5;
  std::mutex mutex_;
  Values targets_{};
  std::array<Clock::time_point, 4> received_{};
  ros::CallbackQueue queue_;
  std::unique_ptr<ros::NodeHandle> node_;
  std::unique_ptr<ros::AsyncSpinner> spinner_;
  std::vector<ros::Subscriber> subscriptions_;
  ros::Publisher truth_, odom_, states_;
  event::ConnectionPtr begin_, end_, pause_;
};

GZ_REGISTER_MODEL_PLUGIN(QinglanDrive)
}  // namespace gazebo
