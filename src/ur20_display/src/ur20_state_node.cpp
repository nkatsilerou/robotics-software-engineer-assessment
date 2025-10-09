#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2_eigen/tf2_eigen.hpp>
#include <rviz_visual_tools/rviz_visual_tools.hpp>
#include <Eigen/Geometry>
#include <memory>
#include <vector>


#include <thread>
#include <atomic>
#include <random>
#include <mutex>
#include <cmath>

class Ur20StateNode : public rclcpp::Node {
public:
  Ur20StateNode()
  : rclcpp::Node("ur20_state_node"),
    tf_buffer_(this->get_clock()),
    tf_listener_(tf_buffer_) {

    // Parameters
    joint_names_ = this->declare_parameter<std::vector<std::string>>(
      "joint_names",
      {"shoulder_pan_joint","shoulder_lift_joint","elbow_joint",
       "wrist_1_joint","wrist_2_joint","wrist_3_joint"});

    joint_positions_ = this->declare_parameter<std::vector<double>>(
      "joint_positions", {0.0, -1.57, 1.57, 0.0, 0.0, 0.0});
   
    // control parms
    bonus_enable_ = this->declare_parameter<bool>("bonus_enable", false);
    traj_period_  = this->declare_parameter<double>("traj_period", 5.0);   // seconds
    traj_rate_hz_ = this->declare_parameter<int>("traj_rate_hz", 50);      // Hz


    // Publishers / timers
    pub_ = this->create_publisher<sensor_msgs::msg::JointState>("/joint_states", 10);

    //keep publishing whatever is in joint_positions_
    pub_timer_ = this->create_wall_timer(
      std::chrono::milliseconds(50),
      std::bind(&Ur20StateNode::publish_joints, this));

    tf_timer_ = this->create_wall_timer(
      std::chrono::milliseconds(500),
      std::bind(&Ur20StateNode::check_and_visualize_tf, this));

    last_stamp_ = this->now();
    // One-shot init AFTER construction: create RvizVisualTools with a NodePtr
    init_timer_ = this->create_wall_timer(
      std::chrono::milliseconds(1),
      [this]() {
        auto node_ptr = this->shared_from_this();
        rvt_ = std::make_shared<rviz_visual_tools::RvizVisualTools>(
          "world", "/ur20_display_markers", node_ptr);
        rvt_->loadMarkerPub();
        rvt_->deleteAllMarkers();
        this->init_timer_->cancel();  
      });

    //start the animation thread if enabled
    if (bonus_enable_) {
      traj_thread_ = std::thread(&Ur20StateNode::run_bonus_trajectory, this);
    }
  }

  // join thread on shutdown
  ~Ur20StateNode() override {
    // signal stop and join (if ever used in future extensions)
    traj_running_ = false;
    if (traj_thread_.joinable()) traj_thread_.join();
  }


private:
  void publish_joints() {
    auto msg = sensor_msgs::msg::JointState();

    //same source as last_stamp_
    rclcpp::Time now = this->now();
    if (now <= last_stamp_) {
        // Bump by 1 ns with the SAME clock type as last_stamp_
        now = rclcpp::Time(last_stamp_.nanoseconds() + 1, last_stamp_.get_clock_type());
    }
    msg.header.stamp = now;
    last_stamp_ = now;

   // lock while we read the current animated vector
    {
      std::scoped_lock<std::mutex> lk(joint_mutex_);
      msg.name = joint_names_;
      msg.position = joint_positions_;
    }
    pub_->publish(msg);
    }

  void check_and_visualize_tf() {
    if (!rvt_) {
      return;
    }

    try {
      auto w_e = tf_buffer_.lookupTransform("world",  "forearm_link", tf2::TimePointZero);
      auto e_g = tf_buffer_.lookupTransform("forearm_link", "gripper_link", tf2::TimePointZero);
      auto w_g = tf_buffer_.lookupTransform("world", "gripper_link", tf2::TimePointZero);

      Eigen::Isometry3d T_w_e = tf2::transformToEigen(w_e);
      Eigen::Isometry3d T_e_g = tf2::transformToEigen(e_g);
      Eigen::Isometry3d T_w_g = tf2::transformToEigen(w_g);

      Eigen::Isometry3d T_w_g_pred = T_w_e * T_e_g;
      double pos_err = (T_w_g.translation() - T_w_g_pred.translation()).norm();

      RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
        "TF check | ||pos_error||=%.6f", pos_err);

      rvt_->publishAxis(T_w_g);
      rvt_->publishText(Eigen::Isometry3d::Identity(),
                        "Tf_elbow_gripper",
                        rviz_visual_tools::WHITE,
                        rviz_visual_tools::XXLARGE);
      rvt_->trigger();
    } catch (const std::exception &e) {
      RCLCPP_DEBUG(this->get_logger(), "TF lookup not ready yet: %s", e.what());
    }
  }

  
  //animation worker: updates joint_positions_ over ~1.5 periods
  void run_bonus_trajectory() {
    if (traj_running_.exchange(true)) return; // avoid double start

    // snapshot current positions (q0)
    std::vector<double> q0;
    {
      std::scoped_lock<std::mutex> lk(joint_mutex_);
      q0 = joint_positions_;
    }

    // random goal near current (+/- 1.5 rad)
    std::mt19937 rng(std::random_device{}());
    std::uniform_real_distribution<double> delta(-1.5, 1.5);
    std::vector<double> qg = q0;
    for (size_t i = 0; i < qg.size(); ++i) qg[i] += delta(rng);

    const double T = std::max(0.1, traj_period_);   // safety
    const double T_end = 1.5 * T;
    rclcpp::Rate rate(std::max(1, traj_rate_hz_));

    const auto t0 = this->now();

    while (rclcpp::ok() && traj_running_) {
      const double t = (this->now() - t0).seconds();
      if (t > T_end) break;

      // cosine easing: 0 -> 1 over period
      const double alpha = 0.5 * (1.0 - std::cos(2.0 * M_PI * (t / T)));

      std::vector<double> q(joint_names_.size());
      for (size_t i = 0; i < q.size(); ++i) q[i] = q0[i] + alpha * (qg[i] - q0[i]);

      {
        std::scoped_lock<std::mutex> lk(joint_mutex_);
        joint_positions_ = q;
      }

      rate.sleep();
    }

    traj_running_ = false;
  }

private:
  std::vector<std::string> joint_names_;
  std::vector<double> joint_positions_;

  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr pub_timer_, tf_timer_, init_timer_;
  rclcpp::Time last_stamp_;

  std::shared_ptr<rviz_visual_tools::RvizVisualTools> rvt_;

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;

  bool bonus_enable_{false};
  double traj_period_{5.0};
  int traj_rate_hz_{50};
  std::thread traj_thread_;
  std::atomic<bool> traj_running_{false};
  std::mutex joint_mutex_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Ur20StateNode>());
  rclcpp::shutdown();
  return 0;
}
