#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2_eigen/tf2_eigen.hpp>
#include <rviz_visual_tools/rviz_visual_tools.hpp>
#include <Eigen/Geometry>
#include <memory>
#include <vector>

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
   
    // Publishers / timers
    pub_ = this->create_publisher<sensor_msgs::msg::JointState>("/joint_states", 10);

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

    msg.name = joint_names_;
    msg.position = joint_positions_;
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

private:
  std::vector<std::string> joint_names_;
  std::vector<double> joint_positions_;

  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr pub_timer_, tf_timer_, init_timer_;
  rclcpp::Time last_stamp_;

  std::shared_ptr<rviz_visual_tools::RvizVisualTools> rvt_;

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Ur20StateNode>());
  rclcpp::shutdown();
  return 0;
}
