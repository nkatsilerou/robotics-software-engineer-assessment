#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <linear_algebra_service/srv/compute_lsq.hpp>
#include <yaml-cpp/yaml.h>
#include <Eigen/Core>
#include <Eigen/Geometry>

using ComputeLSQ = linear_algebra_service::srv::ComputeLSQ;

class LsqClient : public rclcpp::Node {
public:
  LsqClient() : rclcpp::Node("lsq_client") {
    declare_parameter<std::string>(
      "config_path",
      "/ros2_ws/install/linear_algebra_nodes/share/linear_algebra_nodes/config/input.yaml");

    pub_   = create_publisher<geometry_msgs::msg::Vector3>("/x_estimated", 10);
    client_ = create_client<ComputeLSQ>("compute_lsq");

    // Fire once after 500 ms
    timer_ = create_wall_timer(std::chrono::milliseconds(500),
                               std::bind(&LsqClient::tick, this));
  }

private:
  void tick() {
    if (!client_->wait_for_service(std::chrono::milliseconds(100))) {
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000, "Waiting for service compute_lsq...");
      return;
    }
    timer_->cancel(); // run once

    // Load YAML (A and b)
    try {
      const std::string path = this->get_parameter("config_path").as_string();
      YAML::Node root = YAML::LoadFile(path);

      const auto A_node = root["A"];
      const auto B_node = root["b"];
      if (!A_node || !B_node) {
        RCLCPP_ERROR(get_logger(), "YAML must contain A and b");
        return;
      }

      auto req = std::make_shared<ComputeLSQ::Request>();
      for (const auto& row : A_node) {
        if (!row.IsSequence() || row.size() != 3) {
          RCLCPP_ERROR(get_logger(), "Each A row must have 3 elements");
          return;
        }
        geometry_msgs::msg::Vector3 r;
        r.x = row[0].as<double>();
        r.y = row[1].as<double>();
        r.z = row[2].as<double>();
        req->a_rows.push_back(r);
      }

      if (!B_node.IsSequence() || B_node.size() != 3) {
        RCLCPP_ERROR(get_logger(), "b must have 3 elements");
        return;
      }
      geometry_msgs::msg::Vector3 b;
      b.x = B_node[0].as<double>();
      b.y = B_node[1].as<double>();
      b.z = B_node[2].as<double>();
      req->b = b;

      // Fully async: handle response in a callback (no blocking wait)
      auto done_cb = [this](rclcpp::Client<ComputeLSQ>::SharedFuture future) {
        try {
          auto resp = future.get();

          // Invert transform: x = R'^-1 * (x' - d')
          Eigen::Quaterniond q(resp->r_prime.w, resp->r_prime.x, resp->r_prime.y, resp->r_prime.z);
          q.normalize();
          Eigen::Vector3d xprime(resp->x_prime.x, resp->x_prime.y, resp->x_prime.z);
          Eigen::Vector3d d(resp->d_prime.x, resp->d_prime.y, resp->d_prime.z);
          Eigen::Vector3d x = q.conjugate() * (xprime - d);

          geometry_msgs::msg::Vector3 msg;
          msg.x = x.x(); msg.y = x.y(); msg.z = x.z();
          pub_->publish(msg);

          RCLCPP_INFO(this->get_logger(), "Client computed x = [%.6f, %.6f, %.6f]", x.x(), x.y(), x.z());
        } catch (const std::exception& e) {
          RCLCPP_ERROR(this->get_logger(), "Service response error: %s", e.what());
        }
      };

      client_->async_send_request(req, done_cb);
      RCLCPP_INFO(get_logger(), "Request sent asynchronously.");
    } catch (const std::exception& e) {
      RCLCPP_ERROR(get_logger(), "YAML error: %s", e.what());
    }
  }

  rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr pub_;
  rclcpp::Client<ComputeLSQ>::SharedPtr client_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LsqClient>());
  rclcpp::shutdown();
  return 0;
}
