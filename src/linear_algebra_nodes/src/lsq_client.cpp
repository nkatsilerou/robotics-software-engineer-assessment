#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <linear_algebra_service/srv/compute_lsq.hpp>
#include <yaml-cpp/yaml.h>
#include <Eigen/Core>
#include <Eigen/Geometry>

using namespace std;

using ComputeLSQ = linear_algebra_service::srv::ComputeLSQ;

class LsqClient : public rclcpp::Node {
public:
  LsqClient() : rclcpp::Node("lsq_client") {
    this->declare_parameter<string>(
      "config_path",
      "/ros2_ws/install/linear_algebra_nodes/share/linear_algebra_nodes/config/input.yaml");

    pub_   = this->create_publisher<geometry_msgs::msg::Vector3>("/x_estimated", 10);
    client_ = this->create_client<ComputeLSQ>("compute_lsq");

    // run once after 500 ms
    timer_ = this->create_wall_timer(std::chrono::milliseconds(500),
                               std::bind(&LsqClient::tick, this));
  }

private:
  void tick() {
    if (!client_->wait_for_service(std::chrono::milliseconds(200))) {
      RCLCPP_INFO(this->get_logger(),"Waiting for service compute_lsq...");
      return;
    }
    timer_->cancel(); // run once

    // Load YAML (A and b)
    auto req = std::make_shared<ComputeLSQ::Request>();
    try {
      string path = this->get_parameter("config_path").as_string();
      YAML::Node root = YAML::LoadFile(path);

      YAML::Node A = root["A"];
      YAML::Node b = root["b"];
      if (!A|| !b) {
        RCLCPP_ERROR(get_logger(), "YAML must contain A and b");
        return;
      }

      for (std::size_t i = 0; i < A.size(); i++) {
        const YAML::Node &row = A[i];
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

      if (!b.IsSequence() || b.size() != 3) {
        RCLCPP_ERROR(get_logger(), "b must have 3 elements");
        return;
      }
      geometry_msgs::msg::Vector3 bvec;
      bvec.x = b[0].as<double>();
      bvec.y = b[1].as<double>();
      bvec.z = b[2].as<double>();
      req->b = bvec;

      }
      catch (const std::exception &e)
      {
        RCLCPP_ERROR(this->get_logger(), "YAML error: %s", e.what());
        return;
      }

      // Fully async: handle response in a callback (no blocking wait)
      client_->async_send_request(
        req,
        [this](rclcpp::Client<ComputeLSQ>::SharedFuture f)
        {
          auto resp = f.get();

          //  x = R'^-1 * (x' - d')
          Eigen::Quaterniond q(resp->r_prime.w, resp->r_prime.x, resp->r_prime.y, resp->r_prime.z);
          q.normalize();
          Eigen::Vector3d xp(resp->x_prime.x, resp->x_prime.y, resp->x_prime.z);
          Eigen::Vector3d d(resp->d_prime.x, resp->d_prime.y, resp->d_prime.z);
          Eigen::Vector3d x = q.conjugate() * (xp - d);

          geometry_msgs::msg::Vector3 msg;
          msg.x = x.x(); 
          msg.y = x.y();
          msg.z = x.z();
          pub_->publish(msg);

          RCLCPP_INFO(this->get_logger(), "Client computed x = [%.6f, %.6f, %.6f]", x.x(), x.y(), x.z());
        });
      RCLCPP_INFO(this->get_logger(), "Request sent asynchronously.");
  }
private:
  rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr pub_;
  rclcpp::Client<ComputeLSQ>::SharedPtr client_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<LsqClient>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
