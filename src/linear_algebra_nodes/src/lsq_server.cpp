#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <linear_algebra_service/srv/compute_lsq.hpp>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <random>
#include <thread>
#include <mutex>
#include <condition_variable>

using ComputeLSQ = linear_algebra_service::srv::ComputeLSQ;

class LsqServer : public rclcpp::Node {
public:
  LsqServer() : rclcpp::Node("lsq_server") {
    service_ = create_service<ComputeLSQ>(
      "compute_lsq",
      std::bind(&LsqServer::handle_request, this, std::placeholders::_1, std::placeholders::_2));

    sub_ = create_subscription<geometry_msgs::msg::Vector3>(
      "/x_estimated", 10,
      [this](geometry_msgs::msg::Vector3::ConstSharedPtr msg){
        {
          std::lock_guard<std::mutex> lk(mutex_);
          last_x_ = *msg;
          got_x_ = true;
        }
        cv_.notify_one();
      });

    waiter_ = std::thread([this](){
      std::unique_lock<std::mutex> lk(mutex_);
      while (rclcpp::ok()) {
        cv_.wait(lk, [this]{ return got_x_ || !rclcpp::ok(); });
        if (!rclcpp::ok()) break;
        RCLCPP_INFO(this->get_logger(),
          "Server received x on /x_estimated: [%.6f, %.6f, %.6f]",
          last_x_.x, last_x_.y, last_x_.z);
        got_x_ = false;
      }
    });

    RCLCPP_INFO(get_logger(), "lsq_server ready (service: compute_lsq, sub: /x_estimated)");
  }

  ~LsqServer() override {
    if (waiter_.joinable()) {
      { std::lock_guard<std::mutex> lk(mutex_); got_x_ = true; }
      cv_.notify_all();
      waiter_.join();
    }
  }

private:
  void handle_request(const std::shared_ptr<ComputeLSQ::Request> req,
                      std::shared_ptr<ComputeLSQ::Response> resp)
  {
    const size_t M = req->a_rows.size();
    if (M < 3) {
      RCLCPP_ERROR(get_logger(), "Need at least 3 rows for an Mx3 least-squares.");
      return;
    }

    Eigen::MatrixXd A(M, 3);
    for (size_t i = 0; i < M; ++i) {
      A(i,0) = req->a_rows[i].x;
      A(i,1) = req->a_rows[i].y;
      A(i,2) = req->a_rows[i].z;
    }
    Eigen::Vector3d b(req->b.x, req->b.y, req->b.z);

    // Least squares x = argmin ||Ax - b||
    Eigen::Vector3d x = A.colPivHouseholderQr().solve(b);

    // Random R' and d'
    std::mt19937 rng{std::random_device{}()};
    std::uniform_real_distribution<double> unif(-1.0, 1.0);
    std::uniform_real_distribution<double> angle(0.0, M_PI);

    Eigen::Vector3d axis(unif(rng), unif(rng), unif(rng));
    if (axis.norm() < 1e-6) axis = Eigen::Vector3d(1,0,0);
    axis.normalize();
    double theta = angle(rng);
    Eigen::Quaterniond q(Eigen::AngleAxisd(theta, axis));
    q.normalize();

    Eigen::Vector3d d(unif(rng), unif(rng), unif(rng));
    Eigen::Vector3d xprime = q * x + d;

    geometry_msgs::msg::Vector3 x_p;
    x_p.x = xprime.x(); x_p.y = xprime.y(); x_p.z = xprime.z();
    geometry_msgs::msg::Quaternion q_p;
    q_p.x = q.x(); q_p.y = q.y(); q_p.z = q.z(); q_p.w = q.w();
    geometry_msgs::msg::Vector3 d_p;
    d_p.x = d.x(); d_p.y = d.y(); d_p.z = d.z();

    resp->x_prime = x_p;
    resp->r_prime = q_p;
    resp->d_prime = d_p;

    RCLCPP_INFO(get_logger(),
      "Solved x = [%.6f, %.6f, %.6f]; sent x' = [%.6f, %.6f, %.6f]",
      x.x(), x.y(), x.z(), xprime.x(), xprime.y(), xprime.z());
  }

  rclcpp::Service<ComputeLSQ>::SharedPtr service_;
  rclcpp::Subscription<geometry_msgs::msg::Vector3>::SharedPtr sub_;
  std::thread waiter_;
  std::mutex mutex_;
  std::condition_variable cv_;
  geometry_msgs::msg::Vector3 last_x_;
  bool got_x_{false};
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LsqServer>());
  rclcpp::shutdown();
  return 0;
}
