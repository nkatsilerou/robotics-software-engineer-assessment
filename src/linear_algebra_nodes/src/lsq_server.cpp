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

using namespace std;
using ComputeLSQ = linear_algebra_service::srv::ComputeLSQ;

class LsqServer : public rclcpp::Node {
public:
  LsqServer() : rclcpp::Node("lsq_server") {

    std::random_device rd;
    rng_ = std::mt19937(rd());

    // create service
    service_ = create_service<ComputeLSQ>(
      "compute_lsq",
       [this](const ComputeLSQ::Request::SharedPtr req,
             ComputeLSQ::Response::SharedPtr resp)
      {
        this->handle_request(req, resp);
      });

    //subsribe to the client's published x
    sub_ = create_subscription<geometry_msgs::msg::Vector3>(
      "/x_estimated", 10,
      [this](const geometry_msgs::msg::Vector3 & msg)
        {
          lock_guard<mutex> lk(mutex_);
          last_x_ = msg;
          got_x_ = true;
          cv_.notify_one();
        });

    // start a simple waiting thread that prints when a message arrives
    waiter_thread_ = std::thread(&LsqServer::waitLoop, this);

    RCLCPP_INFO(get_logger(), "lsq_server ready (service: compute_lsq, sub: /x_estimated)");
  }

  ~LsqServer() override {
    if (waiter_thread_.joinable()) 
    {
      {
        lock_guard<mutex> lk(mutex_);
        got_x_ = true;
      }
      cv_.notify_all();
      waiter_thread_.join();
    }
  }

private:
  void waitLoop()
  {
    unique_lock<mutex> lk(mutex_);
    while (rclcpp::ok())
    {
      cv_.wait(lk, [this]{ return got_x_ || !rclcpp::ok(); });
      if (!rclcpp::ok()) break;
      RCLCPP_INFO(this->get_logger(),
        "Server received x on /x_estimated: [%.6f, %.6f, %.6f]",
        last_x_.x, last_x_.y, last_x_.z);
      got_x_ = false;
    }
  }

  void handle_request(const std::shared_ptr<ComputeLSQ::Request> req,
                      std::shared_ptr<ComputeLSQ::Response> resp)
  {
    size_t M = req->a_rows.size();
    if (M < 3) {
      RCLCPP_ERROR(get_logger(), "Need at least 3 rows for an Mx3 least-squares.");
      return;
    }

    // build A (Mx3) and b (3x1)
    Eigen::MatrixXd A(M, 3);
    for (size_t i = 0; i < M; ++i) {
      A(i,0) = req->a_rows[i].x;
      A(i,1) = req->a_rows[i].y;
      A(i,2) = req->a_rows[i].z;
    }
    Eigen::Vector3d b(req->b.x, req->b.y, req->b.z);

    // Least squares x = argmin ||Ax - b||
    Eigen::Vector3d x = A.colPivHouseholderQr().solve(b);

    //make a random rotation R' and translation d'
    std::uniform_real_distribution<double> unif(-1.0, 1.0);
    std::uniform_real_distribution<double> angle(0.0, M_PI);

    Eigen::Vector3d axis(unif(rng_), unif(rng_), unif(rng_));
    if (axis.norm() < 1e-6) axis = Eigen::Vector3d(1,0,0);
    axis.normalize();
    double theta = angle(rng_);
    Eigen::Quaterniond q(Eigen::AngleAxisd(theta, axis));
    q.normalize();

    Eigen::Vector3d d(unif(rng_), unif(rng_), unif(rng_));

    //x' = R' * x + d'
    Eigen::Vector3d xp = q * x + d;

    //fill response 
    geometry_msgs::msg::Vector3 x_prime;
    x_prime.x = xp.x(); x_prime.y = xp.y(); x_prime.z = xp.z();
    geometry_msgs::msg::Quaternion r_prime;
    r_prime.x = q.x(); r_prime.y = q.y(); r_prime.z = q.z(); r_prime.w = q.w();
    geometry_msgs::msg::Vector3 d_prime;
    d_prime.x = d.x(); d_prime.y = d.y(); d_prime.z = d.z();

    resp->x_prime = x_prime;
    resp->r_prime = r_prime;
    resp->d_prime = d_prime;

    RCLCPP_INFO(get_logger(),
      "Solved x = [%.6f, %.6f, %.6f]; sent x' = [%.6f, %.6f, %.6f]",
      x.x(), x.y(), x.z(), xp.x(), xp.y(), xp.z());
  }
private:
  rclcpp::Service<ComputeLSQ>::SharedPtr service_;
  rclcpp::Subscription<geometry_msgs::msg::Vector3>::SharedPtr sub_;
  std::thread waiter_thread_;
  std::mutex mutex_;
  std::condition_variable cv_;
  geometry_msgs::msg::Vector3 last_x_;
  bool got_x_{false};
  
  std::mt19937 rng_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<LsqServer>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
