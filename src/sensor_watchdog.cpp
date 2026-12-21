#include <cstdio>
#include "sensor_health.hpp"

using std::placeholders::_1;
using namespace std::chrono_literals;

class SensorWatchdog : public rclcpp::Node{
  public:
    SensorWatchdog() : Node("sensor_watchdog"){

      //log 발행자
      log_pub_ = this->create_publisher<std_msgs::msg::String>("Sensor_Watchdog", 10);
      log_timer_ = this->create_wall_timer(
        100ms, std::bind(&SensorWatchdog::log_callback, this)
      );

    }
    
  private:
    void log_callback(){
      auto log = std_msgs::msg::String();
      rclcpp::Time now = this->now();
      int64_t now_nano = now.nanoseconds();

      log.data = std::to_string(now_nano);
      RCLCPP_INFO(this->get_logger(), "No Problem : %s", log.data.c_str());
      log_pub_->publish(log);
    }
    rclcpp::TimerBase::SharedPtr log_timer_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr log_pub_;
};


int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SensorWatchdog>());
  rclcpp::shutdown();
  return 0;
}
