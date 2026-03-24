#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <pigpiod_if2.h>
#include <vector>
#include <string>
#include <mutex>

// Global variables for interrupt callbacks
std::vector<int64_t> g_encoder_counts(2, 0);
std::mutex g_encoder_mutex;
static int g_pigpio_handle = -1;

// Interrupt callback functions
void encoder_left_callback(int pi, unsigned user_gpio, unsigned level, uint32_t tick) {
  if (level == 1) {  // Rising edge
    std::lock_guard<std::mutex> lock(g_encoder_mutex);
    g_encoder_counts[0]++;
  }
}

void encoder_right_callback(int pi, unsigned user_gpio, unsigned level, uint32_t tick) {
  if (level == 1) {
    std::lock_guard<std::mutex> lock(g_encoder_mutex);
    g_encoder_counts[1]++;
  }
}

class OpticalEncoderNode : public rclcpp::Node
{
public:
  OpticalEncoderNode()
  : Node("optical_encoder_node")
  {
    // Declare parameters for optical encoders
    this->declare_parameter("encoder_pins", std::vector<int64_t>{17, 18});
    this->declare_parameter("pulses_per_revolution", 20); // LM393
    this->declare_parameter("wheel_radius", 0.05);
    this->declare_parameter("publish_rate", 50.0);

    // Get parameters
    auto pin_params = this->get_parameter("encoder_pins").as_integer_array();
    encoder_pins_.assign(pin_params.begin(), pin_params.end());
    ppr_ = this->get_parameter("pulses_per_revolution").as_int();
    wheel_radius_ = this->get_parameter("wheel_radius").as_double();
    double pub_rate = this->get_parameter("publish_rate").as_double();

    velocities_.resize(2, 0.0);
    last_encoder_counts_.resize(2, 0);

    if ((g_pigpio_handle = pigpio_start(NULL, NULL)) < 0) {
      RCLCPP_ERROR(this->get_logger(), "Failed to start pigpio daemon interface. Make sure pigpiod is running: sudo pigpiod");
      rclcpp::shutdown();
      return;
    }

    if (encoder_pins_.size() >= 1 && encoder_pins_[0] >= 0) {
      set_mode(g_pigpio_handle, encoder_pins_[0], PI_INPUT);
      set_pull_up_down(g_pigpio_handle, encoder_pins_[0], PI_PUD_UP);
      callback(g_pigpio_handle, encoder_pins_[0], RISING_EDGE, encoder_left_callback);
    }
    if (encoder_pins_.size() >= 2 && encoder_pins_[1] >= 0) {
      set_mode(g_pigpio_handle, encoder_pins_[1], PI_INPUT);
      set_pull_up_down(g_pigpio_handle, encoder_pins_[1], PI_PUD_UP);
      callback(g_pigpio_handle, encoder_pins_[1], RISING_EDGE, encoder_right_callback);
    }

    joint_state_pub_ = this->create_publisher<sensor_msgs::msg::JointState>("optical_joint_states", 10);
    velocity_pub_ = this->create_publisher<std_msgs::msg::Float64MultiArray>("optical_wheel_velocities", 10);

    auto timer_interval = std::chrono::duration<double>(1.0 / pub_rate);
    timer_ = this->create_wall_timer(
      std::chrono::duration_cast<std::chrono::milliseconds>(timer_interval),
      std::bind(&OpticalEncoderNode::publishEncoderData, this));

    last_time_ = this->now();

    RCLCPP_INFO(this->get_logger(), "Optical Encoder node started with PPR: %d", ppr_);
  }

  ~OpticalEncoderNode()
  {
    if (g_pigpio_handle >= 0) {
      pigpio_stop(g_pigpio_handle);
      g_pigpio_handle = -1;
    }
  }

private:
  void publishEncoderData()
  {
    auto current_time = this->now();
    double dt = (current_time - last_time_).seconds();
    if (dt <= 0) return;

    std::lock_guard<std::mutex> lock(g_encoder_mutex);

    for (size_t i = 0; i < 2 && i < encoder_pins_.size(); ++i) {
      int64_t delta_counts = g_encoder_counts[i] - last_encoder_counts_[i];
      double revolutions = static_cast<double>(delta_counts) / ppr_;
      double angular_vel = (revolutions * 2.0 * M_PI) / dt;
      velocities_[i] = angular_vel * wheel_radius_;
      last_encoder_counts_[i] = g_encoder_counts[i];
    }

    auto joint_msg = sensor_msgs::msg::JointState();
    joint_msg.header.stamp = current_time;
    joint_msg.name = {"front_left_wheel", "front_right_wheel"};
    joint_msg.position.resize(2, 0.0);
    joint_msg.velocity = velocities_;
    joint_state_pub_->publish(joint_msg);

    auto vel_msg = std_msgs::msg::Float64MultiArray();
    vel_msg.data = velocities_;
    velocity_pub_->publish(vel_msg);

    last_time_ = current_time;
  }

  std::vector<int> encoder_pins_;
  std::vector<int64_t> last_encoder_counts_;
  std::vector<double> velocities_;
  int ppr_;
  double wheel_radius_;
  
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr velocity_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Time last_time_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<OpticalEncoderNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
