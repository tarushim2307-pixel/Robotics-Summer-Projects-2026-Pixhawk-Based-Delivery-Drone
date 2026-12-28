// Arm, climb to a target altitude, hold, then land, using PX4's own flight modes.
//
// If the pilot or a failsafe selects another mode, the node stops for good and
// sends nothing more.

#include <chrono>
#include <memory>
#include <string>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "mavros_msgs/msg/state.hpp"
#include "mavros_msgs/srv/command_bool.hpp"
#include "mavros_msgs/srv/param_set_v2.hpp"
#include "mavros_msgs/srv/set_mode.hpp"
#include "rcl_interfaces/msg/parameter_type.hpp"
#include "rclcpp/rclcpp.hpp"

using namespace std::chrono_literals;
using mavros_msgs::srv::CommandBool;
using mavros_msgs::srv::ParamSetV2;
using mavros_msgs::srv::SetMode;

// PX4 mode names, as MAVROS spells them.
constexpr char TAKEOFF_MODE[] = "AUTO.TAKEOFF";
constexpr char HOLD_MODE[] = "AUTO.LOITER";
constexpr char LAND_MODE[] = "AUTO.LAND";

enum class MissionState
{
  SETUP,      // Set PX4's takeoff altitude
  ARMING,
  TAKEOFF,    // Request takeoff mode
  CLIMBING,
  HOLDING,
  LANDING,
  DONE
};

class AltitudeHoldNode : public rclcpp::Node
{
public:
  AltitudeHoldNode()
  : Node("altitude_hold_node")
  {
    target_altitude_ = declare_parameter("target_altitude", 10.0);
    hold_time_ = declare_parameter("hold_time", 10.0);

    const auto qos = rclcpp::QoS(10).best_effort();
    state_sub_ = create_subscription<mavros_msgs::msg::State>(
      "/mavros/state", qos,
      [this](mavros_msgs::msg::State::ConstSharedPtr msg) {vehicle_ = *msg;});
    pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      "/mavros/local_position/pose", qos,
      [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr msg) {
        z_ = msg->pose.position.z;
        have_pose_ = true;
      });

    param_client_ = create_client<ParamSetV2>("/mavros/param/set");
    arm_client_ = create_client<CommandBool>("/mavros/cmd/arming");
    mode_client_ = create_client<SetMode>("/mavros/set_mode");

    timer_ = create_wall_timer(100ms, [this]() {mission_loop();});
    RCLCPP_INFO(get_logger(), "Waiting for the flight controller and position...");
  }

private:
  void mission_loop()
  {
    if (!vehicle_.connected || !have_pose_ || state_ == MissionState::DONE) {
      return;
    }

    const bool in_flight = state_ == MissionState::TAKEOFF ||
      state_ == MissionState::CLIMBING || state_ == MissionState::HOLDING ||
      state_ == MissionState::LANDING;
    if (in_flight && !vehicle_.armed) {
      finish(state_ == MissionState::LANDING ? "Landed and disarmed." : "Disarmed early.");
      return;
    }

    const double altitude = z_ - ground_z_;
    switch (state_) {
      case MissionState::SETUP:
        // PX4 climbs to MIS_TAKEOFF_ALT (2.5 m by default) in takeoff mode.
        if (request_due()) {
          set_takeoff_altitude();
        }
        break;

      case MissionState::ARMING:
        if (vehicle_.armed) {
          mode_before_takeoff_ = vehicle_.mode;
          enter(MissionState::TAKEOFF, "Armed. Taking off.");
        } else {
          ground_z_ = z_;
          if (request_due()) {
            arm();
          }
        }
        break;

      case MissionState::TAKEOFF:
        if (vehicle_.mode == TAKEOFF_MODE) {
          enter(MissionState::CLIMBING, "Climbing.");
        } else if (vehicle_.mode != mode_before_takeoff_) {
          finish("Another mode was selected.");
        } else if (request_due()) {
          set_mode(TAKEOFF_MODE);
        }
        break;

      case MissionState::CLIMBING:
        RCLCPP_INFO_THROTTLE(
          get_logger(), *get_clock(), 1000, "Climbing: %.2f / %.2f m", altitude, target_altitude_);
        // PX4 switches from takeoff to hold by itself at the top of the climb.
        if (vehicle_.mode != TAKEOFF_MODE && vehicle_.mode != HOLD_MODE) {
          finish("Another mode was selected.");
        } else if (altitude >= target_altitude_ - 0.5) {
          hold_start_ = now();
          enter(MissionState::HOLDING, "Target altitude reached. Holding.");
        }
        break;

      case MissionState::HOLDING:
        if (vehicle_.mode != TAKEOFF_MODE && vehicle_.mode != HOLD_MODE) {
          finish("Another mode was selected.");
        } else if ((now() - hold_start_).seconds() >= hold_time_) {
          enter(MissionState::LANDING, "Hold complete. Landing.");
        } else if (vehicle_.mode == TAKEOFF_MODE && request_due()) {
          set_mode(HOLD_MODE);
        }
        break;

      case MissionState::LANDING:
        if (vehicle_.mode == LAND_MODE) {
          landing_started_ = true;
        } else if (landing_started_ ||
          (vehicle_.mode != TAKEOFF_MODE && vehicle_.mode != HOLD_MODE))
        {
          finish("Another mode was selected.");
        } else if (request_due()) {
          set_mode(LAND_MODE);
        }
        break;

      case MissionState::DONE:
        break;
    }
  }

  void enter(MissionState next, const char * message)
  {
    RCLCPP_INFO(get_logger(), "%s", message);
    state_ = next;
    last_request_.reset();
  }

  void finish(const char * reason)
  {
    RCLCPP_INFO(get_logger(), "%s Test finished; no more commands will be sent.", reason);
    state_ = MissionState::DONE;
  }

  // Limits each kind of request to one per second.
  bool request_due()
  {
    const auto t = std::chrono::steady_clock::now();
    if (last_request_ && t - *last_request_ < 1s) {
      return false;
    }
    last_request_ = std::make_unique<std::chrono::steady_clock::time_point>(t);
    return true;
  }

  void set_takeoff_altitude()
  {
    if (!param_client_->service_is_ready()) {
      RCLCPP_WARN(get_logger(), "Waiting for the MAVROS parameter service...");
      return;
    }
    auto request = std::make_shared<ParamSetV2::Request>();
    request->force_set = true;
    request->param_id = "MIS_TAKEOFF_ALT";
    request->value.type = rcl_interfaces::msg::ParameterType::PARAMETER_DOUBLE;
    request->value.double_value = target_altitude_;
    param_client_->async_send_request(
      request, [this](rclcpp::Client<ParamSetV2>::SharedFuture future) {
        if (!future.get()->success) {
          RCLCPP_ERROR(get_logger(), "Could not set MIS_TAKEOFF_ALT. Retrying.");
        } else if (state_ == MissionState::SETUP) {
          enter(MissionState::ARMING, "Takeoff altitude set. Arming.");
        }
      });
  }

  void arm()
  {
    if (!arm_client_->service_is_ready()) {
      return;
    }
    auto request = std::make_shared<CommandBool::Request>();
    request->value = true;
    arm_client_->async_send_request(
      request, [this](rclcpp::Client<CommandBool>::SharedFuture future) {
        if (!future.get()->success) {
          RCLCPP_ERROR(get_logger(), "Arming was rejected. Check QGroundControl for the reason.");
        }
      });
  }

  void set_mode(const std::string & mode)
  {
    if (!mode_client_->service_is_ready()) {
      return;
    }
    auto request = std::make_shared<SetMode::Request>();
    request->custom_mode = mode;
    mode_client_->async_send_request(
      request, [this, mode](rclcpp::Client<SetMode>::SharedFuture future) {
        if (!future.get()->mode_sent) {
          RCLCPP_ERROR(get_logger(), "Could not request mode %s.", mode.c_str());
        }
      });
  }

  double target_altitude_;
  double hold_time_;

  MissionState state_ = MissionState::SETUP;
  mavros_msgs::msg::State vehicle_;
  std::string mode_before_takeoff_;
  bool have_pose_ = false;
  bool landing_started_ = false;
  double z_ = 0.0;
  double ground_z_ = 0.0;
  rclcpp::Time hold_start_;
  std::unique_ptr<std::chrono::steady_clock::time_point> last_request_;

  rclcpp::Subscription<mavros_msgs::msg::State>::SharedPtr state_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_;
  rclcpp::Client<ParamSetV2>::SharedPtr param_client_;
  rclcpp::Client<CommandBool>::SharedPtr arm_client_;
  rclcpp::Client<SetMode>::SharedPtr mode_client_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<AltitudeHoldNode>());
  rclcpp::shutdown();
  return 0;
}
