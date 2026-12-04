#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <future>
#include <memory>
#include <mutex>
#include <queue>
#include <string>
#include <thread>
#include <vector>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/quaternion.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/path.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "nav2_msgs/srv/clear_entire_costmap.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/u_int8.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "tf2/time.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

#include "person_kalman_filter.hpp"

namespace
{
constexpr const char * kNoPerson = "NO_PERSON";

struct Person
{
  int id{-1};
  bool is_operator{false};
  double x{0.0};
  double y{0.0};
  bool is_back{false};
  double bbox_x{0.0};
  double bbox_y{0.0};
  double bbox_w{0.0};
  double bbox_h{0.0};
};

struct Bag
{
  double x{0.0};
  double y{0.0};
  double cx{0.0};
  double cy{0.0};
  bool has_bbox{false};
};

std::string trim(const std::string & s)
{
  const char * ws = " \t\r\n";
  const auto first = s.find_first_not_of(ws);
  if (first == std::string::npos) {return "";}
  const auto last = s.find_last_not_of(ws);
  return s.substr(first, last - first + 1);
}

std::vector<std::string> split_char(const std::string & s, char delim)
{
  std::vector<std::string> out;
  std::string item;
  for (const char c : s) {
    if (c == delim) {
      out.push_back(item);
      item.clear();
    } else {
      item.push_back(c);
    }
  }
  out.push_back(item);
  return out;
}

geometry_msgs::msg::Quaternion yaw_to_quat(double yaw)
{
  geometry_msgs::msg::Quaternion q;
  q.x = 0.0;
  q.y = 0.0;
  q.z = std::sin(yaw / 2.0);
  q.w = std::cos(yaw / 2.0);
  return q;
}

inline double normalize_angle(double angle)
{
  while (angle > M_PI) angle -= 2.0 * M_PI;
  while (angle < -M_PI) angle += 2.0 * M_PI;
  return angle;
}

std::vector<Bag> parse_bags(const std::string & data)
{
  std::vector<Bag> bags;
  for (const auto & chunk : split_char(data, ';')) {
    const auto fields = split_char(chunk, '|');
    if (fields.size() < 2) continue;
    double cx = 0.0;
    double cy = 0.0;
    bool has_bbox = false;
    if (fields[0].rfind("bag:", 0) == 0 && fields[0].size() > 4) {
      const auto bbox_vals = split_char(fields[0].substr(4), ',');
      if (bbox_vals.size() >= 4) {
        try {
          const double bx_px = std::stod(bbox_vals[0]);
          const double by_px = std::stod(bbox_vals[1]);
          const double bw_px = std::stod(bbox_vals[2]);
          const double bh_px = std::stod(bbox_vals[3]);
          cx = bx_px + bw_px * 0.5;
          cy = by_px + bh_px * 0.5;
          has_bbox = (bw_px > 0.0 && bh_px > 0.0);
        } catch (...) {}
      }
    }
    const auto xyz = split_char(fields[1], ',');
    if (xyz.size() >= 2) {
      try {
        const double bx = std::stod(xyz[0]);
        const double by = std::stod(xyz[1]);
        if (std::isfinite(bx) && std::isfinite(by)) {
          bags.push_back({bx, by, cx, cy, has_bbox});
        }
      } catch (...) {}
    }
  }
  return bags;
}

std::string find_bt_xml()
{
  try {
    const auto share = ament_index_cpp::get_package_share_directory("help_me_carry");
    const auto candidate = std::filesystem::path(share) / "behavior_trees" / "follow_person.xml";
    if (std::filesystem::is_regular_file(candidate)) {
      return candidate.string();
    }
  } catch (...) {}
  return "";
}

std::vector<Person> parse_persons(const std::string & data)
{
  std::vector<Person> out;
  if (data.empty() || data == kNoPerson) {return out;}

  std::size_t start = 0;
  while (start <= data.size()) {
    const std::size_t end = data.find(';', start);
    const std::string chunk = trim(
      data.substr(start, end == std::string::npos ? std::string::npos : end - start));
    start = (end == std::string::npos) ? data.size() + 1 : end + 1;

    std::string prefix;
    if (chunk.rfind("operator:", 0) == 0) {
      prefix = "operator:";
    } else if (chunk.rfind("person:", 0) == 0) {
      prefix = "person:";
    } else {
      continue;
    }
    const auto fields = split_char(chunk, '|');
    if (fields.size() < 2) {continue;}

    Person p;
    p.is_operator = (prefix == "operator:");
    p.id = -1;
    p.is_back = false;

    // fields[0] berisi "<label>:<bbox_x>,<bbox_y>,<bbox_w>,<bbox_h>"
    if (fields[0].size() > prefix.size()) {
      const auto bbox_str = fields[0].substr(prefix.size());
      const auto bbox_vals = split_char(bbox_str, ',');
      if (bbox_vals.size() >= 4) {
        try {
          p.bbox_x = std::stod(bbox_vals[0]);
          p.bbox_y = std::stod(bbox_vals[1]);
          p.bbox_w = std::stod(bbox_vals[2]);
          p.bbox_h = std::stod(bbox_vals[3]);
        } catch (...) {}
      }
    }
    for (size_t fi = 2; fi < fields.size(); ++fi) {
      const auto & f = fields[fi];
      if (f.rfind("id=", 0) == 0) {
        try {
          p.id = std::stoi(f.substr(3));
        } catch (...) {}
      } else if (f.rfind("back=", 0) == 0) {
        const auto val = f.substr(5);
        p.is_back = (val == "1" || val == "true");
      }
    }
    try {
      const auto xyz = split_char(fields[1], ',');
      if (xyz.size() < 2) {continue;}
      p.x = std::stod(xyz[0]);
      p.y = std::stod(xyz[1]);
      if (!std::isfinite(p.x) || !std::isfinite(p.y)) {
        continue;
      }
    } catch (const std::exception &) {
      continue;
    }
    out.push_back(p);
  }
  return out;
}
}  // namespace

class HelpMeCarryNode : public rclcpp::Node
{
public:
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using GoalHandle = rclcpp_action::ClientGoalHandle<NavigateToPose>;
  using Trigger = std_srvs::srv::Trigger;

  explicit HelpMeCarryNode(const std::string & node_name = "help_me_carry_node")
  : Node(node_name)
  {
    // Topics & Frames
    person_topic_ = declare_parameter<std::string>("person_topic", "/vision/person_label");
    person_back_topic_ = declare_parameter<std::string>("person_back_topic", "/vision/person_back");
    gesture_topic_ = declare_parameter<std::string>("gesture_topic", "/vision/gesture");
    bag_topic_ = declare_parameter<std::string>("bag_topic", "/vision/bag_detections");
    yaw_topic_ = declare_parameter<std::string>("yaw_topic", "/vision/yaw_deg");
    cmd_vel_topic_ = declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel");
    nav_cmd_vel_topic_ = declare_parameter<std::string>("nav_cmd_vel_topic", "/nav_cmd_vel");
    path_topic_ = declare_parameter<std::string>("path_topic", "/following_path");
    plan_topic_ = declare_parameter<std::string>("plan_topic", "/plan");
    goal_update_topic_ = declare_parameter<std::string>("goal_update_topic", "/goal_update");
    action_name_ = declare_parameter<std::string>("action_name", "navigate_to_pose");
    frame_map_ = declare_parameter<std::string>("frame_map", "map");
    frame_base_ = declare_parameter<std::string>("frame_base", "base_link");
    scan_topic_ = declare_parameter<std::string>("scan_topic", "/scan");
    target_index_ = declare_parameter<int>("target_index", 0);
    bt_xml_ = declare_parameter<std::string>("follow_bt_xml", "");

    // Distances & Timeouts
    strict_id_lock_ = declare_parameter<bool>("strict_id_lock", true);
    stop_distance_ = declare_parameter<double>("follow_stop_distance", 0.5);
    start_distance_ = declare_parameter<double>("follow_start_distance", 0.7);
    operator_approach_distance_ = declare_parameter<double>("operator_approach_distance", stop_distance_);
    operator_approach_speed_ = declare_parameter<double>("operator_approach_speed", 0.25);
    operator_approach_timeout_ = declare_parameter<double>("operator_approach_timeout", 15.0);
    bag_stop_distance_ = declare_parameter<double>("bag_stop_distance", 0.60);
    bag_frame_width_ = declare_parameter<double>("bag_frame_width", 672.0);
    bag_frame_height_ = declare_parameter<double>("bag_frame_height", 376.0);
    bag_crosshair_x_offset_px_ = declare_parameter<double>("bag_crosshair_x_offset_px", 0.0);
    bag_crosshair_y_offset_px_ = declare_parameter<double>("bag_crosshair_y_offset_px", 0.0);
    bag_center_deadband_px_ = declare_parameter<double>("bag_center_deadband_px", 15.0);
    bag_align_tol_left_px_ = declare_parameter<double>("bag_align_tol_left_px", 8.0);
    bag_align_tol_right_px_ = declare_parameter<double>("bag_align_tol_right_px", 8.0);
    max_range_ = declare_parameter<double>("max_follow_range", 3.0);
    max_lost_time_ = declare_parameter<double>("max_lost_time", 3.0);
    occlusion_timeout_ = declare_parameter<double>("occlusion_timeout", 1.5);
    step_back_person_distance_ = declare_parameter<double>("step_back_person_distance", 1.8);
    step_back_speed_ = declare_parameter<double>("step_back_speed", 0.25);
    step_back_timeout_ = declare_parameter<double>("step_back_timeout", 30.0);
    step_back_target_bags_ = declare_parameter<int>("step_back_target_bags", 2);
    step_back_bag_keep_sec_ = declare_parameter<double>("step_back_bag_keep_sec", 1.0);

    // Speed Limits & PID Gains
    min_vx_ = declare_parameter<double>("min_vx", 0.08);
    max_vx_ = declare_parameter<double>("max_vx", 0.32);
    max_vy_ = declare_parameter<double>("max_vy", 0.22);
    max_wz_ = declare_parameter<double>("max_wz", 0.40);
    occlusion_max_vx_ = declare_parameter<double>("occlusion_max_vx", 0.22);
    kp_dist_ = declare_parameter<double>("kp_dist", 0.45);
    kp_yaw_ = declare_parameter<double>("kp_yaw", 0.75);
    kd_yaw_ = declare_parameter<double>("kd_yaw", 0.15);
    deadband_moving_ = declare_parameter<double>("deadband_moving", 0.04);
    deadband_stop_ = declare_parameter<double>("deadband_stop", 0.12);

    // Smoothing & Filtering
    alpha_v_ = declare_parameter<double>("alpha_v", 0.35);
    alpha_w_ = declare_parameter<double>("alpha_w", 0.40);
    bearing_beta_ = declare_parameter<double>("bearing_beta", 0.35);

    // Obstacle Avoidance & Safety Corridor
    enable_avoidance_ = declare_parameter<bool>("enable_avoidance", true);
    obstacle_distance_ = declare_parameter<double>("obstacle_distance", 0.85);
    footprint_radius_ = declare_parameter<double>("footprint_radius", 0.40);
    min_stop_x_ = declare_parameter<double>("min_stop_x", 0.48);
    corridor_width_ = declare_parameter<double>("corridor_width", 0.38);
    bypass_theta_offset_deg_ = declare_parameter<double>("bypass_theta_offset_deg", 10.0);
    peeking_avoid_dist_ = declare_parameter<double>("peeking_avoid_dist", 1.10);
    peeking_strafe_speed_ = declare_parameter<double>("peeking_strafe_speed", 0.22);
    peeking_timeout_ = declare_parameter<double>("peeking_timeout", 4.0);

    // Kalman Filter Tuning & 360° LiDAR Fusion
    kf_process_noise_ = declare_parameter<double>("kf_process_noise", 1.2);
    kf_measurement_noise_ = declare_parameter<double>("kf_measurement_noise", 0.15);
    kf_ = help_me_carry::PersonKalmanFilter(kf_process_noise_, kf_measurement_noise_);
    enable_lidar_fusion_ = declare_parameter<bool>("enable_lidar_fusion", true);
    kf_lidar_noise_ = declare_parameter<double>("kf_lidar_noise", 0.25);
    lidar_leg_gate_ = declare_parameter<double>("lidar_leg_gate", 0.60);
    min_lidar_fusion_dist_ = declare_parameter<double>("min_lidar_fusion_dist", 1.2);

    // Homing Queueing & Search Parameters
    homing_queue_enabled_ = declare_parameter<bool>("homing_queue_enabled", true);
    homing_queue_search_enabled_ = declare_parameter<bool>("homing_queue_search_enabled", true);
    homing_queue_search_angle_deg_ = declare_parameter<double>("homing_queue_search_angle_deg", 20.0);
    homing_queue_search_speed_ = std::clamp(declare_parameter<double>("homing_queue_search_speed", 0.32), 0.05, 2.0);
    homing_queue_distance_ = declare_parameter<double>("homing_queue_distance", 1.00);
    homing_queue_resume_distance_ = declare_parameter<double>("homing_queue_resume_distance", 2.00);
    homing_queue_corridor_ = declare_parameter<double>("homing_queue_corridor", 1.20);
    homing_queue_max_detect_dist_ = declare_parameter<double>("homing_queue_max_detect_dist", 2.50);
    homing_queue_min_persons_ = declare_parameter<int>("homing_queue_min_persons", 2);
    homing_queue_inter_dist_ = declare_parameter<double>("homing_queue_inter_dist", 2.00);
    homing_queue_crawl_speed_ = declare_parameter<double>("homing_queue_crawl_speed", 0.14);
    homing_queue_wait_duration_ = declare_parameter<double>("homing_queue_wait_duration", 60.0);
    homing_queue_clear_hysteresis_ = declare_parameter<double>("homing_queue_clear_hysteresis", 1.0);
    homing_queue_start_delay_ = declare_parameter<double>("homing_queue_start_delay", 5.0);
    homing_timeout_ = declare_parameter<double>("homing_timeout", 300.0);

    // Dynamic Parameter Reconfiguration Callback
    param_cb_handle_ = add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> & params) {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;
        for (const auto & p : params) {
          if (p.get_name() == "homing_queue_enabled" || p.get_name() == "enable_queue") {
            homing_queue_enabled_ = p.as_bool();
            RCLCPP_INFO(get_logger(), "\033[1;33m[PARAM]\033[0m homing_queue_enabled diatur menjadi: %s",
              homing_queue_enabled_ ? "TRUE (Fungsi antri AKTIF)" : "FALSE (Fungsi antri MATI)");
          } else if (p.get_name() == "homing_queue_search_enabled" || p.get_name() == "enable_search") {
            homing_queue_search_enabled_ = p.as_bool();
            RCLCPP_INFO(get_logger(), "\033[1;33m[PARAM]\033[0m homing_queue_search_enabled diatur menjadi: %s",
              homing_queue_search_enabled_ ? "TRUE (Fungsi search AKTIF)" : "FALSE (Fungsi search MATI)");
          } else if (p.get_name() == "homing_queue_search_angle_deg") {
            homing_queue_search_angle_deg_ = std::clamp(p.as_double(), 1.0, 180.0);
            RCLCPP_INFO(get_logger(), "\033[1;33m[PARAM]\033[0m homing_queue_search_angle_deg diatur menjadi: %.1f deg",
              homing_queue_search_angle_deg_);
          } else if (p.get_name() == "homing_queue_search_speed") {
            homing_queue_search_speed_ = std::clamp(p.as_double(), 0.05, 2.0);
            RCLCPP_INFO(get_logger(), "\033[1;33m[PARAM]\033[0m homing_queue_search_speed diatur menjadi: %.2f rad/s",
              homing_queue_search_speed_);
          } else if (p.get_name() == "homing_queue_start_delay") {
            homing_queue_start_delay_ = std::max(0.0, p.as_double());
            RCLCPP_INFO(get_logger(), "\033[1;33m[PARAM]\033[0m homing_queue_start_delay diatur menjadi: %.1f detik",
              homing_queue_start_delay_);
          }
        }
        return result;
      });

    if (bt_xml_.empty()) {
      bt_xml_ = find_bt_xml();
    }

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_, this, false);
    action_client_ = rclcpp_action::create_client<NavigateToPose>(this, action_name_);

    goal_update_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(
      goal_update_topic_, rclcpp::QoS(10).reliable());
    cmd_vel_pub_ = create_publisher<geometry_msgs::msg::Twist>(
      cmd_vel_topic_, rclcpp::QoS(10));
    path_pub_ = create_publisher<nav_msgs::msg::Path>(
      path_topic_, rclcpp::QoS(10));
    follow_status_pub_ = create_publisher<std_msgs::msg::String>(
      "/follow/status", rclcpp::QoS(10));
    clean_map_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>(
      "/map_clean", rclcpp::QoS(1).transient_local().reliable());

    clear_global_costmap_client_ = create_client<nav2_msgs::srv::ClearEntireCostmap>(
      "/global_costmap/clear_entirely_global_costmap");
    clear_local_costmap_client_ = create_client<nav2_msgs::srv::ClearEntireCostmap>(
      "/local_costmap/clear_entirely_local_costmap");

    cb_group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    rclcpp::SubscriptionOptions sub_options;
    sub_options.callback_group = cb_group_;

    helpmecarry_1_client_ = create_client<Trigger>(
      "/arm/helpmecarry_1", rclcpp::ServicesQoS(), cb_group_);
    helpmecarry_grasp_client_ = create_client<Trigger>(
      "/arm/helpmecarry_grasp", rclcpp::ServicesQoS(), cb_group_);
    helpmecarry_2_client_ = create_client<Trigger>(
      "/arm/helpmecarry_2", rclcpp::ServicesQoS(), cb_group_);
    lifter_down_client_ = create_client<Trigger>(
      "/lifter/turun", rclcpp::ServicesQoS(), cb_group_);

    lifter_state_sub_ = create_subscription<std_msgs::msg::UInt8>(
      "/lifter_state", rclcpp::QoS(10),
      [this](const std_msgs::msg::UInt8::SharedPtr msg) {
        if (!msg) {return;}
        lifter_state_.store(msg->data);
        lifter_state_received_.store(true);
      },
      sub_options);

    cmd_vel_monitor_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      cmd_vel_topic_, rclcpp::QoS(1),
      [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(cmd_vel_mon_mutex_);
        monitored_cmd_vel_ = *msg;
      }, sub_options);

    nav_cmd_vel_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      nav_cmd_vel_topic_, rclcpp::SensorDataQoS(),
      [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
        on_nav_cmd_vel(msg);
      }, sub_options);

    person_sub_ = create_subscription<std_msgs::msg::String>(
      person_topic_, rclcpp::SensorDataQoS(),
      [this](const std_msgs::msg::String::SharedPtr msg) {
        {
          std::lock_guard<std::mutex> lock(person_mutex_);
          latest_persons_ = parse_persons(msg->data);
          latest_person_time_ = now();
        }
        on_person_detected(msg);
      },
      sub_options);

    person_back_sub_ = create_subscription<std_msgs::msg::String>(
      person_back_topic_, rclcpp::SensorDataQoS(),
      [this](const std_msgs::msg::String::SharedPtr msg) {
        if (!msg || msg->data.empty()) return;
        const auto parts = split_char(msg->data, ',');
        if (parts.size() >= 2) {
          try {
            const double bx = std::stod(trim(parts[0]));
            const double by = std::stod(trim(parts[1]));
            std::lock_guard<std::mutex> lock(person_back_mutex_);
            latest_back_x_ = bx;
            latest_back_y_ = by;
            latest_back_time_ = now();
            has_back_person_ = true;
          } catch (...) {}
        }
      },
      sub_options);

    gesture_sub_ = create_subscription<std_msgs::msg::String>(
      gesture_topic_, rclcpp::SensorDataQoS(),
      [this](const std_msgs::msg::String::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(bag_mutex_);
        if (msg->data.find("LEFT") != std::string::npos ||
            msg->data.find("RIGHT") != std::string::npos ||
            msg->data.find("KIRI") != std::string::npos ||
            msg->data.find("KANAN") != std::string::npos)
        {
          latest_gesture_ = msg->data;
        }
      },
      sub_options);

    bag_sub_ = create_subscription<std_msgs::msg::String>(
      bag_topic_, rclcpp::SensorDataQoS(),
      [this](const std_msgs::msg::String::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(bag_mutex_);
        latest_bags_ = parse_bags(msg->data);
        latest_bag_time_ = now();
      },
      sub_options);

    yaw_sub_ = create_subscription<std_msgs::msg::Float64>(
      yaw_topic_, rclcpp::SensorDataQoS(),
      [this](const std_msgs::msg::Float64::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(bag_mutex_);
        current_yaw_deg_ = msg->data;
      },
      sub_options);

    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      scan_topic_, rclcpp::SensorDataQoS(),
      [this](const sensor_msgs::msg::LaserScan::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(scan_mutex_);
        latest_scan_ = msg;
      },
      sub_options);

    plan_sub_ = create_subscription<nav_msgs::msg::Path>(
      plan_topic_, rclcpp::QoS(10),
      [this](const nav_msgs::msg::Path::SharedPtr msg) {
        if (msg && !msg->poses.empty() && is_homing_active_) {
          std::lock_guard<std::mutex> lock(homing_plan_mutex_);
          latest_homing_plan_ = msg;
          // Teruskan path baru ke topic visualisasi (/following_path)
          path_pub_->publish(*msg);

          double path_len = 0.0;
          for (size_t i = 1; i < msg->poses.size(); ++i) {
            path_len += std::hypot(
              msg->poses[i].pose.position.x - msg->poses[i - 1].pose.position.x,
              msg->poses[i].pose.position.y - msg->poses[i - 1].pose.position.y);
          }

          RCLCPP_INFO_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "\033[1;36m[Homing Path]\033[0m Path homing aktif diperbarui: %zu waypoints | Panjang rute = %.2fm | Tujuan=(%.2f, %.2f)",
            msg->poses.size(), path_len,
            msg->poses.back().pose.position.x, msg->poses.back().pose.position.y);
        }
      },
      sub_options);

    start_srv_ = create_service<Trigger>(
      "/follow/person",
      [this](const std::shared_ptr<Trigger::Request>, std::shared_ptr<Trigger::Response> resp) {
        handle_start_follow(resp);
      },
      rclcpp::ServicesQoS(),
      cb_group_);

    start_follow_srv_alias_ = create_service<Trigger>(
      "/help_me_carry/start_follow",
      [this](const std::shared_ptr<Trigger::Request>, std::shared_ptr<Trigger::Response> resp) {
        handle_start_follow(resp);
      },
      rclcpp::ServicesQoS(),
      cb_group_);

    stop_srv_ = create_service<Trigger>(
      "/follow/stop",
      [this](const std::shared_ptr<Trigger::Request>, std::shared_ptr<Trigger::Response> resp) {
        handle_stop_follow(resp);
      },
      rclcpp::ServicesQoS(),
      cb_group_);

    stop_follow_srv_alias_ = create_service<Trigger>(
      "/help_me_carry/stop_follow",
      [this](const std::shared_ptr<Trigger::Request>, std::shared_ptr<Trigger::Response> resp) {
        handle_stop_follow(resp);
      },
      rclcpp::ServicesQoS(),
      cb_group_);

    align_bag_srv_ = create_service<Trigger>(
      "/task/align_bag",
      [this](const std::shared_ptr<Trigger::Request> req, std::shared_ptr<Trigger::Response> resp) {
        handle_align_bag(req, resp);
      },
      rclcpp::ServicesQoS(),
      cb_group_);

    step_back_srv_ = create_service<Trigger>(
      "/task/step_back",
      [this](const std::shared_ptr<Trigger::Request> req, std::shared_ptr<Trigger::Response> resp) {
        handle_step_back(req, resp);
      },
      rclcpp::ServicesQoS(),
      cb_group_);

    step_back_srv_alias_ = create_service<Trigger>(
      "/help_me_carry/step_back",
      [this](const std::shared_ptr<Trigger::Request> req, std::shared_ptr<Trigger::Response> resp) {
        handle_step_back(req, resp);
      },
      rclcpp::ServicesQoS(),
      cb_group_);

    approach_operator_srv_ = create_service<Trigger>(
      "/task/approach_operator",
      [this](const std::shared_ptr<Trigger::Request> req, std::shared_ptr<Trigger::Response> resp) {
        handle_approach_operator(req, resp);
      },
      rclcpp::ServicesQoS(),
      cb_group_);

    approach_operator_srv_alias_ = create_service<Trigger>(
      "/help_me_carry/approach_operator",
      [this](const std::shared_ptr<Trigger::Request> req, std::shared_ptr<Trigger::Response> resp) {
        handle_approach_operator(req, resp);
      },
      rclcpp::ServicesQoS(),
      cb_group_);

    rotate_safe_srv_ = create_service<Trigger>(
      "/task/rotate_safe",
      [this](const std::shared_ptr<Trigger::Request> req, std::shared_ptr<Trigger::Response> resp) {
        handle_rotate_safe(req, resp);
      },
      rclcpp::ServicesQoS(),
      cb_group_);

    rotate_safe_srv_alias_ = create_service<Trigger>(
      "/help_me_carry/rotate_safe",
      [this](const std::shared_ptr<Trigger::Request> req, std::shared_ptr<Trigger::Response> resp) {
        handle_rotate_safe(req, resp);
      },
      rclcpp::ServicesQoS(),
      cb_group_);

    homing_srv_ = create_service<Trigger>(
      "/homing",
      [this](const std::shared_ptr<Trigger::Request> req, std::shared_ptr<Trigger::Response> resp) {
        handle_homming(req, resp);
      },
      rclcpp::ServicesQoS(),
      cb_group_);

    watchdog_timer_ = create_wall_timer(
      std::chrono::milliseconds(500), [this]() { check_safety_watchdog(); });

    map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      "/map", rclcpp::QoS(1).reliable(),
      [this](const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
        if (!msg) return;
        RCLCPP_INFO_ONCE(
          get_logger(),
          "\033[1;32m[MapClean]\033[0m Menerima /map (%ux%u), mulai publish /map_clean (1 Hz)...",
          msg->info.width, msg->info.height);
        bool first_map = false;
        {
          std::lock_guard<std::mutex> lock(raw_map_mutex_);
          first_map = !latest_raw_map_;
          latest_raw_map_ = msg;
        }
        if (first_map) {
          publish_cleaned_map();
        }
      },
      sub_options);

    map_clean_timer_ = create_wall_timer(
      std::chrono::milliseconds(1000), [this]() { publish_cleaned_map(); });

    RCLCPP_INFO(
      get_logger(),
      "help_me_carry_node siap! Jarak aman: %.2f m | XML BT: %s",
      stop_distance_, bt_xml_.c_str());
  }

private:
  void publish_cleaned_map()
  {
    nav_msgs::msg::OccupancyGrid::SharedPtr raw_map;
    {
      std::lock_guard<std::mutex> lock(raw_map_mutex_);
      raw_map = latest_raw_map_;
    }
    if (!raw_map || raw_map->data.empty() || raw_map->info.resolution <= 0.0f) {
      return;
    }

    sensor_msgs::msg::LaserScan::SharedPtr scan;
    {
      std::lock_guard<std::mutex> lock(scan_mutex_);
      scan = latest_scan_;
    }

    auto cleaned = *raw_map;
    if (scan && !scan->ranges.empty()) {
      try {
        auto tf_map_laser = tf_buffer_->lookupTransform(
          raw_map->header.frame_id.empty() ? frame_map_ : raw_map->header.frame_id,
          scan->header.frame_id,
          tf2::TimePointZero);

        const double lx = tf_map_laser.transform.translation.x;
        const double ly = tf_map_laser.transform.translation.y;
        const auto & rq = tf_map_laser.transform.rotation;
        const double lyaw = std::atan2(
          2.0 * (rq.w * rq.z + rq.x * rq.y),
          1.0 - 2.0 * (rq.y * rq.y + rq.z * rq.z));

        const double res = static_cast<double>(cleaned.info.resolution);
        const double ox = cleaned.info.origin.position.x;
        const double oy = cleaned.info.origin.position.y;
        const int width = static_cast<int>(cleaned.info.width);
        const int height = static_cast<int>(cleaned.info.height);

        const int x0 = static_cast<int>(std::floor((lx - ox) / res));
        const int y0 = static_cast<int>(std::floor((ly - oy) / res));

        if (x0 >= 0 && x0 < width && y0 >= 0 && y0 < height) {
          constexpr double kMaxRaytraceRange = 8.0;
          const int n = static_cast<int>(scan->ranges.size());
          for (int i = 0; i < n; ++i) {
            const float r = scan->ranges[i];
            double clear_dist = 0.0;
            if (std::isinf(r) && r > 0.0f) {
              clear_dist = kMaxRaytraceRange;
            } else if (std::isfinite(r) && r >= scan->range_min) {
              clear_dist = std::min(static_cast<double>(r) - 0.12, kMaxRaytraceRange);
            } else {
              continue;
            }
            if (clear_dist <= 0.15) continue;

            const double ang = lyaw + scan->angle_min + i * scan->angle_increment;
            const double ex = lx + clear_dist * std::cos(ang);
            const double ey = ly + clear_dist * std::sin(ang);
            const int x1 = static_cast<int>(std::floor((ex - ox) / res));
            const int y1 = static_cast<int>(std::floor((ey - oy) / res));

            // Bresenham raytrace: clear any previously occupied (>0) cell along the free beam
            int cx = x0;
            int cy = y0;
            const int dx = std::abs(x1 - x0);
            const int dy = std::abs(y1 - y0);
            const int sx = (x0 < x1) ? 1 : -1;
            const int sy = (y0 < y1) ? 1 : -1;
            int err = dx - dy;

            while (true) {
              if (cx >= 0 && cx < width && cy >= 0 && cy < height) {
                const size_t idx = static_cast<size_t>(cy) * static_cast<size_t>(width) + static_cast<size_t>(cx);
                if (cleaned.data[idx] > 0) {
                  cleaned.data[idx] = 0;
                }
              }
              if (cx == x1 && cy == y1) break;
              const int e2 = 2 * err;
              if (e2 > -dy) { err -= dy; cx += sx; }
              if (e2 < dx)  { err += dx; cy += sy; }
            }
          }
        }
      } catch (const tf2::TransformException &) {
        // TF belum siap, teruskan peta apa adanya
      }
    }

    clean_map_pub_->publish(cleaned);
  }

  void on_person_detected(const std_msgs::msg::String::SharedPtr msg)
  {
    if (!is_following_) {
      return;
    }

    // Compute dt for rotation derivative (D-term) and Kalman Filter
    double dt = 0.033;
    if (has_last_filter_time_) {
      dt = (now() - last_filter_time_).seconds();
      if (dt <= 0.0) dt = 0.033;
      if (dt > 0.5) dt = 0.5;
    }
    last_filter_time_ = now();
    has_last_filter_time_ = true;

    // Predict target position with Kalman Filter
    if (kf_.is_initialized()) {
      kf_.predict(dt);
    }

    // Check robot map transform if available (for RViz path)
    bool has_map_tf = false;
    double rx = 0.0, ry = 0.0, ryaw = 0.0;
    try {
      auto trans = tf_buffer_->lookupTransform(frame_map_, frame_base_, tf2::TimePointZero);
      rx = trans.transform.translation.x;
      ry = trans.transform.translation.y;
      const auto & rq = trans.transform.rotation;
      const double siny_cosp = 2.0 * (rq.w * rq.z + rq.x * rq.y);
      const double cosy_cosp = 1.0 - 2.0 * (rq.y * rq.y + rq.z * rq.z);
      ryaw = std::atan2(siny_cosp, cosy_cosp);
      has_map_tf = true;
    } catch (const tf2::TransformException &) {
      // Map TF not ready. Person following continues using camera coordinates.
    }

    const auto people = parse_persons(msg->data);
    struct Candidate {
      int id{-1};
      bool is_operator{false};
      double rel_x{0.0};
      double rel_y{0.0};
      double dist{0.0};
      double bearing{0.0};
    };

    std::vector<Candidate> candidates;
    for (const auto & person : people) {
      if (!std::isfinite(person.x) || !std::isfinite(person.y)) continue;
      const double dist = std::hypot(person.x, person.y);
      if (dist > max_range_ || dist < 0.15) continue;

      // Robot axis convention:
      // person.x = forward distance (X forward)
      // -person.y = lateral position (+Y = left, -Y = right)
      // bearing relative angle (rad): > 0 left, < 0 right
      const double bearing = std::atan2(-person.y, person.x);

      Candidate cand;
      cand.id = person.id;
      cand.is_operator = person.is_operator;
      cand.rel_x = person.x;
      cand.rel_y = -person.y;
      cand.dist = dist;
      cand.bearing = bearing;
      candidates.push_back(cand);
    }

    bool person_matched = false;
    bool is_predicting = false;
    double raw_dist = 0.0;
    double raw_bearing = 0.0;
    double rel_x = 0.0;
    double rel_y = 0.0;
    std::string active_tracking_status;

    if (!candidates.empty()) {
      auto target_it = candidates.end();

      // 1. If KF is active and target ID is locked:
      if (kf_.is_initialized() && locked_person_id_ >= 0) {
        // Find candidate with matching ID
        auto locked_it = std::find_if(candidates.begin(), candidates.end(), [this](const Candidate & c) {
          return c.id == locked_person_id_;
        });

        if (locked_it != candidates.end()) {
          // Validate spatial consistency via Kalman gate & anti-cut-in jump filter
          const double dist_to_kf = kf_.distance_to(locked_it->rel_x, locked_it->rel_y);
          const double gate_radius = kf_.get_gate_radius(0.55, 1.1);
          const double time_since_seen_step1 = now().seconds() - last_seen_sec_;
          const bool sudden_cut_in =
            (time_since_seen_step1 < 0.5) &&
            (locked_it->rel_x < kf_.x() - 0.30 ||
             (candidates.size() >= 2 && dist_to_kf > 0.40));
          if (dist_to_kf <= gate_radius && !sudden_cut_in) {
            target_it = locked_it;
          } else {
            RCLCPP_WARN_THROTTLE(
              get_logger(), *get_clock(), 1000,
              "[FOLLOW] Rejecting ID %d jump/cut-in (dist=%.2f m, gate=%.2f m, rel_x=%.2f vs kf_x=%.2f). Holding lock...",
              locked_person_id_, dist_to_kf, gate_radius, locked_it->rel_x, kf_.x());
          }
        }

        // 2. If locked ID not found (occluded or changed by ZED):
        // With strict_id_lock_, only re-lock to the verified operator
        if (target_it == candidates.end()) {
          double min_kf_dist = 999.0;
          auto best_cand = candidates.end();
          for (auto it = candidates.begin(); it != candidates.end(); ++it) {
            if (strict_id_lock_ && !it->is_operator) {
              continue;
            }
            const double d = kf_.distance_to(it->rel_x, it->rel_y);
            if (d < min_kf_dist) {
              min_kf_dist = d;
              best_cand = it;
            }
          }

          // Check if nearest eligible candidate is within tight Kalman gate radius
          const double re_gate_radius = strict_id_lock_
            ? (best_cand != candidates.end() && best_cand->is_operator ? kf_.get_gate_radius(0.55, 1.1) : 0.45)
            : kf_.get_gate_radius(0.85, 2.0);
          const double time_since_seen_step2 = now().seconds() - last_seen_sec_;
          const bool cut_in_cand = (best_cand != candidates.end()) &&
            (time_since_seen_step2 < 0.5) &&
            (best_cand->rel_x < kf_.x() - 0.30 ||
             (candidates.size() >= 2 && min_kf_dist > 0.40));
          if (best_cand != candidates.end() && min_kf_dist <= re_gate_radius && !cut_in_cand) {
            RCLCPP_INFO(
              get_logger(),
              "\033[93m[FOLLOW] Re-lock target via Kalman Gate: old ID %d -> new ID %d (KF dist=%.2f m <= gate=%.2f m)\033[0m",
              locked_person_id_, best_cand->id, min_kf_dist, re_gate_radius);
            target_it = best_cand;
            locked_person_id_ = target_it->id;
          }
        }
      }

      // 3. If no target locked or lost for too long (> max_lost_time_):
      const double time_since_seen = now().seconds() - last_seen_sec_;
      if (target_it == candidates.end() && (!kf_.is_initialized() || locked_person_id_ < 0 || time_since_seen > max_lost_time_)) {
        target_it = std::find_if(candidates.begin(), candidates.end(), [&](const Candidate & c) {
          if (!c.is_operator) {
            return false;
          }
          if (has_locked_once_ && has_last_operator_map_pose_ && has_map_tf) {
            const double cand_yaw = ryaw + c.bearing;
            const double cand_map_x = rx + c.dist * std::cos(cand_yaw);
            const double cand_map_y = ry + c.dist * std::sin(cand_yaw);
            const double map_dist = std::hypot(
              cand_map_x - last_operator_map_x_, cand_map_y - last_operator_map_y_);
            if (map_dist > 1.5) {
              RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), 1000,
                "[FOLLOW] Rejecting operator candidate (map_dist=%.2f m > 1.50 m from last operator map pose)",
                map_dist);
              return false;
            }
          }
          return true;
        });
        if (target_it == candidates.end() && is_seeking_last_map_ && has_last_operator_map_pose_ && has_map_tf) {
          // Blocker has cleared and robot is seeking last operator map pose:
          // allow position-based re-lock (<= 1.5 m from last map pose) even if vision labeled as person:
          double best_map_dist = 1.5;
          for (auto it = candidates.begin(); it != candidates.end(); ++it) {
            const double cand_yaw = ryaw + it->bearing;
            const double cand_map_x = rx + it->dist * std::cos(cand_yaw);
            const double cand_map_y = ry + it->dist * std::sin(cand_yaw);
            const double map_dist = std::hypot(
              cand_map_x - last_operator_map_x_, cand_map_y - last_operator_map_y_);
            if (map_dist <= best_map_dist) {
              best_map_dist = map_dist;
              target_it = it;
            }
          }
          // If robot already reached near last map pose (<= 1.0 m) and operator walked slightly ahead,
          // re-lock to the closest person directly in front along the heading.
          if (target_it == candidates.end()) {
            const double dist_to_last_map = std::hypot(
              last_operator_map_x_ - rx, last_operator_map_y_ - ry);
            if (dist_to_last_map <= 1.0) {
              double best_front_dist = 2.5;
              for (auto it = candidates.begin(); it != candidates.end(); ++it) {
                if (std::abs(it->bearing) < 0.70 && it->dist <= best_front_dist) {
                  best_front_dist = it->dist;
                  target_it = it;
                }
              }
            }
          }
        }

        if (target_it == candidates.end()) {
          // Only fall back to non-operator closest person if strict_id_lock_ is disabled
          // or we have never locked onto an operator yet in this follow session.
          const bool allow_generic_fallback =
            !strict_id_lock_ || (!has_locked_once_ && locked_person_id_ < 0);
          if (allow_generic_fallback) {
            auto closest_it = std::min_element(candidates.begin(), candidates.end(), [](const Candidate & a, const Candidate & b) {
              return a.dist < b.dist;
            });
            if (closest_it != candidates.end() && closest_it->dist <= 2.5) {
              target_it = closest_it;
            }
          }
        }

        if (target_it != candidates.end()) {
          RCLCPP_INFO(
            get_logger(),
            "\033[92m[FOLLOW] Target lock initialized: [ID %d] dist=%.2f m | bearing=%+.1f deg\033[0m",
            target_it->id, target_it->dist, target_it->bearing * 180.0 / M_PI);
          locked_person_id_ = target_it->id;
          has_locked_once_ = true;
          kf_.init(target_it->rel_x, target_it->rel_y);
        }
      }

      // 4. Update measurement if target verified by ZED camera
      if (target_it != candidates.end()) {
        kf_.updateZED(target_it->rel_x, target_it->rel_y);
        person_matched = true;
        is_predicting = false;
        is_seeking_last_map_ = false;
        has_locked_once_ = true;
        rel_x = kf_.x();
        rel_y = kf_.y();
        raw_dist = std::hypot(rel_x, rel_y);
        raw_bearing = std::atan2(rel_y, rel_x);
        last_seen_sec_ = now().seconds();
        if (has_map_tf) {
          const double op_yaw = ryaw + raw_bearing;
          last_operator_map_x_ = rx + raw_dist * std::cos(op_yaw);
          last_operator_map_y_ = ry + raw_dist * std::sin(op_yaw);
          has_last_operator_map_pose_ = true;
          if (!has_session_op_start_map_) {
            session_op_start_map_x_ = last_operator_map_x_;
            session_op_start_map_y_ = last_operator_map_y_;
            has_session_op_start_map_ = true;
          } else {
            const double op_disp = std::hypot(
              last_operator_map_x_ - session_op_start_map_x_,
              last_operator_map_y_ - session_op_start_map_y_);
            if (op_disp > max_op_displacement_) {
              max_op_displacement_ = op_disp;
            }
          }
        }
        active_tracking_status = "TRACKING_ZED";
      }
    }

    const bool camera_sees_person = person_matched;
    const bool non_operator_blocking = !camera_sees_person && !candidates.empty();

    // =========================================================================
    // OBSTACLE AVOIDANCE & PEEKING LOGIC:
    // Jika kamera tidak melihat orang DAN LiDAR mendeteksi obstacle di depannya,
    // maka robot menghindar ke ruang kosong (kiri/kanan) dan rotasi 10 derajat
    // berlawanan (jika ke kiri rotasi ke kanan 10° dan sebaliknya).
    // =========================================================================
    if (!camera_sees_person && enable_avoidance_) {
      sensor_msgs::msg::LaserScan::SharedPtr scan;
      {
        std::lock_guard<std::mutex> lock(scan_mutex_);
        scan = latest_scan_;
      }

      if (scan && !scan->ranges.empty()) {
        double laser_tx = 0.0, laser_ty = 0.0, laser_yaw = 3.1415926535;
        try {
          auto tf_laser = tf_buffer_->lookupTransform(
            frame_base_, scan->header.frame_id, tf2::TimePointZero);
          laser_tx = tf_laser.transform.translation.x;
          laser_ty = tf_laser.transform.translation.y;
          const auto & rq = tf_laser.transform.rotation;
          const double siny = 2.0 * (rq.w * rq.z + rq.x * rq.y);
          const double cosy = 1.0 - 2.0 * (rq.y * rq.y + rq.z * rq.z);
          laser_yaw = std::atan2(siny, cosy);
        } catch (const tf2::TransformException &) {
          laser_yaw = 3.1415926535;
        }

        bool front_obstacle_detected = false;
        double min_front_dist = 999.0;
        double left_clearance = 0.0;
        double right_clearance = 0.0;
        int left_count = 0;
        int right_count = 0;
        double min_flank_left = 999.0;
        double min_flank_right = 999.0;

        const int num_readings = static_cast<int>(scan->ranges.size());
        for (int i = 0; i < num_readings; ++i) {
          const float r = scan->ranges[i];
          if (!std::isfinite(r) || r < scan->range_min || r > scan->range_max) {
            continue;
          }

          const double angle_laser = scan->angle_min + i * scan->angle_increment;
          const double angle_base = normalize_angle(angle_laser + laser_yaw);

          const double obs_x = laser_tx + r * std::cos(angle_base);
          const double obs_y = laser_ty + r * std::sin(angle_base);

          // Filter pantulan bodi robot
          if (std::hypot(obs_x, obs_y) < footprint_radius_) {
            continue;
          }

          // Evaluasi jarak sisi samping kiri & kanan bodi robot
          if (std::abs(obs_x) < (footprint_radius_ + 0.25)) {
            if (obs_y > 0.0 && obs_y < min_flank_left) {
              min_flank_left = obs_y;
            } else if (obs_y < 0.0 && -obs_y < min_flank_right) {
              min_flank_right = -obs_y;
            }
          }

          // Deteksi obstacle di koridor depan
          if (obs_x > footprint_radius_ && obs_x < peeking_avoid_dist_ &&
              std::abs(obs_y) < corridor_width_)
          {
            front_obstacle_detected = true;
            if (obs_x < min_front_dist) {
              min_front_dist = obs_x;
            }
          }

          // Hitung ruang kosong di sisi kiri (+10° s/d +75°) dan kanan (-75° s/d -10°)
          if (angle_base > 0.17 && angle_base < 1.30) {
            left_clearance += std::min(r, 2.5f);
            left_count++;
          } else if (angle_base < -0.17 && angle_base > -1.30) {
            right_clearance += std::min(r, 2.5f);
            right_count++;
          }
        }

        if (front_obstacle_detected) {
          const double flank_safe_margin = footprint_radius_ + 0.08;
          const bool left_safe = (min_flank_left >= flank_safe_margin);
          const bool right_safe = (min_flank_right >= flank_safe_margin);
          const double avg_left = (left_count > 0) ? (left_clearance / left_count) : 0.0;
          const double avg_right = (right_count > 0) ? (right_clearance / right_count) : 0.0;
          bool strafe_left = (avg_left >= avg_right);
          if (strafe_left && !left_safe && right_safe) {
            strafe_left = false;
          } else if (!strafe_left && !right_safe && left_safe) {
            strafe_left = true;
          }

          if (!is_peeking_avoidance_) {
            is_peeking_avoidance_ = true;
            peeking_start_time_ = now();
            peeking_start_yaw_ = get_robot_heading();
            peeking_dodge_left_ = strafe_left;

            const double rot_rad = bypass_theta_offset_deg_ * M_PI / 180.0;
            // Jika menghindar ke kiri -> rotasi ke kanan 10° (-rot_rad)
            // Jika menghindar ke kanan -> rotasi ke kiri 10° (+rot_rad)
            peeking_target_yaw_ = peeking_dodge_left_
              ? normalize_angle(peeking_start_yaw_ - rot_rad)
              : normalize_angle(peeking_start_yaw_ + rot_rad);

            RCLCPP_INFO(
              get_logger(),
              "\033[1;33m[AVOID OBSTACLE]\033[0m Kamera tidak melihat orang & Ada obstacle depan (%.2fm). Menghindar ke %s & rotasi %s %.1f°...",
              min_front_dist,
              peeking_dodge_left_ ? "KIRI" : "KANAN",
              peeking_dodge_left_ ? "KANAN" : "KIRI",
              bypass_theta_offset_deg_);
          }

          if ((now() - peeking_start_time_).seconds() <= peeking_timeout_) {
            const double cur_yaw = get_robot_heading();
            const double yaw_err = normalize_angle(peeking_target_yaw_ - cur_yaw);
            // Prioritize heading toward the followed person if Kalman filter is tracking them
            const double target_wz = kf_.is_initialized()
              ? std::clamp(kp_yaw_ * std::atan2(kf_.y(), kf_.x()), -max_wz_, max_wz_)
              : std::clamp(1.5 * yaw_err, -max_wz_, max_wz_);
            double target_vy = peeking_dodge_left_ ? peeking_strafe_speed_ : -peeking_strafe_speed_;
            if (!left_safe && !right_safe) {
              // Narrow corridor: center toward the side with more clearance instead of cancelling vy
              target_vy = std::clamp(0.60 * (min_flank_left - min_flank_right), -peeking_strafe_speed_, peeking_strafe_speed_);
            } else if (target_vy > 0.0 && !left_safe) {
              target_vy = right_safe ? -peeking_strafe_speed_ : 0.0;
            } else if (target_vy < 0.0 && !right_safe) {
              target_vy = left_safe ? peeking_strafe_speed_ : 0.0;
            }
            const double target_vx = 0.0; // Berhenti maju agar tidak menabrak rintangan depan

            current_cmd_vx_ = (1.0 - alpha_v_) * current_cmd_vx_ + alpha_v_ * target_vx;
            current_cmd_vy_ = (1.0 - alpha_v_) * current_cmd_vy_ + alpha_v_ * target_vy;
            current_cmd_wz_ = (1.0 - alpha_w_) * current_cmd_wz_ + alpha_w_ * target_wz;

            if (std::abs(current_cmd_vx_) < 0.015) current_cmd_vx_ = 0.0;
            if (std::abs(current_cmd_vy_) < 0.015) current_cmd_vy_ = 0.0;
            if (std::abs(current_cmd_wz_) < 0.02) current_cmd_wz_ = 0.0;

            geometry_msgs::msg::Twist twist;
            twist.linear.x = current_cmd_vx_;
            twist.linear.y = current_cmd_vy_;
            twist.angular.z = current_cmd_wz_;
            cmd_vel_pub_->publish(twist);

            in_stop_threshold_ = false;
            std_msgs::msg::String status_msg;
            status_msg.data = "AVOID_OBSTACLE_PEEKING";
            follow_status_pub_->publish(status_msg);

            RCLCPP_INFO_THROTTLE(
              get_logger(), *get_clock(), 500,
              "\033[93m[PEEKING]\033[0m Strafe %s (vy=%.2f) | Rot %s 10° (wz=%.2f, err=%.1f°) | Obs=%.2fm",
              peeking_dodge_left_ ? "KIRI" : "KANAN", twist.linear.y,
              peeking_dodge_left_ ? "KANAN" : "KIRI", twist.angular.z,
              yaw_err * 180.0 / M_PI, min_front_dist);

            return; // Selesai siklus ini, robot sedang aktif melakukan manuver peeking
          } else {
            is_peeking_avoidance_ = false;
          }
        } else {
          is_peeking_avoidance_ = false;
        }
      }
    } else {
      is_peeking_avoidance_ = false;
    }

    // 5. 360° LiDAR EKF Fusion: If ZED loses sight of target (operator walked to the side or behind):
    // Do not hijack KF with front-FOV LiDAR clusters when a non-operator is blocking the camera.
    if (!person_matched && enable_lidar_fusion_ && kf_.is_initialized() && !non_operator_blocking) {
      sensor_msgs::msg::LaserScan::SharedPtr scan;
      {
        std::lock_guard<std::mutex> lock(scan_mutex_);
        scan = latest_scan_;
      }
      if (scan && !scan->ranges.empty()) {
        double laser_tx = 0.0, laser_ty = 0.0, laser_yaw = 3.1415926535;
        try {
          auto tf_laser = tf_buffer_->lookupTransform(
            frame_base_, scan->header.frame_id, tf2::TimePointZero);
          laser_tx = tf_laser.transform.translation.x;
          laser_ty = tf_laser.transform.translation.y;
          const auto & rq = tf_laser.transform.rotation;
          const double siny = 2.0 * (rq.w * rq.z + rq.x * rq.y);
          const double cosy = 1.0 - 2.0 * (rq.y * rq.y + rq.z * rq.z);
          laser_yaw = std::atan2(siny, cosy);
        } catch (const tf2::TransformException &) {
          laser_yaw = 3.1415926535;
        }

        const auto clusters = extract_leg_clusters(scan, laser_tx, laser_ty, laser_yaw);
        double best_gate_dist = 999.0;
        const LegCluster * best_cluster = nullptr;
        const double gate_rad = std::min(lidar_leg_gate_, kf_.get_gate_radius(0.45, 0.90));

        for (const auto & cl : clusters) {
          const double cluster_range = std::hypot(cl.x, cl.y);
          if (cluster_range < min_lidar_fusion_dist_) {
            continue;
          }
          // Ignore clusters inside the front camera FOV when ZED cannot see the operator
          const double cluster_bearing = std::atan2(cl.y, cl.x);
          if (std::abs(cluster_bearing) < 0.65) {
            continue;
          }
          const double d = kf_.distance_to(cl.x, cl.y);
          if (d <= gate_rad && d < best_gate_dist) {
            best_gate_dist = d;
            best_cluster = &cl;
          }
        }

        if (best_cluster != nullptr) {
          // Update EKF via LiDAR measurement
          kf_.updateLiDAR(best_cluster->x, best_cluster->y, kf_lidar_noise_ * kf_lidar_noise_);
          person_matched = true;
          is_predicting = false;
          rel_x = kf_.x();
          rel_y = kf_.y();
          raw_dist = std::hypot(rel_x, rel_y);
          raw_bearing = std::atan2(rel_y, rel_x);
          last_seen_sec_ = now().seconds();

          if (has_map_tf && has_session_op_start_map_) {
            const double op_yaw = ryaw + raw_bearing;
            const double lid_op_x = rx + raw_dist * std::cos(op_yaw);
            const double lid_op_y = ry + raw_dist * std::sin(op_yaw);
            const double op_disp = std::hypot(
              lid_op_x - session_op_start_map_x_,
              lid_op_y - session_op_start_map_y_);
            if (op_disp > max_op_displacement_) {
              max_op_displacement_ = op_disp;
            }
          }
          active_tracking_status = "TRACKING_LIDAR_360";

          RCLCPP_INFO_THROTTLE(
            get_logger(), *get_clock(), 1500,
            "\033[96m[FOLLOW 360°] Tracking via LiDAR Leg: dist=%.2f m | bearing=%+.1f deg (gate=%.2f m)\033[0m",
            raw_dist, raw_bearing * 180.0 / M_PI, best_gate_dist);
        }
      }
    }

    // 6. Handle total occlusion (neither ZED nor LiDAR found target):
    if (!person_matched) {
      const double elapsed = now().seconds() - last_seen_sec_;
      const double seek_timeout = std::max(max_lost_time_ + 5.0, 8.0);
      // Wait in place while a non-operator blocker is still visible in front of the camera.
      if (!non_operator_blocking) {
        if (kf_.is_initialized() && elapsed <= occlusion_timeout_) {
          person_matched = true;
          is_predicting = true;
          if (elapsed >= 0.5) {
            in_stop_threshold_ = false;
          }
          rel_x = kf_.x();
          rel_y = kf_.y();
          raw_dist = std::hypot(rel_x, rel_y);
          raw_bearing = std::atan2(rel_y, rel_x);
          active_tracking_status = "PREDICTING";
        } else if (has_locked_once_ && has_last_operator_map_pose_ && has_map_tf && elapsed <= seek_timeout) {
          // Blocker has cleared: slowly move to the operator's last known map coordinate
          is_seeking_last_map_ = true;
          const double dx_map = last_operator_map_x_ - rx;
          const double dy_map = last_operator_map_y_ - ry;
          const double dist_to_last_map = std::hypot(dx_map, dy_map);
          if (dist_to_last_map > stop_distance_) {
            person_matched = true;
            is_predicting = true;
            in_stop_threshold_ = false;
            const double world_bearing = std::atan2(dy_map, dx_map);
            raw_bearing = normalize_angle(world_bearing - ryaw);
            raw_dist = dist_to_last_map;
            rel_x = raw_dist * std::cos(raw_bearing);
            rel_y = raw_dist * std::sin(raw_bearing);
            active_tracking_status = "SEEKING_LAST_MAP_POSE";
          }
        }
      }

      if (!person_matched) {
        if (elapsed >= 0.5) {
          in_stop_threshold_ = false;
        }
        // Target lost beyond timeout or already at last map pose: decelerate and stop safely
        current_cmd_vx_ *= 0.70;
        current_cmd_vy_ *= 0.70;
        current_cmd_wz_ *= 0.70;
        if (std::abs(current_cmd_vx_) < 0.02) current_cmd_vx_ = 0.0;
        if (std::abs(current_cmd_vy_) < 0.02) current_cmd_vy_ = 0.0;
        if (std::abs(current_cmd_wz_) < 0.02) current_cmd_wz_ = 0.0;

        geometry_msgs::msg::Twist coast_twist;
        coast_twist.linear.x = current_cmd_vx_;
        coast_twist.linear.y = current_cmd_vy_;
        coast_twist.angular.z = current_cmd_wz_;
        cmd_vel_pub_->publish(coast_twist);

        std_msgs::msg::String status_msg;
        status_msg.data = "COASTING";
        follow_status_pub_->publish(status_msg);

        if (elapsed > 2.0) {
          is_moving_ = false;
        }
        return;
      }
    }

    // =====================================================================
    // LOW-PASS FILTER ON BEARING (REMOVES CAMERA JITTER)
    // =====================================================================
    if (!has_prev_bearing_) {
      filtered_bearing_ = raw_bearing;
      prev_bearing_ = raw_bearing;
      has_prev_bearing_ = true;
    } else {
      filtered_bearing_ = (1.0 - bearing_beta_) * filtered_bearing_ + bearing_beta_ * raw_bearing;
    }

    const double d_bearing = (filtered_bearing_ - prev_bearing_) / dt;
    prev_bearing_ = filtered_bearing_;

    const double direct_dist = raw_dist;
    const double direct_bearing = filtered_bearing_;

    // =====================================================================
    // 1. UPDATE PATH TO RVIZ FOR VISUALIZATION
    // =====================================================================
    nav_msgs::msg::Path path_msg;
    path_msg.header.stamp = now();

    if (has_map_tf) {
      path_msg.header.frame_id = frame_map_;
      geometry_msgs::msg::PoseStamped p_robot;
      p_robot.header = path_msg.header;
      p_robot.pose.position.x = rx;
      p_robot.pose.position.y = ry;
      p_robot.pose.position.z = 0.0;
      p_robot.pose.orientation = yaw_to_quat(ryaw);
      path_msg.poses.push_back(p_robot);

      const double target_yaw = ryaw + direct_bearing;
      geometry_msgs::msg::PoseStamped p_target;
      p_target.header = path_msg.header;
      p_target.pose.position.x = rx + direct_dist * std::cos(target_yaw);
      p_target.pose.position.y = ry + direct_dist * std::sin(target_yaw);
      p_target.pose.position.z = 0.0;
      p_target.pose.orientation = yaw_to_quat(target_yaw);
      path_msg.poses.push_back(p_target);
    } else {
      path_msg.header.frame_id = frame_base_;
      geometry_msgs::msg::PoseStamped p_robot;
      p_robot.header = path_msg.header;
      p_robot.pose.position.x = 0.0;
      p_robot.pose.position.y = 0.0;
      p_robot.pose.position.z = 0.0;
      p_robot.pose.orientation.w = 1.0;
      path_msg.poses.push_back(p_robot);

      geometry_msgs::msg::PoseStamped p_target;
      p_target.header = path_msg.header;
      p_target.pose.position.x = rel_x;
      p_target.pose.position.y = rel_y;
      p_target.pose.position.z = 0.0;
      p_target.pose.orientation = yaw_to_quat(direct_bearing);
      path_msg.poses.push_back(p_target);
    }
    path_pub_->publish(path_msg);

    // =====================================================================
    // 2. DIRECT CONTINUOUS MOTION CONTROL: DRIVE FORWARD FACING OPERATOR
    // =====================================================================
    // Forward distance hysteresis:
    if (!is_moving_) {
      // Stationary: start forward if person distance exceeds start_distance (0.7m)
      if (direct_dist > start_distance_) {
        is_moving_ = true;
        has_moved_once_ = true;
        in_stop_threshold_ = false;
      } else if (!is_predicting && direct_dist <= stop_distance_) {
        in_stop_threshold_ = true;
      }
    } else {
      // Moving: continue until person distance < stop_distance (0.5m)
      if (direct_dist < stop_distance_) {
        is_moving_ = false;
        if (!is_predicting) {
          in_stop_threshold_ = true;
        }
      }
    }
    if (direct_dist > start_distance_) {
      in_stop_threshold_ = false;
    }

    double target_vx = 0.0;
    double target_vy = 0.0;
    double target_wz = 0.0;
    std::string status_str = "STOP";

    // ---------------------------------------------------------------------
    // A. ANGULAR ROTATION CONTROL: LOCK HEADING TO OPERATOR (ANTI-HUNTING)
    // ---------------------------------------------------------------------
    // Continuous smooth deadband:
    const double deadband = is_moving_ ? deadband_moving_ : deadband_stop_;
    double eff_bearing = 0.0;
    if (direct_bearing > deadband) {
      eff_bearing = direct_bearing - deadband;
    } else if (direct_bearing < -deadband) {
      eff_bearing = direct_bearing + deadband;
    }

    // PD Controller for yaw:
    target_wz = std::clamp(kp_yaw_ * eff_bearing + kd_yaw_ * d_bearing, -max_wz_, max_wz_);

    // ---------------------------------------------------------------------
    // B. LINEAR TRANSLATION CONTROL: SIMULTANEOUS FORWARD AND ROTATION
    // ---------------------------------------------------------------------
    if (is_moving_) {
      // Forward speed proportional to distance error
      double v_desired = kp_dist_ * (direct_dist - stop_distance_);
      v_desired = std::clamp(v_desired, min_vx_, max_vx_);

      // Limit speed during dead-reckoning occlusion
      if (is_predicting) {
        v_desired = std::min(v_desired, occlusion_max_vx_);
      }

      // Target vx simultaneously with turning towards operator
      if (std::abs(direct_bearing) > 1.10) {
        // Operator is far to the side (>63 deg) or behind robot: in-place rotate first!
        target_vx = 0.0;
      } else {
        target_vx = v_desired * std::max(0.15, std::cos(direct_bearing));
      }
      target_vy = 0.0;
      status_str = is_predicting ? "KALMAN PREDICTING (OCCLUDED)" : "FOLLOWING OPERATOR";

      // --- ROBUST LIDAR OBSTACLE & WALL AVOIDANCE ---
      bool obstacle_detected = false;
      if (enable_avoidance_) {
        sensor_msgs::msg::LaserScan::SharedPtr scan;
        {
          std::lock_guard<std::mutex> lock(scan_mutex_);
          scan = latest_scan_;
        }

        if (scan && !scan->ranges.empty()) {
          // Lookup transform from base_link to lidar sensor frame
          // Default yaw = 3.14159 rad because Lidar is mounted backwards (180 deg)
          double laser_tx = 0.0;
          double laser_ty = 0.0;
          double laser_yaw = 3.1415926535;
          try {
            auto tf_laser = tf_buffer_->lookupTransform(
              frame_base_, scan->header.frame_id, tf2::TimePointZero);
            laser_tx = tf_laser.transform.translation.x;
            laser_ty = tf_laser.transform.translation.y;
            const auto & rq = tf_laser.transform.rotation;
            const double siny = 2.0 * (rq.w * rq.z + rq.x * rq.y);
            const double cosy = 1.0 - 2.0 * (rq.y * rq.y + rq.z * rq.z);
            laser_yaw = std::atan2(siny, cosy);
          } catch (const tf2::TransformException &) {
            laser_yaw = 3.1415926535;
          }

          double rep_y = 0.0;
          double min_front_x = 999.0;
          double min_center_front_x = 999.0;
          double min_left_front_x = 999.0;
          double min_right_front_x = 999.0;
          double min_flank_left = 999.0;
          double min_flank_right = 999.0;
          double min_rear_dist = 999.0;
          double left_clearance = 0.0;
          double right_clearance = 0.0;
          int left_count = 0;
          int right_count = 0;

          const int num_readings = static_cast<int>(scan->ranges.size());
          for (int i = 0; i < num_readings; ++i) {
            const float r = scan->ranges[i];
            if (!std::isfinite(r) || r < scan->range_min || r > scan->range_max) {
              continue;
            }

            // Calculate beam angle in robot frame (base_link)
            const double angle_laser = scan->angle_min + i * scan->angle_increment;
            double angle_base = angle_laser + laser_yaw;
            angle_base = std::atan2(std::sin(angle_base), std::cos(angle_base));

            // Obstacle coordinate in base_link
            const double obs_x = laser_tx + r * std::cos(angle_base);
            const double obs_y = laser_ty + r * std::sin(angle_base);

            // 1. FILTER ROBOT FOOTPRINT: Ignore robot body reflections
            if (std::hypot(obs_x, obs_y) < footprint_radius_) {
              continue;
            }

            // 1b. FILTER OPERATOR: Do not treat operator's legs as obstacle
            if (std::abs(angle_base - direct_bearing) < 0.30 && std::abs(r - direct_dist) < 0.40) {
              continue;
            }

            // 2. Evaluasi jarak sisi KIRI & KANAN bodi robot (sepanjang area samping bodi)
            if (std::abs(obs_x) < (footprint_radius_ + 0.25)) {
              if (obs_y > 0.0 && obs_y < min_flank_left) {
                min_flank_left = obs_y;
              } else if (obs_y < 0.0 && -obs_y < min_flank_right) {
                min_flank_right = -obs_y;
              }
            }

            // 3. Evaluasi jarak sektor BELAKANG robot
            if (obs_x < -0.10 && std::abs(obs_y) < (corridor_width_ + 0.10)) {
              const double d_rear = std::hypot(obs_x, obs_y);
              if (d_rear < min_rear_dist) {
                min_rear_dist = d_rear;
              }
            }

            // 4. Evaluate front sector in base_link (-75 deg to +75 deg) for forward obstacle & strafe
            if (angle_base < -1.30 || angle_base > 1.30) {
              continue;
            }

            // 5. Evaluate left vs right front clearance
            if (angle_base > 0.15 && angle_base < 1.20) {
              left_clearance += std::min(r, 2.0f);
              left_count++;
            } else if (angle_base < -0.15 && angle_base > -1.20) {
              right_clearance += std::min(r, 2.0f);
              right_count++;
            }

            // 6. Danger corridor in front of robot
            if (obs_x > footprint_radius_ && obs_x < obstacle_distance_ && std::abs(obs_y) < corridor_width_) {
              obstacle_detected = true;
              if (obs_x < min_front_x) {
                min_front_x = obs_x;
              }
              if (std::abs(obs_y) < 0.12 && obs_x < min_center_front_x) {
                min_center_front_x = obs_x;
              }
              if (obs_y >= 0.0 && obs_x < min_left_front_x) {
                min_left_front_x = obs_x;
              }
              if (obs_y <= 0.0 && obs_x < min_right_front_x) {
                min_right_front_x = obs_x;
              }
            }

            // Lateral repulsive force (Y) for obstacle avoidance
            if (obs_x > footprint_radius_ * 0.8 && r < obstacle_distance_) {
              const double weight = (1.0 / std::max(0.20f, r)) - (1.0 / obstacle_distance_);
              rep_y -= weight * std::sin(angle_base);
            }
          }

          const double flank_safe_margin = footprint_radius_ + 0.08;
          const bool left_safe = (min_flank_left >= flank_safe_margin);
          const bool right_safe = (min_flank_right >= flank_safe_margin);
          const bool has_lateral_room =
            left_safe || right_safe ||
            ((min_flank_left + min_flank_right) > (2.0 * footprint_radius_ + 0.06));

          if (obstacle_detected) {
            const bool front_core_blocked = (min_center_front_x <= (footprint_radius_ + 0.06));
            const bool both_front_blocked = (min_left_front_x <= min_stop_x_ && min_right_front_x <= min_stop_x_);
            const bool left_front_only = (min_left_front_x <= min_stop_x_ && min_right_front_x > (min_stop_x_ + 0.05) && right_safe);
            const bool right_front_only = (min_right_front_x <= min_stop_x_ && min_left_front_x > (min_stop_x_ + 0.05) && left_safe);

            // 1. SAFETY STOP / DIAGONAL FORWARD+STRAFE:
            // Only hard-stop when dead-ahead core is blocked or both front halves are blocked.
            // If only one side (e.g. angled left near wall) is close while the other side is open,
            // keep creeping forward while strafing diagonally toward the open side!
            if (front_core_blocked || both_front_blocked) {
              target_vx = 0.0;
            } else if (left_front_only || right_front_only) {
              target_vx = std::max(min_vx_, std::min(target_vx, 0.16));
            } else if (min_front_x <= min_stop_x_) {
              target_vx = has_lateral_room ? std::min(target_vx, min_vx_) : 0.0;
            } else if (min_front_x < obstacle_distance_) {
              // Progressive braking approaching obstacle
              double brake_ratio =
                (min_front_x - min_stop_x_) / std::max(0.05, obstacle_distance_ - min_stop_x_);
              target_vx *= std::clamp(brake_ratio, 0.0, 1.0);
              if (has_lateral_room && target_vx < min_vx_) {
                target_vx = min_vx_;
              }
            }

            // 2. TANGENTIAL STRAFE VIA OMNI (Avoid towards open space / center in corridor):
            if (std::abs(rep_y) < 0.4) {
              double avg_left = (left_count > 0) ? (left_clearance / left_count) : 0.0;
              double avg_right = (right_count > 0) ? (right_clearance / right_count) : 0.0;
              rep_y = (avg_left >= avg_right) ? 1.5 : -1.5;
            }

            double avoid_vy = std::clamp(0.22 * rep_y, -max_vy_, max_vy_);
            const double active_strafe = std::min(max_vy_, 0.20);
            if (!left_safe && !right_safe) {
              // Both flanks tight (narrow corridor/doorway): wall-center instead of cancelling vy
              avoid_vy = std::clamp(0.60 * (min_flank_left - min_flank_right), -0.14, 0.14);
            } else if (left_front_only || (avoid_vy > 0.0 && !left_safe)) {
              avoid_vy = right_safe ? -active_strafe : 0.0;
            } else if (right_front_only || (avoid_vy < 0.0 && !right_safe)) {
              avoid_vy = left_safe ? active_strafe : 0.0;
            } else if (std::abs(avoid_vy) < 0.04 && (left_safe != right_safe)) {
              avoid_vy = right_safe ? -0.14 : 0.14;
            }
            target_vy = avoid_vy;
            status_str = (!left_safe && !right_safe) ? "CENTERING IN NARROW CORRIDOR" : "AVOIDING WALL/OBSTACLE";
          } else {
            // Proteksi aktif sisi kiri & kanan meski jalur depan bersih (menjauh jika dinding/meja mepet di samping)
            if (!left_safe && right_safe) {
              target_vy = -0.12;
              status_str = "AVOIDING LEFT FLANK";
            } else if (!right_safe && left_safe) {
              target_vy = 0.12;
              status_str = "AVOIDING RIGHT FLANK";
            } else if (!left_safe && !right_safe) {
              // Lorong sempit/pintu: wall-centering proporsional menuju tengah celah
              target_vy = std::clamp(0.60 * (min_flank_left - min_flank_right), -0.14, 0.14);
              status_str = "CENTERING IN NARROW CORRIDOR";
            }
          }

          // Proteksi sisi kiri/kanan absolut sebelum clamp akhir: geser menjauh jika sisi lain masih punya ruang
          const double hard_flank_limit = footprint_radius_ + 0.03;
          if (target_vy > 0.0 && min_flank_left < hard_flank_limit) {
            target_vy = (min_flank_right > min_flank_left + 0.02) ? -0.10 : 0.0;
          } else if (target_vy < 0.0 && min_flank_right < hard_flank_limit) {
            target_vy = (min_flank_left > min_flank_right + 0.02) ? 0.10 : 0.0;
          }

          // Proteksi sektor belakang: jika rintangan terlalu mepet di belakang, tahan agar tidak mundur
          // (jangan throttle target_wz agar heading ke orang yang diikuti tetap diprioritaskan)
          if (min_rear_dist < (footprint_radius_ + 0.12)) {
            if (target_vx < 0.0) {
              target_vx = 0.0;
            }
          }
        }
      }

      target_vx = std::clamp(target_vx, 0.0, max_vx_);
      target_vy = std::clamp(target_vy, -max_vy_, max_vy_);
    } else {
      target_vx = 0.0;
      target_vy = 0.0;
      status_str = (std::abs(target_wz) > 0.03) ? "ALIGNING HEADING (STATIONARY)" : "STOPPED (Distance < 0.5m)";
    }

    // ---------------------------------------------------------------------
    // 3. LOW-PASS FILTER / SMOOTHING (Mencegah Hentakan & Menjaga Responsif)
    // ---------------------------------------------------------------------
    current_cmd_vx_ = (1.0 - alpha_v_) * current_cmd_vx_ + alpha_v_ * target_vx;
    current_cmd_vy_ = (1.0 - alpha_v_) * current_cmd_vy_ + alpha_v_ * target_vy;
    current_cmd_wz_ = (1.0 - alpha_w_) * current_cmd_wz_ + alpha_w_ * target_wz;

    // Bersihkan noise angka sangat kecil mendekati nol
    if (std::abs(current_cmd_vx_) < 0.015) current_cmd_vx_ = 0.0;
    if (std::abs(current_cmd_vy_) < 0.015) current_cmd_vy_ = 0.0;
    if (std::abs(current_cmd_wz_) < 0.02) current_cmd_wz_ = 0.0;

    geometry_msgs::msg::Twist twist;
    twist.linear.x = current_cmd_vx_;
    twist.linear.y = current_cmd_vy_;
    twist.angular.z = current_cmd_wz_;

    // Kirim langsung ke base driver (/cmd_vel)
    cmd_vel_pub_->publish(twist);

    // Publikasikan status following tunggal di akhir evaluasi gerak
    const bool operator_walked = has_session_op_start_map_ ?
      (max_op_displacement_ >= 0.80 && has_moved_once_) : has_moved_once_;
    const bool linear_stopped =
      (std::abs(current_cmd_vx_) == 0.0 && std::abs(current_cmd_vy_) == 0.0);

    std_msgs::msg::String follow_status_msg;
    if (!is_moving_ && in_stop_threshold_ && !is_predicting &&
        operator_walked && linear_stopped)
    {
      follow_status_msg.data = "STOPPED_IN_THRESHOLD";
    } else {
      follow_status_msg.data =
        active_tracking_status.empty() ? "TRACKING_ZED" : active_tracking_status;
    }
    follow_status_pub_->publish(follow_status_msg);

    // Print status debug teratur di terminal (2 Hz)
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 500,
      "\033[94m[DEBUG] Operator [ID %d]: dist=%.2f m | bearing=%+.1f deg | Status: %s | vx=%.2f | vy=%.2f | wz=%.2f\033[0m",
      locked_person_id_, direct_dist, direct_bearing * 180.0 / M_PI,
      status_str.c_str(), twist.linear.x, twist.linear.y, twist.angular.z);
  }


  void handle_start_follow(std::shared_ptr<Trigger::Response> resp)
  {
    if (is_following_) {
      resp->success = true;
      resp->message = "Following is already active.";
      return;
    }

    if (!origin_recorded_) {
      try {
        auto trans = tf_buffer_->lookupTransform(frame_map_, frame_base_, tf2::TimePointZero);
        origin_x_ = trans.transform.translation.x;
        origin_y_ = trans.transform.translation.y;
        origin_qz_ = trans.transform.rotation.z;
        origin_qw_ = trans.transform.rotation.w;
        origin_recorded_ = true;
        RCLCPP_INFO(
          get_logger(),
          "[FOLLOW] Starting pose recorded for homing: (%.2f, %.2f)",
          origin_x_, origin_y_);
      } catch (const tf2::TransformException &) {
        RCLCPP_WARN(get_logger(), "[FOLLOW] Map TF not ready yet, fallback origin (0.0, 0.0) active.");
      }
    }

    {
      std::lock_guard<std::mutex> lock(bag_mutex_);
      latest_gesture_ = "NONE";
    }

    kf_.reset();
    has_last_filter_time_ = false;
    locked_person_id_ = -1;
    has_locked_once_ = false;
    has_last_operator_map_pose_ = false;
    is_seeking_last_map_ = false;
    last_operator_map_x_ = 0.0;
    last_operator_map_y_ = 0.0;
    is_following_ = true;
    is_nav_active_ = false;
    is_moving_ = false;
    has_moved_once_ = false;
    in_stop_threshold_ = false;
    has_session_op_start_map_ = false;
    session_op_start_map_x_ = 0.0;
    session_op_start_map_y_ = 0.0;
    max_op_displacement_ = 0.0;
    current_cmd_vx_ = 0.0;
    current_cmd_vy_ = 0.0;
    current_cmd_wz_ = 0.0;
    prev_bearing_ = 0.0;
    filtered_bearing_ = 0.0;
    has_prev_bearing_ = false;
    last_seen_sec_ = now().seconds();

    resp->success = true;
    resp->message = "Person following active (Start distance: >0.7m, Stop distance: <0.5m).";
    RCLCPP_INFO(get_logger(), "%s (success=%s)", resp->message.c_str(), resp->success ? "true" : "false");
  }

  void handle_stop_follow(std::shared_ptr<Trigger::Response> resp)
  {
    is_following_ = false;
    is_homing_active_ = false;
    is_nav_active_ = false; 
    is_moving_ = false;
    has_moved_once_ = false;
    in_stop_threshold_ = false;
    has_session_op_start_map_ = false; 
    session_op_start_map_x_ = 0.0;
    session_op_start_map_y_ = 0.0;
    max_op_displacement_ = 0.0;
    is_peeking_avoidance_ = false;
    current_cmd_vx_ = 0.0;
    current_cmd_vy_ = 0.0;
    current_cmd_wz_ = 0.0;
    locked_person_id_ = -1;
    has_locked_once_ = false;
    has_last_operator_map_pose_ = false;
    is_seeking_last_map_ = false;
    last_operator_map_x_ = 0.0;
    last_operator_map_y_ = 0.0;
    prev_bearing_ = 0.0;
    filtered_bearing_ = 0.0;
    has_prev_bearing_ = false;
    kf_.reset();
    has_last_filter_time_ = false;

    if (goal_handle_) {
      action_client_->async_cancel_goal(goal_handle_);
      goal_handle_.reset();
    }

    if (homing_goal_handle_) {
      action_client_->async_cancel_goal(homing_goal_handle_);
      homing_goal_handle_.reset();
    }

    geometry_msgs::msg::Twist stop_twist;
    cmd_vel_pub_->publish(stop_twist);

    {
      std::lock_guard<std::mutex> lock(bag_mutex_);
      latest_gesture_ = "NONE";
    }

    resp->success = true;
    resp->message = "Person following stopped.";
    RCLCPP_INFO(get_logger(), "%s (success=%s)", resp->message.c_str(), resp->success ? "true" : "false");
  }

  void check_safety_watchdog()
  {
    if (!is_following_ || max_lost_time_ <= 0.0) {
      return;
    }

    if (is_peeking_avoidance_) {
      const double elapsed = now().seconds() - last_seen_sec_;
      if (elapsed <= peeking_timeout_ + 1.0) {
        return; // Berikan kesempatan bagi manuver peeking obstacle untuk menemukan orang kembali
      }
    }

    const double elapsed = now().seconds() - last_seen_sec_;
    const double seek_timeout = std::max(max_lost_time_ + 5.0, 8.0);
    if (has_locked_once_ && has_last_operator_map_pose_ && elapsed <= seek_timeout) {
      // Allow robot to finish approaching the operator's last known map coordinate
      // without publishing competing zero cmd_vel from the watchdog.
      return;
    }

    if (elapsed > max_lost_time_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 4000,
        "Watchdog: Operator not visible for %.1f s (max: %.1f s)! Stopping robot.",
        elapsed, max_lost_time_);
      if (is_nav_active_ && goal_handle_) {
        action_client_->async_cancel_goal(goal_handle_);
        goal_handle_.reset();
        is_nav_active_ = false;
      }
      // Reset filter so re-acquisition is not blocked by gating
      kf_.reset();
      has_last_filter_time_ = false;
      locked_person_id_ = -1;
      is_moving_ = false;
      in_stop_threshold_ = false;
      current_cmd_vx_ = 0.0;
      current_cmd_vy_ = 0.0;
      current_cmd_wz_ = 0.0;

      geometry_msgs::msg::Twist stop_twist;
      cmd_vel_pub_->publish(stop_twist);

      std_msgs::msg::String status_msg;
      status_msg.data = "LOST";
      follow_status_pub_->publish(status_msg);
    }
  }

  bool call_trigger_service(
    const rclcpp::Client<Trigger>::SharedPtr & client,
    const std::string & srv_name,
    double timeout_sec,
    std::string & out_msg)
  {
    if (!client) {
      out_msg = "Service client " + srv_name + " is null.";
      return false;
    }
    if (!client->wait_for_service(std::chrono::seconds(3))) {
      out_msg = "Service " + srv_name + " unavailable.";
      return false;
    }
    auto req = std::make_shared<Trigger::Request>();
    auto fut = client->async_send_request(req);
    const auto deadline = std::chrono::steady_clock::now() +
      std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(timeout_sec));
    while (rclcpp::ok()) {
      if (fut.wait_for(std::chrono::milliseconds(50)) == std::future_status::ready) {
        auto res = fut.get();
        out_msg = res ? res->message : "";
        return res && res->success;
      }
      if (std::chrono::steady_clock::now() >= deadline) {
        out_msg = "Timeout waiting for service " + srv_name;
        return false;
      }
    }
    out_msg = "Interrupted while waiting for service " + srv_name;
    return false;
  }

  void handle_align_bag(
    const std::shared_ptr<Trigger::Request> /*req*/,
    std::shared_ptr<Trigger::Response> resp)
  {
    // 1. Stop person following if active
    if (is_following_) {
      auto dummy = std::make_shared<Trigger::Response>();
      handle_stop_follow(dummy);
    }

    // 2. Wait until operator gives valid gesture (RIGHT or LEFT)
    RCLCPP_INFO(get_logger(), "[Align Bag] Waiting for operator pointing gesture (LEFT / RIGHT)...");
    const auto wait_start = now();
    const double gesture_timeout = 20.0;
    std::string gest = "NONE";
    bool is_right = false;
    bool is_left = false;

    rclcpp::Rate loop_rate(10);
    while (rclcpp::ok() && (now() - wait_start).seconds() < gesture_timeout) {
      {
        std::lock_guard<std::mutex> lock(bag_mutex_);
        gest = latest_gesture_;
      }
      is_right = (gest.find("RIGHT") != std::string::npos || gest.find("KANAN") != std::string::npos);
      is_left  = (gest.find("LEFT") != std::string::npos || gest.find("KIRI") != std::string::npos);

      if (is_right || is_left) {
        RCLCPP_INFO(get_logger(), "[Align Bag] Gesture detected: %s", gest.c_str());
        break;
      }
      loop_rate.sleep();
    }

    if (!is_right && !is_left) {
      resp->success = false;
      resp->message = "Timeout waiting for operator gesture (latest: " + gest + ")";
      RCLCPP_WARN(get_logger(), "[Align Bag] %s", resp->message.c_str());
      return;
    }

    // 3. Fetch bag detections from ZED
    std::vector<Bag> bags;
    const auto bag_start = now();
    while (rclcpp::ok() && (now() - bag_start).seconds() < 3.0) {
      {
        std::lock_guard<std::mutex> lock(bag_mutex_);
        bags = latest_bags_;
      }
      if (!bags.empty()) {
        break;
      }
      loop_rate.sleep();
    }

    // 4. Filter bag on selected side (rel_y < 0: right, rel_y > 0: left)
    Bag target_bag{0.0, 0.0};
    double min_d = 1e9;
    for (const auto & b : bags) {
      const double rel_y = -b.y; // Robot convention: +Y = left, -Y = right
      if ((is_right && rel_y < 0.0) || (is_left && rel_y > 0.0)) {
        const double d = std::hypot(b.x, rel_y);
        if (d < min_d) { min_d = d; target_bag = {b.x, rel_y}; }
      }
    }

    if (min_d > 1e8) {
      if (!bags.empty()) {
        target_bag = {bags.front().x, -bags.front().y};
        RCLCPP_WARN(get_logger(), "[Align Bag] Bag on specific side not found, targeting nearest bag.");
      } else {
        resp->success = false;
        resp->message = std::string("Bag on ") + (is_right ? "right" : "left") + " side not detected by ZED.";
        return;
      }
    }

    // Lock world position of the pointed target_bag immediately so all other bags are ignored
    double bag_wx = 0.0, bag_wy = 0.0;
    double rx_w = 0.0, ry_w = 0.0, ryaw_w = 0.0;
    bool has_locked_world = get_robot_pose_world(rx_w, ry_w, ryaw_w);
    if (has_locked_world) {
      bag_wx = rx_w + target_bag.x * std::cos(ryaw_w) - target_bag.y * std::sin(ryaw_w);
      bag_wy = ry_w + target_bag.x * std::sin(ryaw_w) + target_bag.y * std::cos(ryaw_w);
      RCLCPP_INFO(
        get_logger(),
        "[Align Bag] Locked pointed bag world coordinate: (%.2f, %.2f). Ignoring other bags.",
        bag_wx, bag_wy);
    }

    // 4. Calculate rotation angle using vision yaw (/vision/yaw_deg)
    auto get_vision_yaw = [&]() {
      std::lock_guard<std::mutex> lock(bag_mutex_);
      return current_yaw_deg_ * M_PI / 180.0;
    };

    const double target_yaw = normalize_angle(get_vision_yaw() + std::atan2(target_bag.y, target_bag.x));
    const auto t0 = now();
    geometry_msgs::msg::Twist twist;

    while (rclcpp::ok() && (now() - t0).seconds() < 5.0) {
      const double err = normalize_angle(target_yaw - get_vision_yaw());
      if (std::abs(err) <= 0.04) break;

      double w = std::clamp(1.2 * err, -0.45, 0.45);
      if (std::abs(w) < 0.12) w = (err > 0 ? 0.12 : -0.12);
      twist.angular.z = w;
      cmd_vel_pub_->publish(twist);
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }

    // 5. Stop rotation
    twist.angular.z = 0.0;
    cmd_vel_pub_->publish(twist);
    {
      std::lock_guard<std::mutex>log(bag_mutex_);
      latest_gesture_ = "NONE";
    }

    std::this_thread::sleep_for(std::chrono::milliseconds(150));

    // 5a-pre. Rotate on locked pointed bag with separate left/right tolerances
    const double align_yaw_deadband_rad = 0.008;
    const double target_cx = bag_frame_width_ * 0.5 + bag_crosshair_x_offset_px_;
    const auto t_vis_align = now();
    RCLCPP_INFO(
      get_logger(),
      "[Align Bag] Rotating toward locked bag (target_cx=%.1f px, tol_left=%.1f px, tol_right=%.1f px)...",
      target_cx, bag_align_tol_left_px_, bag_align_tol_right_px_);

    while (rclcpp::ok() && (now() - t_vis_align).seconds() < 8.0) {
      std::vector<Bag> cur_bags;
      rclcpp::Time b_time{0, 0, RCL_ROS_TIME};
      {
        std::lock_guard<std::mutex> lock(bag_mutex_);
        cur_bags = latest_bags_;
        b_time = latest_bag_time_;
      }

      if (b_time.nanoseconds() > 0 && (now() - b_time).seconds() <= 0.45) {
        Bag align_bag;
        double best_dist = 1e9;
        bool found = false;
        double cur_x = 0.0, cur_y = 0.0, cur_yaw = 0.0;
        const bool have_pose = get_robot_pose_world(cur_x, cur_y, cur_yaw);

        for (const auto & b : cur_bags) {
          if (b.x <= 0.05) continue;
          const double rel_y = -b.y;
          if (has_locked_world && have_pose) {
            const double b_wx = cur_x + b.x * std::cos(cur_yaw) - rel_y * std::sin(cur_yaw);
            const double b_wy = cur_y + b.x * std::sin(cur_yaw) + rel_y * std::cos(cur_yaw);
            const double lock_diff = std::hypot(b_wx - bag_wx, b_wy - bag_wy);
            if (lock_diff > 0.30) {
              continue;
            }
            if (lock_diff < best_dist) {
              best_dist = lock_diff;
              align_bag = b;
              align_bag.y = rel_y;
              found = true;
            }
          } else if (std::abs(rel_y) < 0.8) {
            const double d = std::hypot(b.x, rel_y);
            if (d < best_dist) {
              best_dist = d;
              align_bag = b;
              align_bag.y = rel_y;
              found = true;
            }
          }
        }

        if (found) {
          if (align_bag.has_bbox) {
            const double err_px_x = align_bag.cx - target_cx;
            // err_px_x < 0: bag on left (rotate left -> tol_left); err_px_x > 0: bag on right (rotate right -> tol_right)
            const bool aligned =
              (err_px_x >= -bag_align_tol_left_px_ && err_px_x <= bag_align_tol_right_px_);
            if (aligned) {
              RCLCPP_INFO(
                get_logger(),
                "[Align Bag] Locked bag aligned (cx=%.1f, err=%.1f px, tol=[-%.1f, +%.1f], x=%.2f m, y=%.2f m). Proceeding to approach!",
                align_bag.cx, err_px_x, bag_align_tol_left_px_, bag_align_tol_right_px_,
                align_bag.x, align_bag.y);
              break;
            }
            double raw_wz = std::clamp(-0.0020 * err_px_x, -0.25, 0.25);
            const double min_wz = (std::abs(err_px_x) <= 12.0) ? 0.06 : 0.11;
            if (std::abs(raw_wz) < min_wz) raw_wz = (err_px_x > 0.0) ? -min_wz : min_wz;
            twist.linear.x = 0.0;
            twist.linear.y = 0.0;
            twist.angular.z = raw_wz;
            cmd_vel_pub_->publish(twist);
          } else {
            const double yaw_err = std::atan2(align_bag.y, align_bag.x);
            if (std::abs(yaw_err) <= align_yaw_deadband_rad) {
              RCLCPP_INFO(
                get_logger(),
                "[Align Bag] Heading aligned to bag coordinate (x=%.2f m, y=%.2f m, yaw_err=%.3f rad). Proceeding to approach!",
                align_bag.x, align_bag.y, yaw_err);
              break;
            }
            double raw_wz = std::clamp(1.2 * yaw_err, -0.25, 0.25);
            const double min_wz = (std::abs(yaw_err) < 0.05) ? 0.07 : 0.12;
            if (std::abs(raw_wz) < min_wz) raw_wz = (yaw_err > 0.0) ? min_wz : -min_wz;
            twist.linear.x = 0.0;
            twist.linear.y = 0.0;
            twist.angular.z = raw_wz;
            cmd_vel_pub_->publish(twist);
          }
        }
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }

    twist.linear.x = 0.0;
    twist.linear.y = 0.0;
    twist.angular.z = 0.0;
    cmd_vel_pub_->publish(twist);
    std::this_thread::sleep_for(std::chrono::milliseconds(150));

    // Keep the locked pointed bag position (fallback distance if world pose unavailable)
    const double lock_bx = std::hypot(target_bag.x, target_bag.y);

    // 5a. Straighten arm (helpmecarry_1) before moving to bag coordinates
    std::string srv_msg;
    RCLCPP_INFO(get_logger(), "[Align Bag] Straightening arm (/arm/helpmecarry_1)...");
    if (!call_trigger_service(helpmecarry_1_client_, "/arm/helpmecarry_1", 30.0, srv_msg)) {
      resp->success = false;
      resp->message = "Failed to straighten arm (/arm/helpmecarry_1): " + srv_msg;
      RCLCPP_ERROR(get_logger(), "[Align Bag] %s", resp->message.c_str());
      return;
    }

    // 5b. Lower lifter (/lifter/turun) before moving to bag coordinates
    RCLCPP_INFO(get_logger(), "[Align Bag] Lowering lifter (/lifter/turun)...");
    if (!call_trigger_service(lifter_down_client_, "/lifter/turun", 10.0, srv_msg)) {
      resp->success = false;
      resp->message = "Failed to lower lifter (/lifter/turun): " + srv_msg;
      RCLCPP_ERROR(get_logger(), "[Align Bag] %s", resp->message.c_str());
      return;
    }

    // 5c. Wait until /lifter_state == 1 or 10s timeout before moving to bag
    const auto lifter_down_start = now();
    RCLCPP_INFO(get_logger(), "[Align Bag] Waiting for /lifter_state == 1 (timeout 10.0 s)...");
    const double max_lifter_wait_sec = 10.0;
    while (rclcpp::ok()) {
      const double elapsed = (now() - lifter_down_start).seconds();
      if (lifter_state_received_.load() && lifter_state_.load() == 1) {
        RCLCPP_INFO(
          get_logger(),
          "[Align Bag] Lifter state confirmed (/lifter_state == 1) after %.2f s. Moving to bag...",
          elapsed);
        break;
      }
      if (elapsed >= max_lifter_wait_sec) {
        RCLCPP_WARN(
          get_logger(),
          "[Align Bag] Timeout waiting for /lifter_state == 1 (received=%s, latest=%u) after %.2f s; proceeding to bag.",
          lifter_state_received_.load() ? "true" : "false",
          static_cast<unsigned int>(lifter_state_.load()),
          elapsed);
        break;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }

    // 6. Coordinate-based approach + lock-on-loss to bag_stop_distance_
    const auto t_approach = now();
    const double max_approach_sec = 10.0;
    double last_known_dist = lock_bx;
    bool vision_lost_locked = false;
    double smooth_vx = 0.0;
    double smooth_wz = 0.0;
    auto publish_smoothed_approach = [&](double raw_vx, double raw_wz) {
      const double av = std::clamp(alpha_v_, 0.15, 0.50);
      const double aw = std::clamp(alpha_w_, 0.15, 0.50);
      smooth_vx = (1.0 - av) * smooth_vx + av * raw_vx;
      smooth_wz = (1.0 - aw) * smooth_wz + aw * raw_wz;
      if (std::abs(smooth_vx) < 0.015 && std::abs(raw_vx) < 0.01) smooth_vx = 0.0;
      if (std::abs(smooth_wz) < 0.015 && std::abs(raw_wz) < 0.01) smooth_wz = 0.0;
      geometry_msgs::msg::Twist cmd;
      cmd.linear.x = smooth_vx;
      cmd.linear.y = 0.0;
      cmd.angular.z = smooth_wz;
      cmd_vel_pub_->publish(cmd);
    };

    RCLCPP_INFO(
      get_logger(),
      "[Align Bag] Approaching bag using coordinates (stop_dist=%.2f m)...",
      bag_stop_distance_);

    while (rclcpp::ok() && (now() - t_approach).seconds() < max_approach_sec) {
      std::vector<Bag> current_bags;
      rclcpp::Time bag_time{0, 0, RCL_ROS_TIME};
      {
        std::lock_guard<std::mutex> lock(bag_mutex_);
        current_bags = latest_bags_;
        bag_time = latest_bag_time_;
      }

      const bool bags_fresh =
        (bag_time.nanoseconds() > 0) && ((now() - bag_time).seconds() <= 0.45);

      Bag chosen_bag;
      double min_front_d = 1e9;
      bool found_front_bag = false;

      if (bags_fresh) {
        double cur_x = 0.0, cur_y = 0.0, cur_yaw = 0.0;
        const bool have_pose = get_robot_pose_world(cur_x, cur_y, cur_yaw);

        for (const auto & b : current_bags) {
          if (b.x <= 0.05) continue;
          const double rel_y = -b.y;

          // Jika posisi world bag sudah di-lock, HANYA terima bag yang dekat (<= 0.30 m)
          // dengan posisi bag terkunci agar tidak berpindah ke bag lain!
          if (has_locked_world && have_pose) {
            const double b_wx = cur_x + b.x * std::cos(cur_yaw) - rel_y * std::sin(cur_yaw);
            const double b_wy = cur_y + b.x * std::sin(cur_yaw) + rel_y * std::cos(cur_yaw);
            const double lock_diff = std::hypot(b_wx - bag_wx, b_wy - bag_wy);
            if (lock_diff > 0.30) {
              continue;
            }
            if (lock_diff < min_front_d) {
              min_front_d = lock_diff;
              chosen_bag = b;
              chosen_bag.y = rel_y;
              found_front_bag = true;
            }
          } else {
            const double d = std::hypot(b.x, rel_y);
            if (std::abs(rel_y) < 0.45 && d < min_front_d) {
              min_front_d = d;
              chosen_bag = b;
              chosen_bag.y = rel_y;
              found_front_bag = true;
            }
          }
        }
      }

      if (found_front_bag) {
        vision_lost_locked = false;
        const double bag_dist = std::hypot(chosen_bag.x, chosen_bag.y);
        last_known_dist = bag_dist;

        const double d_err = bag_dist - bag_stop_distance_;

        if (chosen_bag.has_bbox) {
          const double err_px_x = chosen_bag.cx - target_cx;
          const bool px_aligned =
            (err_px_x >= -bag_align_tol_left_px_ && err_px_x <= bag_align_tol_right_px_);

          if (d_err <= 0.0 && px_aligned) {
            RCLCPP_INFO(
              get_logger(),
              "[Align Bag] Reached target distance & aligned to center line: dist=%.2f m, cx=%.1f (err=%.1f px).",
              bag_dist, chosen_bag.cx, err_px_x);
            break;
          }

          if (err_px_x < -std::max(bag_align_tol_left_px_ * 2.0, 25.0) ||
              err_px_x > std::max(bag_align_tol_right_px_ * 2.0, 25.0) ||
              d_err <= 0.0) {
            // Melenceng jauh dari center line atau sudah di jarak stop: tahan maju, putar hadap ke center line
            twist.linear.x = 0.0;
            twist.linear.y = 0.0;
            if (px_aligned) {
              twist.angular.z = 0.0;
            } else {
              double raw_wz = std::clamp(-0.0016 * err_px_x, -0.20, 0.20);
              const double min_wz = (std::abs(err_px_x) <= 15.0) ? 0.06 : 0.10;
              if (std::abs(raw_wz) < min_wz) raw_wz = (err_px_x > 0.0) ? -min_wz : min_wz;
              twist.angular.z = raw_wz;
            }
          } else {
            // Sudah di koridor center line: maju lurus, koreksi halus hanya jika keluar toleransi kiri/kanan
            twist.linear.x = std::clamp(0.40 * d_err, 0.06, 0.20);
            twist.linear.y = 0.0;
            twist.angular.z = px_aligned ? 0.0 : std::clamp(-0.0008 * err_px_x, -0.08, 0.08);
          }
        } else {
          const double yaw_err = std::atan2(chosen_bag.y, chosen_bag.x);
          const bool yaw_centered = (std::abs(yaw_err) <= 0.03);
          if (d_err <= 0.0 && yaw_centered) {
            RCLCPP_INFO(
              get_logger(),
              "[Align Bag] Reached target distance from bag coordinate: dist=%.2f m (x=%.2f, y=%.2f, yaw_err=%.3f rad).",
              bag_dist, chosen_bag.x, chosen_bag.y, yaw_err);
            break;
          }
          if (std::abs(yaw_err) > 0.10 || d_err <= 0.0) {
            twist.linear.x = 0.0;
            twist.linear.y = 0.0;
            if (yaw_centered) {
              twist.angular.z = 0.0;
            } else {
              double raw_wz = std::clamp(1.0 * yaw_err, -0.20, 0.20);
              if (std::abs(raw_wz) < 0.08) raw_wz = (yaw_err > 0.0) ? 0.08 : -0.08;
              twist.angular.z = raw_wz;
            }
          } else {
            twist.linear.x = std::clamp(0.40 * d_err, 0.06, 0.20);
            twist.linear.y = 0.0;
            twist.angular.z = yaw_centered ? 0.0 : std::clamp(0.5 * yaw_err, -0.08, 0.08);
          }
        }
        publish_smoothed_approach(twist.linear.x, twist.angular.z);
      } else {
        // Bag no longer visible (occluded by arm/lifter or blind zone):
        // navigate toward locked world coordinate (bag_wx, bag_wy) up to bag_stop_distance_
        if (!vision_lost_locked) {
          vision_lost_locked = true;
          RCLCPP_INFO(
            get_logger(),
            "[Align Bag] Bag occluded/lost near target. Finishing approach using locked world coordinate.");
        }

        double cur_x = 0.0, cur_y = 0.0, cur_yaw = 0.0;
        if (has_locked_world && get_robot_pose_world(cur_x, cur_y, cur_yaw)) {
          const double dx_w = bag_wx - cur_x;
          const double dy_w = bag_wy - cur_y;
          const double rel_x = dx_w * std::cos(cur_yaw) + dy_w * std::sin(cur_yaw);
          const double rel_y = -dx_w * std::sin(cur_yaw) + dy_w * std::cos(cur_yaw);
          const double dist = std::hypot(rel_x, rel_y);
          if (rel_x <= bag_stop_distance_ || dist <= bag_stop_distance_) {
            RCLCPP_INFO(
              get_logger(),
              "[Align Bag] Reached locked bag distance: dist=%.2f m, rel_x=%.2f m (target: %.2f m).",
              dist, rel_x, bag_stop_distance_);
            break;
          }
          const double d_err = dist - bag_stop_distance_;
          twist.linear.x = std::clamp(0.40 * d_err, 0.06, 0.20);
          twist.linear.y = 0.0;
          twist.angular.z = 0.0;
          publish_smoothed_approach(twist.linear.x, twist.angular.z);
        } else {
          if (last_known_dist <= bag_stop_distance_ + 0.15) {
            RCLCPP_INFO(
              get_logger(),
              "[Align Bag] Bag close (%.2f m) near ZED FOV limit. Finished approach.",
              last_known_dist);
            break;
          }
          twist.linear.x = 0.05;
          twist.linear.y = 0.0;
          twist.angular.z = 0.0;
          publish_smoothed_approach(twist.linear.x, twist.angular.z);
        }
      }

      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }

    // 7. Stop total
    twist.linear.x = 0.0;
    twist.linear.y = 0.0;
    twist.angular.z = 0.0;
    cmd_vel_pub_->publish(twist);

    // 8. Pause 2 seconds before grasping
    RCLCPP_INFO(get_logger(), "[Align Bag] Pausing 2 seconds before grasping...");
    std::this_thread::sleep_for(std::chrono::seconds(2));

    // 9. Execute grasp motion (helpmecarry_grasp)
    RCLCPP_INFO(get_logger(), "[Align Bag] Executing grasp motion (/arm/helpmecarry_grasp)...");
    if (!call_trigger_service(helpmecarry_grasp_client_, "/arm/helpmecarry_grasp", 30.0, srv_msg)) {
      resp->success = false;
      resp->message = "Failed to grasp bag (/arm/helpmecarry_grasp): " + srv_msg;
      RCLCPP_ERROR(get_logger(), "[Align Bag] %s", resp->message.c_str());
      return;
    }

    // 10. Execute post-grasp motion (helpmecarry_2)
    RCLCPP_INFO(get_logger(), "[Align Bag] Executing post-grasp motion (/arm/helpmecarry_2)...");
    if (!call_trigger_service(helpmecarry_2_client_, "/arm/helpmecarry_2", 30.0, srv_msg)) {
      resp->success = false;
      resp->message = "Failed to execute /arm/helpmecarry_2: " + srv_msg;
      RCLCPP_ERROR(get_logger(), "[Align Bag] %s", resp->message.c_str());
      return;
    }

    resp->success = true;
    resp->message = std::string("Robot aligned, approached ") +
                    (is_right ? "right" : "left") + " bag, and completed grasp sequence.";
    RCLCPP_INFO(get_logger(), "%s (success=%s)", resp->message.c_str(), resp->success ? "true" : "false");
  }

  void handle_step_back(
    const std::shared_ptr<Trigger::Request> /*req*/,
    std::shared_ptr<Trigger::Response> resp)
  {
    RCLCPP_INFO(get_logger(), "\033[1;36m[Step Back]\033[0m Menerima perintah service mundur...");

    // 1. Stop person following jika sedang aktif
    if (is_following_) {
      auto dummy = std::make_shared<Trigger::Response>();
      handle_stop_follow(dummy);
    }

    // 2. Clear deteksi tas lama sebelum mulai mundur
    {
      std::lock_guard<std::mutex> lock(bag_mutex_);
      latest_bags_.clear();
    }

    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    const auto t_start = now();
    bool two_bags_detected = false;
    rclcpp::Time two_bags_detected_time{0, 0, RCL_ROS_TIME};
    bool two_bags_completed = false;
    bool person_dist_reached = false;
    bool obstacle_detected = false;
    double last_person_dist = 0.0;
    double last_bag_dist = 0.0;
    int detected_bag_count = 0;

    RCLCPP_INFO(
      get_logger(),
      "[Step Back] Robot mulai bergerak mundur (speed: -%.2f m/s, target operator dist: %.2f m, target bags: %d, keep: %.1fs, timeout: %.1f s)",
      std::abs(step_back_speed_), step_back_person_distance_, step_back_target_bags_, step_back_bag_keep_sec_, step_back_timeout_);

    while (rclcpp::ok()) {
      const double elapsed = (now() - t_start).seconds();
      if (elapsed > step_back_timeout_) {
        RCLCPP_WARN(get_logger(), "[Step Back] Timeout (%.1f s) tercapai.", step_back_timeout_);
        break;
      }

      // Check 1: Deteksi 2 Tas dari Vision YOLO (/vision/bag_detections)
      if (!two_bags_detected) {
        std::lock_guard<std::mutex> lock(bag_mutex_);
        if ((now() - latest_bag_time_).seconds() < 1.0) {
          int count = 0;
          double sum_dist = 0.0;
          for (const auto & b : latest_bags_) {
            if (b.x > 0.05) {
              count++;
              sum_dist += std::hypot(b.x, b.y);
            }
          }
          if (count >= step_back_target_bags_) {
            two_bags_detected = true;
            two_bags_detected_time = now();
            detected_bag_count = count;
            last_bag_dist = sum_dist / count;
            RCLCPP_INFO(
              get_logger(),
              "\033[1;32m[Step Back]\033[0m %d tas terdeteksi (rata-rata jarak %.2f m)! Mempertahankan perintah mundur selama %.1f detik...",
              count, last_bag_dist, step_back_bag_keep_sec_);
          }
        }
      }

      // Jika 2 tas sudah terdeteksi, pertahankan mundur selama step_back_bag_keep_sec_ (1 detik)
      if (two_bags_detected) {
        const double keep_elapsed = (now() - two_bags_detected_time).seconds();
        if (keep_elapsed >= step_back_bag_keep_sec_) {
          two_bags_completed = true;
          RCLCPP_INFO(
            get_logger(),
            "\033[1;32m[Step Back]\033[0m Selesai mempertahankan mundur %.1f detik setelah mendeteksi %d tas. Berhenti mundur.",
            step_back_bag_keep_sec_, detected_bag_count);
          break;
        }
      } else {
        // Check 2: Jika 2 tas belum terdeteksi, mundur hingga operator/orang terdekat berjarak >= step_back_person_distance_ (1.8 m)
        std::lock_guard<std::mutex> lock(person_mutex_);
        if ((now() - latest_person_time_).seconds() < 1.0) {
          const Person * target_operator = nullptr;
          double min_op_dist = 1e9;
          const Person * target_person = nullptr;
          double min_person_dist = 1e9;

          // Cari operator terdekat di depan robot (atau orang terdekat sebagai fallback jika tidak ada label operator)
          for (const auto & p : latest_persons_) {
            if (p.x <= 0.10) continue;
            const double d = std::hypot(p.x, p.y);

            if (p.is_operator) {
              if (d < min_op_dist) {
                min_op_dist = d;
                target_operator = &p;
              }
            }
            if (d < min_person_dist) {
              min_person_dist = d;
              target_person = &p;
            }
          }

          // Prioritaskan operator terdekat jika ada, jika tidak gunakan orang terdekat di depan
          const Person * chosen_target = (target_operator != nullptr) ? target_operator : target_person;
          const double target_dist = (target_operator != nullptr) ? min_op_dist : min_person_dist;

          if (chosen_target != nullptr && target_dist < 1e8) {
            if (target_dist >= step_back_person_distance_) {
              person_dist_reached = true;
              last_person_dist = target_dist;
            }
          }
        }

        if (person_dist_reached) {
          RCLCPP_INFO(
            get_logger(),
            "\033[1;32m[Step Back]\033[0m 2 tas belum terdeteksi, jarak operator/orang terdekat mencapai %.2f m (>= %.2f m)! Berhenti mundur.",
            last_person_dist, step_back_person_distance_);
          break;
        }
      }

      // Check 3: Safety check obstacle di belakang robot via LiDAR (/scan)
      if (enable_avoidance_) {
        sensor_msgs::msg::LaserScan::SharedPtr scan;
        {
          std::lock_guard<std::mutex> lock(scan_mutex_);
          scan = latest_scan_;
        }
        if (scan && !scan->ranges.empty()) {
          double laser_tx = 0.0, laser_ty = 0.0, laser_yaw = 3.1415926535;
          try {
            auto tf_laser = tf_buffer_->lookupTransform(
              frame_base_, scan->header.frame_id, tf2::TimePointZero);
            laser_tx = tf_laser.transform.translation.x;
            laser_ty = tf_laser.transform.translation.y;
            const auto & rq = tf_laser.transform.rotation;
            const double siny = 2.0 * (rq.w * rq.z + rq.x * rq.y);
            const double cosy = 1.0 - 2.0 * (rq.y * rq.y + rq.z * rq.z);
            laser_yaw = std::atan2(siny, cosy);
          } catch (const tf2::TransformException &) {
            laser_yaw = 3.1415926535;
          }

          const int num_readings = static_cast<int>(scan->ranges.size());
          for (int i = 0; i < num_readings; ++i) {
            const float r = scan->ranges[i];
            if (!std::isfinite(r) || r < scan->range_min || r > scan->range_max) continue;
            const double angle_laser = scan->angle_min + i * scan->angle_increment;
            double angle_base = angle_laser + laser_yaw;
            angle_base = std::atan2(std::sin(angle_base), std::cos(angle_base));
            const double obs_x = laser_tx + r * std::cos(angle_base);
            const double obs_y = laser_ty + r * std::sin(angle_base);

            // Obstacle tepat di belakang robot (zona bahaya tabrakan mundur)
            if (obs_x < -footprint_radius_ && obs_x > -(footprint_radius_ + 0.15) &&
                std::abs(obs_y) < corridor_width_) {
              obstacle_detected = true;
              break;
            }
          }
        }
      }
      if (obstacle_detected) {
        RCLCPP_WARN(
          get_logger(),
          "\033[1;33m[Step Back]\033[0m Terdeteksi rintangan di belakang robot! Berhenti mundur demi keselamatan.");
        break;
      }

      // Kirim perintah mundur
      geometry_msgs::msg::Twist twist;
      twist.linear.x = -std::abs(step_back_speed_);
      twist.linear.y = 0.0;
      twist.angular.z = 0.0;
      cmd_vel_pub_->publish(twist);

      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }

    // Stop total pergerakan robot
    geometry_msgs::msg::Twist stop_twist;
    cmd_vel_pub_->publish(stop_twist);

    char dist_buf[32];
    if (obstacle_detected) {
      resp->success = false;
      resp->message = "Mundur dihentikan: terdeteksi rintangan di belakang robot.";
    } else if (two_bags_completed || two_bags_detected) {
      std::snprintf(dist_buf, sizeof(dist_buf), "%.2f", last_bag_dist);
      char keep_buf[32];
      std::snprintf(keep_buf, sizeof(keep_buf), "%.1f", step_back_bag_keep_sec_);
      resp->success = true;
      resp->message = std::string("Mundur selesai: ") + std::to_string(detected_bag_count) +
                      " tas terdeteksi pada jarak rata-rata " + dist_buf +
                      " m (mundur dipertahankan " + keep_buf + " s).";
    } else if (person_dist_reached) {
      std::snprintf(dist_buf, sizeof(dist_buf), "%.2f", last_person_dist);
      char target_buf[32];
      std::snprintf(target_buf, sizeof(target_buf), "%.2f", step_back_person_distance_);
      resp->success = true;
      resp->message = std::string("Mundur selesai: 2 tas belum terdeteksi, jarak operator/orang terdekat mencapai ") + dist_buf +
                      " m (target: " + target_buf + " m).";
    } else {
      char timeout_buf[32];
      std::snprintf(timeout_buf, sizeof(timeout_buf), "%.1f", step_back_timeout_);
      char target_buf[32];
      std::snprintf(target_buf, sizeof(target_buf), "%.2f", step_back_person_distance_);
      resp->success = false;
      resp->message = std::string("Mundur timeout (") + timeout_buf +
                      " s) sebelum mendeteksi 2 tas atau jarak operator mencapai " + target_buf + " m.";
    }

    RCLCPP_INFO(get_logger(), "[Step Back] %s (success=%s)", resp->message.c_str(), resp->success ? "true" : "false");
  }

  void handle_approach_operator(
    const std::shared_ptr<Trigger::Request> /*req*/,
    std::shared_ptr<Trigger::Response> resp)
  {
    RCLCPP_INFO(
      get_logger(),
      "\033[1;36m[Approach Operator]\033[0m Mendekati operator hingga threshold <= %.2f m (speed: %.2f m/s, timeout: %.1f s)...",
      operator_approach_distance_, operator_approach_speed_, operator_approach_timeout_);

    if (is_following_) {
      auto dummy = std::make_shared<Trigger::Response>();
      handle_stop_follow(dummy);
    }

    const auto t_start = now();
    auto last_valid_time = t_start;
    auto in_dist_since = t_start;
    bool has_in_dist_since = false;
    bool has_valid = false;
    bool reached = false;
    bool target_lost = false;
    bool obstacle_detected = false;
    double last_dist = 0.0;
    double last_bearing = 0.0;
    int reached_frames = 0;

    while (rclcpp::ok()) {
      const auto current_time = now();
      if ((current_time - t_start).seconds() > operator_approach_timeout_) {
        RCLCPP_WARN(
          get_logger(),
          "[Approach Operator] Timeout (%.1f s) tercapai (dist=%.2f m).",
          operator_approach_timeout_, last_dist);
        break;
      }

      bool found_now = false;
      double cur_dist = 0.0;
      double cur_bearing = 0.0;
      {
        std::lock_guard<std::mutex> lock(person_mutex_);
        if ((current_time - latest_person_time_).seconds() < 1.0) {
          double min_op_dist = 1e9;
          double min_person_dist = 1e9;
          double op_bearing = 0.0;
          double person_bearing = 0.0;

          for (const auto & p : latest_persons_) {
            if (!std::isfinite(p.x) || !std::isfinite(p.y) || p.x <= 0.10) continue;
            const double d = std::hypot(p.x, p.y);
            if (d > max_range_ || d < 0.15) continue;
            // Konvensi sumbu kamera/robot sama dengan line 774: > 0 kiri, < 0 kanan
            const double b = std::atan2(-p.y, p.x);

            if (p.is_operator && d < min_op_dist) {
              min_op_dist = d;
              op_bearing = b;
            }
            if (d < min_person_dist) {
              min_person_dist = d;
              person_bearing = b;
            }
          }

          if (min_op_dist < 1e8) {
            found_now = true;
            cur_dist = min_op_dist;
            cur_bearing = op_bearing;
          } else if (min_person_dist < 1e8) {
            found_now = true;
            cur_dist = min_person_dist;
            cur_bearing = person_bearing;
          }
        }
      }

      if (found_now) {
        has_valid = true;
        last_dist = cur_dist;
        last_bearing = cur_bearing;
        last_valid_time = current_time;
      } else if ((current_time - last_valid_time).seconds() > 1.5) {
        RCLCPP_WARN(get_logger(), "[Approach Operator] Operator hilang dari pandangan (> 1.5 s); berhenti.");
        target_lost = true;
        break;
      }

      geometry_msgs::msg::Twist twist;
      if (!has_valid) {
        cmd_vel_pub_->publish(twist);
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        continue;
      }

      if (last_dist <= operator_approach_distance_) {
        if (!has_in_dist_since) {
          in_dist_since = current_time;
          has_in_dist_since = true;
        }
        if (std::abs(last_bearing) <= deadband_stop_ ||
            (current_time - in_dist_since).seconds() >= 2.0)
        {
          reached_frames++;
          cmd_vel_pub_->publish(twist);
          if (reached_frames >= 2) {
            reached = true;
            break;
          }
        } else {
          twist.linear.x = 0.0;
          twist.angular.z = std::clamp(kp_yaw_ * last_bearing, -max_wz_, max_wz_);
          cmd_vel_pub_->publish(twist);
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        continue;
      }

      reached_frames = 0;
      has_in_dist_since = false;

      // Safety check obstacle di depan robot via LiDAR (/scan), mengabaikan kaki operator
      if (enable_avoidance_) {
        sensor_msgs::msg::LaserScan::SharedPtr scan;
        {
          std::lock_guard<std::mutex> lock(scan_mutex_);
          scan = latest_scan_;
        }
        if (scan && !scan->ranges.empty()) {
          double laser_tx = 0.0, laser_ty = 0.0, laser_yaw = 3.1415926535;
          try {
            auto tf_laser = tf_buffer_->lookupTransform(
              frame_base_, scan->header.frame_id, tf2::TimePointZero);
            laser_tx = tf_laser.transform.translation.x;
            laser_ty = tf_laser.transform.translation.y;
            const auto & rq = tf_laser.transform.rotation;
            const double siny = 2.0 * (rq.w * rq.z + rq.x * rq.y);
            const double cosy = 1.0 - 2.0 * (rq.y * rq.y + rq.z * rq.z);
            laser_yaw = std::atan2(siny, cosy);
          } catch (const tf2::TransformException &) {
            laser_yaw = 3.1415926535;
          }

          const int num_readings = static_cast<int>(scan->ranges.size());
          for (int i = 0; i < num_readings; ++i) {
            const float r = scan->ranges[i];
            if (!std::isfinite(r) || r < scan->range_min || r > scan->range_max) continue;
            const double angle_laser = scan->angle_min + i * scan->angle_increment;
            double angle_base = angle_laser + laser_yaw;
            angle_base = std::atan2(std::sin(angle_base), std::cos(angle_base));
            const double obs_x = laser_tx + r * std::cos(angle_base);
            const double obs_y = laser_ty + r * std::sin(angle_base);

            if (std::hypot(obs_x, obs_y) < footprint_radius_) continue;
            if (std::abs(angle_base - last_bearing) < 0.30 && std::abs(r - last_dist) < 0.40) continue;

            if (obs_x > footprint_radius_ && obs_x < min_stop_x_ &&
                std::abs(obs_y) < corridor_width_)
            {
              obstacle_detected = true;
              break;
            }
          }
        }
      }
      if (obstacle_detected) {
        RCLCPP_WARN(
          get_logger(),
          "[Approach Operator] Terdeteksi rintangan di depan robot! Berhenti demi keselamatan.");
        break;
      }

      const double dist_err = std::max(0.0, last_dist - operator_approach_distance_);
      const double max_v = std::clamp(std::abs(operator_approach_speed_), min_vx_, max_vx_);
      const double v_desired = std::clamp(kp_dist_ * dist_err, min_vx_, max_v);
      if (std::abs(last_bearing) > 1.10) {
        twist.linear.x = 0.0;
      } else {
        twist.linear.x = v_desired * std::max(0.25, std::cos(last_bearing));
      }

      double eff_bearing = 0.0;
      if (last_bearing > deadband_moving_) {
        eff_bearing = last_bearing - deadband_moving_;
      } else if (last_bearing < -deadband_moving_) {
        eff_bearing = last_bearing + deadband_moving_;
      }
      twist.angular.z = std::clamp(kp_yaw_ * eff_bearing, -max_wz_, max_wz_);
      cmd_vel_pub_->publish(twist);

      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }

    geometry_msgs::msg::Twist stop_twist;
    cmd_vel_pub_->publish(stop_twist);

    char dist_buf[32];
    char target_buf[32];
    std::snprintf(dist_buf, sizeof(dist_buf), "%.2f", last_dist);
    std::snprintf(target_buf, sizeof(target_buf), "%.2f", operator_approach_distance_);

    resp->success = reached;
    if (reached) {
      resp->message = std::string("Operator tercapai pada jarak ") + dist_buf +
                      " m (threshold: " + target_buf + " m).";
    } else if (obstacle_detected) {
      resp->message = "Approach dihentikan: terdeteksi rintangan di depan robot.";
    } else if (target_lost) {
      resp->message = "Approach dihentikan: operator hilang dari pandangan.";
    } else {
      char timeout_buf[32];
      std::snprintf(timeout_buf, sizeof(timeout_buf), "%.1f", operator_approach_timeout_);
      resp->message = std::string("Approach timeout (") + timeout_buf +
                      " s) sebelum mencapai jarak " + target_buf + " m (terakhir: " + dist_buf + " m).";
    }

    RCLCPP_INFO(
      get_logger(),
      "[Approach Operator] %s (success=%s)",
      resp->message.c_str(), resp->success ? "true" : "false");
  }

  double get_robot_heading()
  {
    try {
      auto trans = tf_buffer_->lookupTransform(frame_map_, frame_base_, tf2::TimePointZero);
      const auto & rq = trans.transform.rotation;
      const double siny_cosp = 2.0 * (rq.w * rq.z + rq.x * rq.y);
      const double cosy_cosp = 1.0 - 2.0 * (rq.y * rq.y + rq.z * rq.z);
      return std::atan2(siny_cosp, cosy_cosp);
    } catch (const tf2::TransformException &) {
      try {
        auto trans = tf_buffer_->lookupTransform("odom", frame_base_, tf2::TimePointZero);
        const auto & rq = trans.transform.rotation;
        const double siny_cosp = 2.0 * (rq.w * rq.z + rq.x * rq.y);
        const double cosy_cosp = 1.0 - 2.0 * (rq.y * rq.y + rq.z * rq.z);
        return std::atan2(siny_cosp, cosy_cosp);
      } catch (const tf2::TransformException &) {
        std::lock_guard<std::mutex> lock(bag_mutex_);
        return current_yaw_deg_ * M_PI / 180.0;
      }
    }
  }

  bool get_robot_pose_world(double & wx, double & wy, double & wyaw)
  {
    const char * ref_frames[2] = { frame_map_.c_str(), "odom" };
    for (const char * ref : ref_frames) {
      try {
        auto trans = tf_buffer_->lookupTransform(ref, frame_base_, tf2::TimePointZero);
        wx = trans.transform.translation.x;
        wy = trans.transform.translation.y;
        const auto & rq = trans.transform.rotation;
        const double siny = 2.0 * (rq.w * rq.z + rq.x * rq.y);
        const double cosy = 1.0 - 2.0 * (rq.y * rq.y + rq.z * rq.z);
        wyaw = std::atan2(siny, cosy);
        return true;
      } catch (const tf2::TransformException &) {
      }
    }
    return false;
  }

  struct LegCluster
  {
    double x{0.0};
    double y{0.0};
    double dist{0.0};
    double span{0.0};
    int count{0};
  };

  std::vector<LegCluster> extract_leg_clusters(
    const sensor_msgs::msg::LaserScan::SharedPtr & scan,
    double laser_tx, double laser_ty, double laser_yaw)
  {
    std::vector<LegCluster> clusters;
    if (!scan || scan->ranges.empty()) return clusters;

    struct Pt { double x; double y; };
    std::vector<Pt> current_pts;

    const int num_readings = static_cast<int>(scan->ranges.size());
    for (int i = 0; i < num_readings; ++i) {
      const float r = scan->ranges[i];
      if (!std::isfinite(r) || r < 0.15f || r > max_range_) {
        if (current_pts.size() >= 3) {
          double sum_x = 0.0, sum_y = 0.0;
          for (const auto & p : current_pts) {
            sum_x += p.x;
            sum_y += p.y;
          }
          const double cx = sum_x / current_pts.size();
          const double cy = sum_y / current_pts.size();
          const double span = std::hypot(current_pts.front().x - current_pts.back().x,
                                         current_pts.front().y - current_pts.back().y);
          if (span >= 0.04 && span <= 0.40) {
            clusters.push_back({cx, cy, std::hypot(cx, cy), span, static_cast<int>(current_pts.size())});
          }
        }
        current_pts.clear();
        continue;
      }

      const double angle = scan->angle_min + i * scan->angle_increment;
      const double cos_a = std::cos(angle + laser_yaw);
      const double sin_a = std::sin(angle + laser_yaw);
      const double lx = laser_tx + r * cos_a;
      const double ly = laser_ty + r * sin_a;

      if (!current_pts.empty()) {
        const double d_prev = std::hypot(lx - current_pts.back().x, ly - current_pts.back().y);
        if (d_prev > 0.15) {
          if (current_pts.size() >= 3) {
            double sum_x = 0.0, sum_y = 0.0;
            for (const auto & p : current_pts) {
              sum_x += p.x;
              sum_y += p.y;
            }
            const double cx = sum_x / current_pts.size();
            const double cy = sum_y / current_pts.size();
            const double span = std::hypot(current_pts.front().x - current_pts.back().x,
                                           current_pts.front().y - current_pts.back().y);
            if (span >= 0.04 && span <= 0.40) {
              clusters.push_back({cx, cy, std::hypot(cx, cy), span, static_cast<int>(current_pts.size())});
            }
          }
          current_pts.clear();
        }
      }
      current_pts.push_back({lx, ly});
    }

    if (current_pts.size() >= 3) {
      double sum_x = 0.0, sum_y = 0.0;
      for (const auto & p : current_pts) {
        sum_x += p.x;
        sum_y += p.y;
      }
      const double cx = sum_x / current_pts.size();
      const double cy = sum_y / current_pts.size();
      const double span = std::hypot(current_pts.front().x - current_pts.back().x,
                                     current_pts.front().y - current_pts.back().y);
      if (span >= 0.04 && span <= 0.40) {
        clusters.push_back({cx, cy, std::hypot(cx, cy), span, static_cast<int>(current_pts.size())});
      }
    }

    return clusters;
  }

  struct ClearanceSummary {
    double front{999.0};
    double back{999.0};
    double left{999.0};
    double right{999.0};
    double min_any{999.0};
  };

  ClearanceSummary get_clearance_summary()
  {
    ClearanceSummary sum;
    sensor_msgs::msg::LaserScan::SharedPtr scan;
    {
      std::lock_guard<std::mutex> lock(scan_mutex_);
      scan = latest_scan_;
    }
    if (!scan || scan->ranges.empty()) return sum;

    double laser_tx = 0.0, laser_ty = 0.0, laser_yaw = 3.1415926535;
    try {
      auto tf_laser = tf_buffer_->lookupTransform(frame_base_, scan->header.frame_id, tf2::TimePointZero);
      laser_tx = tf_laser.transform.translation.x;
      laser_ty = tf_laser.transform.translation.y;
      const auto & rq = tf_laser.transform.rotation;
      const double siny = 2.0 * (rq.w * rq.z + rq.x * rq.y);
      const double cosy = 1.0 - 2.0 * (rq.y * rq.y + rq.z * rq.z);
      laser_yaw = std::atan2(siny, cosy);
    } catch (...) {}

    const int n = static_cast<int>(scan->ranges.size());
    for (int i = 0; i < n; ++i) {
      const float r = scan->ranges[i];
      if (!std::isfinite(r) || r < scan->range_min || r > scan->range_max) continue;
      const double angle_laser = scan->angle_min + i * scan->angle_increment;
      const double angle_base = normalize_angle(angle_laser + laser_yaw);
      const double px = laser_tx + r * std::cos(angle_base);
      const double py = laser_ty + r * std::sin(angle_base);
      const double d = std::hypot(px, py);
      if (d < 0.22) continue; // Abaikan pantulan rangka/sasis robot sendiri

      if (d < sum.min_any) sum.min_any = d;

      // Sektor Depan (-30 s.d. +30 deg)
      if (std::abs(angle_base) < 0.52) {
        if (d < sum.front) sum.front = d;
      }
      // Sektor Belakang (> 150 deg atau < -150 deg)
      else if (std::abs(angle_base) > 2.62) {
        if (d < sum.back) sum.back = d;
      }
      // Sektor Kiri (60 s.d. 120 deg)
      else if (angle_base > 1.05 && angle_base < 2.09) {
        if (d < sum.left) sum.left = d;
      }
      // Sektor Kanan (-120 s.d. -60 deg)
      else if (angle_base < -1.05 && angle_base > -2.09) {
        if (d < sum.right) sum.right = d;
      }
    }
    return sum;
  }

  double find_safe_heading(double & out_best_clearance)
  {
    sensor_msgs::msg::LaserScan::SharedPtr scan;
    {
      std::lock_guard<std::mutex> lock(scan_mutex_);
      scan = latest_scan_;
    }

    out_best_clearance = 0.0;
    if (!scan || scan->ranges.empty()) {
      RCLCPP_WARN(get_logger(), "\033[1;31m[Safe Rotate]\033[0m Data LaserScan /scan tidak tersedia!");
      return 0.0;
    }

    // 1. Transform laser frame ke base_link
    double laser_tx = 0.0;
    double laser_ty = 0.0;
    double laser_yaw = 3.1415926535;
    try {
      auto tf_laser = tf_buffer_->lookupTransform(frame_base_, scan->header.frame_id, tf2::TimePointZero);
      laser_tx = tf_laser.transform.translation.x;
      laser_ty = tf_laser.transform.translation.y;
      const auto & rq = tf_laser.transform.rotation;
      const double siny = 2.0 * (rq.w * rq.z + rq.x * rq.y);
      const double cosy = 1.0 - 2.0 * (rq.y * rq.y + rq.z * rq.z);
      laser_yaw = std::atan2(siny, cosy);
    } catch (const tf2::TransformException &) {
      laser_yaw = 3.1415926535;
    }

    // 2. Tentukan arah relatif robot menuju titik origin (homing)
    double angle_to_origin_rel = M_PI; // Default 180 deg (belakang robot)
    try {
      auto trans = tf_buffer_->lookupTransform(frame_map_, frame_base_, tf2::TimePointZero);
      const double rx = trans.transform.translation.x;
      const double ry = trans.transform.translation.y;
      const auto & rq = trans.transform.rotation;
      const double siny = 2.0 * (rq.w * rq.z + rq.x * rq.y);
      const double cosy = 1.0 - 2.0 * (rq.y * rq.y + rq.z * rq.z);
      const double ryaw = std::atan2(siny, cosy);
      if (origin_recorded_) {
        const double origin_map_yaw = std::atan2(origin_y_ - ry, origin_x_ - rx);
        angle_to_origin_rel = normalize_angle(origin_map_yaw - ryaw);
      }
    } catch (const tf2::TransformException &) {
      // TF map belum siap, gunakan default M_PI
    }

    // 3. Konversi semua titik scan yang valid ke koordinat base_link
    struct LaserPt { double x, y; };
    std::vector<LaserPt> pts;
    pts.reserve(scan->ranges.size());
    const int n = static_cast<int>(scan->ranges.size());
    for (int i = 0; i < n; ++i) {
      const float r = scan->ranges[i];
      if (!std::isfinite(r) || r < scan->range_min || r > scan->range_max) continue;
      const double angle_laser = scan->angle_min + i * scan->angle_increment;
      const double angle_base = normalize_angle(angle_laser + laser_yaw);
      const double px = laser_tx + r * std::cos(angle_base);
      const double py = laser_ty + r * std::sin(angle_base);
      if (std::hypot(px, py) < 0.22) continue; // Abaikan titik internal robot
      pts.push_back({px, py});
    }

    if (pts.empty()) {
      out_best_clearance = 3.0;
      return angle_to_origin_rel;
    }

    // 4. Evaluasi 36 kandidat heading (-180 sampai +180 derajat)
    const int num_candidates = 36;
    const double step = 2.0 * M_PI / num_candidates;
    const double corridor_half_width = std::max(0.32, corridor_width_);
    const double max_eval_dist = 3.5;

    double best_score = -1e9;
    double best_heading = 0.0;
    double best_clearance = 0.0;
    double front_clearance = max_eval_dist;

    for (int c = 0; c < num_candidates; ++c) {
      const double phi = normalize_angle(-M_PI + c * step);
      const double cos_p = std::cos(phi);
      const double sin_p = std::sin(phi);

      double min_fwd = max_eval_dist;
      for (const auto & p : pts) {
        // Rotasi titik ke koordinat lokal kandidat heading
        const double fwd = p.x * cos_p + p.y * sin_p;
        const double lat = -p.x * sin_p + p.y * cos_p;

        if (fwd > 0.05 && fwd < max_eval_dist && std::abs(lat) < corridor_half_width) {
          if (fwd < min_fwd) {
            min_fwd = fwd;
          }
        }
      }

      if (std::abs(phi) < 0.15) {
        front_clearance = min_fwd;
      }

      // Hitung skor:
      // Area dengan clearance < 0.60 m dianggap terhalang rintangan
      double score = 0.0;
      const double safe_threshold = 0.60; // 0.60 m
      if (min_fwd < safe_threshold) {
        score = -100.0 + min_fwd;
      } else {
        // Keselarasan dengan arah origin (1.0 jika tepat menuju origin, 0.0 jika bertolak belakang)
        const double origin_align = 0.5 * (1.0 + std::cos(phi - angle_to_origin_rel));
        // Bonus clearance: jika clearance sudah aman (>= 1.2 m), beri skor penuh
        const double cl_bonus = std::min(min_fwd, 1.5) / 1.5;
        // Prioritas utama: Kepala robot HARUS MENGHADAP KE ARAH ORIGIN (bobot 10.0),
        // clearance sebagai syarat keamanan dan penentu tie-breaker (bobot 1.0).
        score = origin_align * 10.0 + cl_bonus * 1.0;
      }

      if (score > best_score) {
        best_score = score;
        best_heading = phi;
        best_clearance = min_fwd;
      }
    }

    out_best_clearance = best_clearance;
    RCLCPP_INFO(
      get_logger(),
      "\033[1;36m[SAFE ROTATE SCAN]\033[0m Evaluasi Heading: Best Angle=%.1f° (Clearance=%.2f m, Score=%.2f) | Clearance Depan Saat Ini=%.2f m | Arah Origin=%.1f°",
      best_heading * 180.0 / M_PI, best_clearance, best_score, front_clearance, angle_to_origin_rel * 180.0 / M_PI);

    return best_heading;
  }

  bool rotate_to_safe_area(double max_duration_sec = 8.0)
  {
    double clearance = 0.0;
    double safe_rel_yaw = find_safe_heading(clearance);

    // Jika depan sudah aman (clearance >= 1.0 m) dan heading aman hanya berbeda kecil (< 15 deg), lewati
    if (std::abs(safe_rel_yaw) < 0.26 && clearance >= 1.0) {
      RCLCPP_INFO(
        get_logger(),
        "\033[1;32m[SAFE ROTATE]\033[0m Area depan robot sudah lapang (clearance: %.2f m) dan selaras. Rotasi tidak diperlukan.",
        clearance);
      return true;
    }

    const double start_yaw = get_robot_heading();
    const double target_yaw = normalize_angle(start_yaw + safe_rel_yaw);
    const auto t_start = now();

    RCLCPP_INFO(
      get_logger(),
      "\033[1;33m[SAFE ROTATE START]\033[0m Memulai rotasi aman di tempat: Start Yaw=%.1f° -> Target Yaw=%.1f° (Perlu putar %.1f°, Area Lapang: %.2fm)...",
      start_yaw * 180.0 / M_PI, target_yaw * 180.0 / M_PI, safe_rel_yaw * 180.0 / M_PI, clearance);

    geometry_msgs::msg::Twist twist;
    rclcpp::Rate rate(20);
    int loop_count = 0;

    while (rclcpp::ok()) {
      const double elapsed = (now() - t_start).seconds();
      if (elapsed > max_duration_sec) {
        RCLCPP_WARN(
          get_logger(),
          "\033[1;31m[SAFE ROTATE TIMEOUT]\033[0m Waktu rotasi melebihi %.1f s. Menghentikan putaran in-place.",
          max_duration_sec);
        break;
      }

      // Safety check rintangan yang benar-benar menempel bodi luar robot (< 0.26 m dari pusat)
      ClearanceSummary clear = get_clearance_summary();
      if (clear.min_any < 0.26) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 1000,
          "\033[1;31m[SAFE ROTATE EMERGENCY STOP]\033[0m Objek sangat dekat dengan bodi (jarak: %.2f m)! Rotasi dihentikan darurat.",
          clear.min_any);
        break;
      }

      const double cur_yaw = get_robot_heading();
      const double err = normalize_angle(target_yaw - cur_yaw);

      // Selesai jika deviasi sudut <= 0.08 rad (~4.5 deg)
      if (std::abs(err) <= 0.08) {
        RCLCPP_INFO(
          get_logger(),
          "\033[1;32m[SAFE ROTATE SUCCEEDED]\033[0m Rotasi in-place berhasil diselesaikan! Posisi akhir: %.1f° (sisa error: %.1f°, waktu: %.2f s).",
          cur_yaw * 180.0 / M_PI, err * 180.0 / M_PI, elapsed);
        break;
      }

      // Proportional angular speed dengan batas minimum untuk mengatasi friksi roda
      double wz = std::clamp(1.2 * err, -max_wz_, max_wz_);
      if (std::abs(wz) < 0.15) {
        wz = (err > 0.0 ? 0.15 : -0.15);
      }

      twist.linear.x = 0.0;
      twist.linear.y = 0.0;
      twist.angular.z = wz;
      cmd_vel_pub_->publish(twist);

      loop_count++;
      if (loop_count % 5 == 0) { // Print setiap ~250 ms
        RCLCPP_INFO(
          get_logger(),
          "[SAFE ROTATE RUNNING] t=%.1fs | Yaw Saat Ini: %.1f° -> Target: %.1f° | Sisa Error: %.1f° | Cmd Vel Wz: %.2f rad/s",
          elapsed, cur_yaw * 180.0 / M_PI, target_yaw * 180.0 / M_PI, err * 180.0 / M_PI, wz);
      }

      rate.sleep();
    }

    // Stop total pergerakan robot
    geometry_msgs::msg::Twist stop_twist;
    cmd_vel_pub_->publish(stop_twist);
    std::this_thread::sleep_for(std::chrono::milliseconds(200));

    return true;
  }

  bool rotate_180_towards_open_space(double max_duration_sec = 12.0)
  {
    sensor_msgs::msg::LaserScan::SharedPtr scan;
    {
      std::lock_guard<std::mutex> lock(scan_mutex_);
      scan = latest_scan_;
    }

    double turn_dir = 1.0; // +1.0 = CCW (kiri), -1.0 = CW (kanan)
    double clearance_left = 0.0;
    double clearance_right = 0.0;
    double min_left = 999.0;
    double min_right = 999.0;
    double avg_left = 1.0;
    double avg_right = 1.0;

    if (scan && !scan->ranges.empty()) {
      double laser_tx = 0.0, laser_ty = 0.0, laser_yaw = 3.1415926535;
      try {
        auto tf_laser = tf_buffer_->lookupTransform(frame_base_, scan->header.frame_id, tf2::TimePointZero);
        laser_tx = tf_laser.transform.translation.x;
        laser_ty = tf_laser.transform.translation.y;
        const auto & rq = tf_laser.transform.rotation;
        const double siny = 2.0 * (rq.w * rq.z + rq.x * rq.y);
        const double cosy = 1.0 - 2.0 * (rq.y * rq.y + rq.z * rq.z);
        laser_yaw = std::atan2(siny, cosy);
      } catch (...) {}

      double sum_left = 0.0, sum_right = 0.0;
      int count_left = 0, count_right = 0;

      const int n = static_cast<int>(scan->ranges.size());
      for (int i = 0; i < n; ++i) {
        const float r = scan->ranges[i];
        if (std::isnan(r) || r < scan->range_min) continue;

        const double angle_laser = scan->angle_min + i * scan->angle_increment;
        const double angle_base = normalize_angle(angle_laser + laser_yaw);

        // Jika range inf atau melebihi max, berarti ruang sangat terbuka (diberi bobot lapang 4.0m)
        double d = 4.0;
        if (std::isfinite(r) && r <= scan->range_max) {
          const double px = laser_tx + r * std::cos(angle_base);
          const double py = laser_ty + r * std::sin(angle_base);
          d = std::hypot(px, py);
          if (d < 0.22) continue; // Abaikan pantulan rangka/sasis robot
        }

        const double clamped_d = std::min(d, 4.0);

        // Sektor sisi kiri robot (+15° s.d. +165°)
        if (angle_base > 0.26 && angle_base < 2.88) {
          sum_left += clamped_d;
          count_left++;
          if (d < min_left) min_left = d;
        }
        // Sektor sisi kanan robot (-165° s.d. -15°)
        else if (angle_base < -0.26 && angle_base > -2.88) {
          sum_right += clamped_d;
          count_right++;
          if (d < min_right) min_right = d;
        }
      }

      avg_left = (count_left > 0) ? (sum_left / count_left) : 1.0;
      avg_right = (count_right > 0) ? (sum_right / count_right) : 1.0;

      clearance_left = avg_left + 0.5 * std::min(min_left, 3.0);
      clearance_right = avg_right + 0.5 * std::min(min_right, 3.0);

      // Evaluasi penalti keras jika ada rintangan dekat (< 0.45m)
      if (min_left < 0.45) clearance_left -= 10.0;
      if (min_right < 0.45) clearance_right -= 10.0;

      if (clearance_right > clearance_left) {
        turn_dir = -1.0; // Putar kanan (CW)
      } else {
        turn_dir = 1.0;  // Putar kiri (CCW)
      }
    }

    RCLCPP_INFO(
      get_logger(),
      "\033[1;33m[HOMING 180 ROTATE]\033[0m Evaluasi Clearance Sisi: Kiri (avg=%.2fm, min=%.2fm, score=%.2f) vs Kanan (avg=%.2fm, min=%.2fm, score=%.2f)",
      avg_left, min_left, clearance_left, avg_right, min_right, clearance_right);
    RCLCPP_INFO(
      get_logger(),
      "\033[1;33m[HOMING 180 ROTATE START]\033[0m Memulai rotasi 180° ke arah %s (%s)...",
      (turn_dir > 0.0 ? "KIRI (Counter-Clockwise)" : "KANAN (Clockwise)"),
      (turn_dir > 0.0 ? "area kiri lebih kosong/lapang" : "area kanan lebih kosong/lapang"));

    const double start_yaw = get_robot_heading();
    const double target_yaw = normalize_angle(start_yaw + turn_dir * M_PI);
    const auto t_start = now();

    double prev_yaw = start_yaw;
    double accumulated_rotation = 0.0;
    const double target_rotation = M_PI; // 180 derajat
    const double rot_speed_limit = std::max(max_wz_, 0.50);

    geometry_msgs::msg::Twist twist;
    rclcpp::Rate rate(20);
    int loop_count = 0;

    while (rclcpp::ok()) {
      const double elapsed = (now() - t_start).seconds();
      if (elapsed > max_duration_sec) {
        RCLCPP_WARN(
          get_logger(),
          "\033[1;31m[HOMING 180 ROTATE TIMEOUT]\033[0m Waktu rotasi melebihi %.1f s. Menghentikan putaran in-place.",
          max_duration_sec);
        break;
      }

      // Safety check rintangan yang benar-benar menempel bodi luar robot (< 0.26 m)
      ClearanceSummary clear = get_clearance_summary();
      if (clear.min_any < 0.26) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 1000,
          "\033[1;31m[HOMING 180 ROTATE EMERGENCY STOP]\033[0m Objek sangat dekat dengan bodi (jarak: %.2f m)! Rotasi dihentikan darurat.",
          clear.min_any);
        break;
      }

      const double cur_yaw = get_robot_heading();
      const double dyaw = normalize_angle(cur_yaw - prev_yaw);
      prev_yaw = cur_yaw;
      accumulated_rotation += dyaw;

      const double rotated_abs = std::abs(accumulated_rotation);
      const double heading_err = normalize_angle(target_yaw - cur_yaw);

      // Selesai jika rotasi sudah mendekati 180 derajat atau heading error sudah kecil saat mendekati akhir
      if (rotated_abs >= (target_rotation - 0.10) ||
          (rotated_abs >= (target_rotation * 0.75) && std::abs(heading_err) <= 0.08))
      {
        RCLCPP_INFO(
          get_logger(),
          "\033[1;32m[HOMING 180 ROTATE SUCCEEDED]\033[0m Rotasi 180° berhasil! Terputar: %.1f°, Yaw akhir: %.1f°, Waktu: %.2f s.",
          accumulated_rotation * 180.0 / M_PI, cur_yaw * 180.0 / M_PI, elapsed);
        break;
      }

      const double remaining = std::max(0.0, target_rotation - rotated_abs);
      double speed = std::clamp(1.4 * remaining, 0.20, rot_speed_limit);
      double wz = turn_dir * speed;

      twist.linear.x = 0.0;
      twist.linear.y = 0.0;
      twist.angular.z = wz;
      cmd_vel_pub_->publish(twist);

      loop_count++;
      if (loop_count % 5 == 0) { // Print setiap ~250 ms
        RCLCPP_INFO(
          get_logger(),
          "[HOMING 180 ROTATE RUNNING] t=%.1fs | Terputar: %.1f° / 180.0° | Yaw: %.1f° -> Target: %.1f° | Sisa: %.1f° | Wz: %.2f rad/s",
          elapsed, rotated_abs * 180.0 / M_PI, cur_yaw * 180.0 / M_PI, target_yaw * 180.0 / M_PI,
          remaining * 180.0 / M_PI, wz);
      }

      rate.sleep();
    }

    // Stop total pergerakan robot
    geometry_msgs::msg::Twist stop_twist_end;
    cmd_vel_pub_->publish(stop_twist_end);
    std::this_thread::sleep_for(std::chrono::milliseconds(200));

    return true;
  }


  void handle_rotate_safe(
    const std::shared_ptr<Trigger::Request> /*req*/,
    std::shared_ptr<Trigger::Response> resp)
  {
    RCLCPP_INFO(get_logger(), "\033[1;36m[Rotate Safe]\033[0m Menerima perintah service rotasi aman...");
    if (is_following_) {
      auto dummy = std::make_shared<Trigger::Response>();
      handle_stop_follow(dummy);
    }

    double clearance = 0.0;
    double safe_yaw = find_safe_heading(clearance);
    bool ok = rotate_to_safe_area();

    char buf[128];
    std::snprintf(buf, sizeof(buf), "Rotasi aman selesai: heading %.1f deg, clearance %.2f m.",
                  safe_yaw * 180.0 / M_PI, clearance);
    resp->success = ok;
    resp->message = buf;
    RCLCPP_INFO(get_logger(), "[Rotate Safe] %s (success=%s)", resp->message.c_str(), resp->success ? "true" : "false");
  }

  // ===========================================================================
  // HELPER: Kirim goal Nav2 ke origin (atau recorded origin jika tersedia).
  // Mengisi out_promise & out_future untuk tracking status Nav2.
  // Mengembalikan true jika goal berhasil dikirim dan diterima Nav2.
  // ===========================================================================
  // ===========================================================================
  // HELPER: Mengirim goal NavigateToPose ke Nav2 (shared untuk origin & slot)
  // ===========================================================================
  bool send_pose_goal_to_nav2(
    double wx, double wy, double qz, double qw,
    std::shared_ptr<std::promise<rclcpp_action::ResultCode>> & out_promise,
    std::shared_future<rclcpp_action::ResultCode> & out_future,
    const char * label)
  {
    out_promise = std::make_shared<std::promise<rclcpp_action::ResultCode>>();
    out_future  = out_promise->get_future().share();

    NavigateToPose::Goal goal;
    goal.behavior_tree =
      "/opt/ros/jazzy/share/nav2_bt_navigator/behavior_trees/"
      "navigate_to_pose_w_replanning_and_recovery.xml";
    goal.pose.header.frame_id    = frame_map_;
    goal.pose.header.stamp       = now();
    goal.pose.pose.position.x    = wx;
    goal.pose.pose.position.y    = wy;
    goal.pose.pose.position.z    = 0.0;
    goal.pose.pose.orientation.x = 0.0;
    goal.pose.pose.orientation.y = 0.0;
    goal.pose.pose.orientation.z = qz;
    goal.pose.pose.orientation.w = qw;

    auto shared_promise = out_promise;  // capture by value untuk lambda
    const std::string label_str(label);

    auto send_opts = rclcpp_action::Client<NavigateToPose>::SendGoalOptions();
    send_opts.goal_response_callback =
      [this, label_str](const GoalHandle::SharedPtr & handle) {
        if (!handle) {
          RCLCPP_WARN(get_logger(), "[Homing] Nav2 menolak goal %s.", label_str.c_str());
        } else {
          homing_goal_handle_ = handle;
          RCLCPP_INFO(get_logger(), "[Homing] Nav2 menerima goal %s...", label_str.c_str());
        }
      };
    send_opts.result_callback =
      [shared_promise](const GoalHandle::WrappedResult & res) {
        shared_promise->set_value(res.code);
      };

    auto send_future = action_client_->async_send_goal(goal, send_opts);
    if (send_future.wait_for(std::chrono::seconds(4)) != std::future_status::ready ||
        !send_future.get())
    {
      RCLCPP_ERROR(get_logger(), "[Homing] Gagal mengirim goal Nav2 (%s).", label_str.c_str());
      nav_goal_active_ = false;
      return false;
    }
    nav_goal_active_ = true;
    return true;
  }

  bool send_homing_goal_to_nav2(
    std::shared_ptr<std::promise<rclcpp_action::ResultCode>> & out_promise,
    std::shared_future<rclcpp_action::ResultCode> & out_future)
  {
    return send_pose_goal_to_nav2(
      origin_recorded_ ? origin_x_ : 0.0,
      origin_recorded_ ? origin_y_ : 0.0,
      origin_recorded_ ? origin_qz_ : 0.0,
      origin_recorded_ ? origin_qw_ : 1.0,
      out_promise, out_future, "homing ke origin");
  }

  // ===========================================================================
  // HELPER: Batalkan goal Nav2 homing yang sedang berjalan (non-blocking).
  // ===========================================================================
  void cancel_homing_nav2_goal()
  {
    nav_goal_active_ = false;
    if (homing_goal_handle_) {
      action_client_->async_cancel_goal(homing_goal_handle_);
      homing_goal_handle_.reset();
      RCLCPP_INFO(get_logger(), "[Homing] Goal Nav2 dibatalkan sementara (antri aktif).");
    }
  }

  // ===========================================================================
  // HELPER: Bersihkan costmap Nav2 (global & local) dari jejak antrian lama
  // agar global planner langsung mendapatkan jalur terpendek dan terbersih
  // ===========================================================================
  void clear_costmaps()
  {
    if (clear_global_costmap_client_ && clear_global_costmap_client_->service_is_ready()) {
      auto req = std::make_shared<nav2_msgs::srv::ClearEntireCostmap::Request>();
      clear_global_costmap_client_->async_send_request(req);
      RCLCPP_INFO(get_logger(), "[Homing Queue] Global costmap dibersihkan untuk kalkulasi path baru.");
    }
    if (clear_local_costmap_client_ && clear_local_costmap_client_->service_is_ready()) {
      auto req = std::make_shared<nav2_msgs::srv::ClearEntireCostmap::Request>();
      clear_local_costmap_client_->async_send_request(req);
      RCLCPP_INFO(get_logger(), "[Homing Queue] Local costmap dibersihkan untuk kalkulasi path baru.");
    }
  }

  // ===========================================================================
  // CALLBACK: Kecepatan dari Nav2 (/nav_cmd_vel)
  // Meneruskan perintah Nav2 ke base driver (/cmd_vel) dengan kontrol orientasi hadap antrian
  // ===========================================================================
  void on_nav_cmd_vel(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    if (!msg) return;

    {
      std::lock_guard<std::mutex> lock(cmd_vel_mon_mutex_);
      monitored_cmd_vel_ = *msg;
    }

    if (is_following_) {
      return;
    }

    // Jika sedang homing aktif dan Nav2 aktif:
    if (is_homing_active_ && nav_goal_active_) {
      // Jika robot sedang melakukan sweep search in-place (kiri/kanan 20 deg):
      // tahan perintah Nav2 agar rotasi sweep pencarian antrian tidak di-override
      if (is_queue_search_active_) {
        return;
      }

      geometry_msgs::msg::Twist out = *msg;
      // Jika antrian terdeteksi tapi TERHALANG OBSTACLE (is_queue_facing_active_):
      // Sesuai permintaan: "saat sedang dalam fungsi antri, tetap utamakan avoidance obstacle dari nav2"
      // Teruskan translasi (linear.x, linear.y) dari Nav2 agar avoidance obstacle Nav2 berjalan penuh,
      // sambil mempertahankan orientasi haluan (angular.z) tertuju ke antrian!
      if (is_queue_facing_active_) {
        std::lock_guard<std::mutex> lock(queue_facing_mutex_);
        out.angular.z = queue_facing_wz_;
        cmd_vel_pub_->publish(out);
        return;
      }

      // Jika Nav2 sedang mengantar robot menuju koordinat slot antrian:
      // Teruskan penuh perintah Nav2 agar obstacle avoidance Nav2 berjalan tanpa di-stop oleh path blocker
      if (is_queue_nav_to_slot_.load()) {
        cmd_vel_pub_->publish(out);
        return;
      }

      // Jika jalur bersih dan sedang dalam mode antri manual atau sedang sweep search:
      // tahan perintah Nav2 agar tidak berbenturan
      if (is_homing_queuing_ || is_queue_search_active_.load()) {
        return;
      }

      // Passthrough normal untuk Nav2 homing (avoidance obstacle ditangani Nav2;
      // mode antri hanya dipicu oleh deteksi person back di handle_homming)
      cmd_vel_pub_->publish(out);
      return;
    }

    // Default passthrough untuk navigasi umum selain homing
    if (!is_homing_queuing_) {
      cmd_vel_pub_->publish(*msg);
    }
  }


  // ===========================================================================
  // HELPER: Cek apakah orang memotong/menghalangi lintasan path homing Nav2
  // Syarat:
  // 1. px_base > 0.30 m dan jarak orang d < homing_queue_max_detect_dist_ (< 3 meter)
  // 2. Jarak tegak lurus orang ke garis lintasan path Nav2 <= corridor_tolerance
  // ===========================================================================
  bool is_person_blocking_path(
    double px_base, double py_base,
    double corridor_tolerance,
    double & out_dist_to_path)
  {
    // Dapatkan transform posisi robot di frame map
    double rx = 0.0, ry = 0.0, ryaw = 0.0;
    bool has_tf = false;
    try {
      auto trans = tf_buffer_->lookupTransform(frame_map_, frame_base_, tf2::TimePointZero);
      rx = trans.transform.translation.x;
      ry = trans.transform.translation.y;
      const auto & rq = trans.transform.rotation;
      ryaw = std::atan2(
        2.0 * (rq.w * rq.z + rq.x * rq.y),
        1.0 - 2.0 * (rq.y * rq.y + rq.z * rq.z));
      has_tf = true;
    } catch (...) {}

    nav_msgs::msg::Path::SharedPtr plan;
    {
      std::lock_guard<std::mutex> lock(homing_plan_mutex_);
      plan = latest_homing_plan_;
    }

    // Jika path Nav2 tersedia dan TF valid: hitung jarak orang ke segmen path terdekat di depan robot
    if (plan && plan->poses.size() >= 2 && has_tf) {
      const double cos_yaw = std::cos(ryaw);
      const double sin_yaw = std::sin(ryaw);

      // Cari indeks waypoint path yang paling dekat dengan robot
      size_t start_idx = 0;
      double min_d_robot = 1e9;
      for (size_t i = 0; i < plan->poses.size(); ++i) {
        const double d = std::hypot(
          plan->poses[i].pose.position.x - rx,
          plan->poses[i].pose.position.y - ry);
        if (d < min_d_robot) {
          min_d_robot = d;
          start_idx = i;
        }
      }

      double min_dist_to_path = 1e9;
      double cum_dist = 0.0;
      bool found_segment = false;

      // Telusuri segmen path ke depan robot hingga akumulasi 3.5 meter
      for (size_t i = start_idx; i + 1 < plan->poses.size() && cum_dist < 3.5; ++i) {
        const auto & p1 = plan->poses[i].pose.position;
        const auto & p2 = plan->poses[i + 1].pose.position;

        const double seg_len = std::hypot(p2.x - p1.x, p2.y - p1.y);
        cum_dist += seg_len;

        // Transform koordinat titik path (p1, p2) dari map ke base_link
        const double x1_b =  (p1.x - rx) * cos_yaw + (p1.y - ry) * sin_yaw;
        const double y1_b = -(p1.x - rx) * sin_yaw + (p1.y - ry) * cos_yaw;
        const double x2_b =  (p2.x - rx) * cos_yaw + (p2.y - ry) * sin_yaw;
        const double y2_b = -(p2.x - rx) * sin_yaw + (p2.y - ry) * cos_yaw;

        // Abaikan segmen yang berada sepenuhnya di belakang robot
        if (x1_b < -0.30 && x2_b < -0.30) {
          continue;
        }

        // Hitung jarak tegak lurus dari posisi orang (px_base, py_base) ke segmen garis path
        const double dx = x2_b - x1_b;
        const double dy = y2_b - y1_b;
        const double l2 = dx * dx + dy * dy;
        double dist_seg = 0.0;
        if (l2 < 1e-6) {
          dist_seg = std::hypot(px_base - x1_b, py_base - y1_b);
        } else {
          const double t = std::clamp(((px_base - x1_b) * dx + (py_base - y1_b) * dy) / l2, 0.0, 1.0);
          const double proj_x = x1_b + t * dx;
          const double proj_y = y1_b + t * dy;
          dist_seg = std::hypot(px_base - proj_x, py_base - proj_y);
        }

        if (dist_seg < min_dist_to_path) {
          min_dist_to_path = dist_seg;
          found_segment = true;
        }
      }

      if (found_segment) {
        out_dist_to_path = min_dist_to_path;
        return (min_dist_to_path <= corridor_tolerance);
      }
    }

    // Fallback jika path belum dipublikasikan oleh Nav2:
    // Anggap lintasan adalah koridor lurus di depan robot (|py| <= corridor_tolerance)
    if (px_base > 0.30 && std::abs(py_base) <= corridor_tolerance) {
      out_dist_to_path = std::abs(py_base);
      return true;
    }
    return false;
  }

  // ===========================================================================
  // HANDLER: /homing service
  //
  // Alur kerja:
  //  1. Stop follow jika aktif
  //  2. Kirim goal Nav2 ke origin -> Nav2 mulai navigasi
  //  3. Loop monitoring 20 Hz:
  //       a. Cek Nav2 selesai         -> keluar
  //       b. Cek timeout global       -> keluar
  //       c. Deteksi orang di koridor depan (ZED + LiDAR):
  //            ADA ORANG:
  //              -> PAUSE Nav2 (cancel goal agar tidak override cmd_vel kita)
  //              -> jarak <= queue_distance  : STOP, tunggu orang jalan
  //              -> jarak >  queue_distance  : CRAWL, ikuti antrian pelan
  //              -> selalu koreksi angular untuk menghadap orang
  //            JALUR BERSIH (setelah antri):
  //              -> RESUME Nav2 (kirim ulang goal ke origin)
  // ===========================================================================
  void handle_homming(
    const std::shared_ptr<Trigger::Request> /*req*/,
    std::shared_ptr<Trigger::Response> resp)
  {
    RCLCPP_INFO(get_logger(), "[Homing] Service /homing dipanggil. Memulai navigasi pulang...");

    // 1. Hentikan person following jika sedang aktif
    if (is_following_) {
      auto dummy = std::make_shared<Trigger::Response>();
      handle_stop_follow(dummy);
    }

    // 2. Pastikan Nav2 action server tersedia
    if (!action_client_->wait_for_action_server(std::chrono::seconds(3))) {
      resp->success = false;
      resp->message = "Nav2 'navigate_to_pose' action server not available.";
      RCLCPP_ERROR(get_logger(), "%s", resp->message.c_str());
      return;
    }

    // 2b. Rotasi 180 derajat ke daerah yang lebih kosong dibanding satu sisinya sebelum memulai alur navigasi pulang
    RCLCPP_INFO(get_logger(), "\033[1;36m[Homing]\033[0m Memulai inisialisasi: rotasi 180° ke daerah yang lebih kosong...");
    rotate_180_towards_open_space(12.0);

    is_homing_active_  = true;
    is_homing_queuing_ = false;
    {
      std::lock_guard<std::mutex> lock(homing_plan_mutex_);
      latest_homing_plan_.reset();
    }

    // 3. Kirim goal pertama ke Nav2
    std::shared_ptr<std::promise<rclcpp_action::ResultCode>> nav_promise;
    std::shared_future<rclcpp_action::ResultCode> nav_future;

    if (!send_homing_goal_to_nav2(nav_promise, nav_future)) {
      is_homing_active_ = false;
      resp->success = false;
      resp->message = "Gagal mengirim goal awal homing ke Nav2.";
      return;
    }

    // -------------------------------------------------------------------------
    // State internal monitoring loop
    //   nav_goal_active  : true  = Nav2 sedang navigasi ke origin
    //                      false = Nav2 di-pause (robot sedang antri manual)
    //   is_homing_queuing_: true = robot sedang antri di belakang orang
    // -------------------------------------------------------------------------
    rclcpp::Rate   rate(20);       // 20 Hz
    const auto     t_start = now();
    bool           nav_finished    = false;
    nav_goal_active_ = true;
    is_queue_nav_to_slot_ = false;
    is_queue_facing_active_ = false;
    is_queue_search_active_ = false;
    rclcpp_action::ResultCode nav_result = rclcpp_action::ResultCode::UNKNOWN;
    rclcpp::Time   last_corridor_person_time{0, 0, RCL_ROS_TIME};
    double         last_queue_dist = 1e9;
    double         last_queue_x    = 0.0;
    double         last_queue_y    = 0.0;
    bool           queue_completed = false;
    bool           has_reached_queue_stop = false;
    bool           queue_engaged = false;
    bool           need_lock_closest_at_slot = false;
    int            locked_queue_id = -1;
    bool           has_locked_world = false;
    double         locked_queue_wx = 0.0;
    double         locked_queue_wy = 0.0;
    bool           has_locked_slot = false;
    double         locked_slot_wx = 0.0;
    double         locked_slot_wy = 0.0;
    double         locked_slot_yaw = 0.0;
    bool           has_queue_vector = false;
    double         queue_unit_wx = 0.0;
    double         queue_unit_wy = 0.0;
    double         queue_yaw_w = 0.0;
    rclcpp::Time   queue_wait_start_time{0, 0, RCL_ROS_TIME};

    // ── Variabel State Machine Pencarian Antrian (Search 20 deg kiri/kanan) ────
    enum class QueueSearchState {
      INACTIVE,
      SWEEP_LEFT,
      HOLD_LEFT,
      SWEEP_RIGHT,
      HOLD_RIGHT,
      RETURN_CENTER
    };

    QueueSearchState search_state = QueueSearchState::INACTIVE;
    double search_center_yaw = 0.0;
    rclcpp::Time search_hold_start_time{0, 0, RCL_ROS_TIME};
    rclcpp::Time last_search_time = now();
    bool has_started_following_path = false;
    const double kSearchIntervalSec = 5.0; // loop setiap 5 detik sekali

    // ── State Machine Escape / Anti-Stuck Avoidance Saat Antri ─────────────
    enum class QueueAvoidState {
      NORMAL,
      BACKING_UP,
      DIAGONAL_APPROACH
    };
    QueueAvoidState queue_avoid_state = QueueAvoidState::NORMAL;
    rclcpp::Time queue_avoid_state_start{0, 0, RCL_ROS_TIME};
    int queue_stuck_cycles = 0;
    bool queue_escape_prefer_left = true;
    bool is_queue_aligning_yaw = false;
    rclcpp::Time queue_nav_to_slot_start{0, 0, RCL_ROS_TIME};
    rclcpp::Time queue_slot_progress_time{0, 0, RCL_ROS_TIME};
    double queue_slot_best_dist = 1e9;
    rclcpp::Time queue_slot_align_start{0, 0, RCL_ROS_TIME};

    // Kecepatan gerak antri yang di-smoothing (filter transisi mulus & anti tabrak)
    double queue_cmd_vx_smooth = 0.0;
    double queue_cmd_vy_smooth = 0.0;
    double queue_cmd_wz_smooth = 0.0;

    // Baca ulang konfigurasi terkini dari ROS2 param / yaml saat homing dimulai
    get_parameter("homing_queue_enabled", homing_queue_enabled_);
    get_parameter("homing_queue_search_enabled", homing_queue_search_enabled_);
    get_parameter("homing_queue_search_angle_deg", homing_queue_search_angle_deg_);
    homing_queue_search_angle_deg_ = std::clamp(homing_queue_search_angle_deg_, 1.0, 180.0);
    get_parameter("homing_queue_search_speed", homing_queue_search_speed_);
    homing_queue_search_speed_ = std::clamp(homing_queue_search_speed_, 0.05, 2.0);
    get_parameter("homing_queue_start_delay", homing_queue_start_delay_);
    get_parameter("homing_queue_distance", homing_queue_distance_);
    get_parameter("homing_queue_resume_distance", homing_queue_resume_distance_);
    get_parameter("homing_queue_corridor", homing_queue_corridor_);
    get_parameter("homing_queue_max_detect_dist", homing_queue_max_detect_dist_);
    get_parameter("homing_queue_min_persons", homing_queue_min_persons_);
    get_parameter("homing_queue_inter_dist", homing_queue_inter_dist_);
    get_parameter("homing_queue_crawl_speed", homing_queue_crawl_speed_);
    get_parameter("homing_queue_wait_duration", homing_queue_wait_duration_);
    get_parameter("homing_queue_clear_hysteresis", homing_queue_clear_hysteresis_);
    get_parameter("homing_timeout", homing_timeout_);
    homing_queue_start_delay_ = std::max(0.0, homing_queue_start_delay_);

    RCLCPP_INFO(
      get_logger(),
      "[Homing] Loop monitoring aktif | queue_enabled=%s | search_enabled=%s | search_angle=%.1fdeg | search_speed=%.2frad/s | start_delay=%.1fs | "
      "stop_dist=%.2fm | resume_dist=%.2fm | corridor=%.2fm | max_detect=%.2fm | "
      "wait_dur=%.1fs | crawl=%.2fm/s",
      homing_queue_enabled_ ? "true" : "false",
      homing_queue_search_enabled_ ? "true" : "false",
      homing_queue_search_angle_deg_,
      homing_queue_search_speed_,
      homing_queue_start_delay_,
      homing_queue_distance_, homing_queue_resume_distance_,
      homing_queue_corridor_, homing_queue_max_detect_dist_,
      homing_queue_wait_duration_, homing_queue_crawl_speed_);

    while (rclcpp::ok() && is_homing_active_) {

      // ── A. Cek apakah Nav2 sudah selesai (hanya jika Nav2 aktif) ──────────
      if (nav_goal_active_ &&
          nav_future.wait_for(std::chrono::milliseconds(0)) == std::future_status::ready)
      {
        const auto res_code = nav_future.get();
        if (is_queue_nav_to_slot_.load()) {
          // Nav2 menuju koordinat slot antrian selesai/aborted -> pastikan yaw sesuai lalu masuk mode antri
          nav_goal_active_ = false;
          is_queue_nav_to_slot_ = false;
          locked_queue_id = -1;
          has_locked_world = false;
          need_lock_closest_at_slot = true;
          is_queue_aligning_yaw = true;
          queue_slot_align_start = now();
          last_corridor_person_time = now();
          geometry_msgs::msg::Twist stop_twist;
          cmd_vel_pub_->publish(stop_twist);
          RCLCPP_INFO(
            get_logger(),
            "\033[1;32m[Homing Queue Nav2]\033[0m Nav2 menuju koordinat slot selesai (code=%d). "
            "Menyelaraskan yaw ke arah antrian lalu masuk mode antri!",
            static_cast<int>(res_code));
        } else {
          nav_result   = res_code;
          nav_finished = true;
          break;
        }
      }

      // ── B. Cek timeout global ──────────────────────────────────────────────
      if ((now() - t_start).seconds() > homing_timeout_) {
        RCLCPP_WARN(
          get_logger(), "[Homing] Global timeout (%.1f s) tercapai.", homing_timeout_);
        break;
      }

      // ── B2. Fase awal fokus homing sebelum masuk search & antri ────────────
      const double homing_elapsed = (now() - t_start).seconds();
      if (!queue_engaged && homing_elapsed < homing_queue_start_delay_) {
        RCLCPP_INFO_THROTTLE(
          get_logger(), *get_clock(), 2000,
          "\033[1;34m[Homing]\033[0m Fase awal fokus homing (%.1fs / %.1fs) — search & antri menunggu.",
          homing_elapsed, homing_queue_start_delay_);
        rate.sleep();
        continue;
      }

      // ── C. Social Queue Check ──────────────────────────────────────────────
      if (!homing_queue_enabled_) {
        // Jika fungsi antri dimatikan via parameter:
        // Jika sebelumnya sedang antri, batalkan dan lanjutkan navigasi Nav2
        if (is_homing_queuing_ || queue_engaged) {
          is_homing_queuing_ = false;
          queue_engaged      = false;
          is_queue_aligning_yaw = false;
          has_queue_vector   = false;
          locked_queue_id    = -1;
          has_locked_world   = false;
          queue_completed    = true;
          is_queue_search_active_ = false;
          search_state = QueueSearchState::INACTIVE;
          send_homing_goal_to_nav2(nav_promise, nav_future);
          nav_goal_active_ = true;
        }
        rate.sleep();
        continue;
      }

      // Jika robot sudah selesai antri: hiraukan semua orang yang menghadap
      // belakang maupun berdekatan. Robot fokus penuh di path Nav2 sampai ke origin.
      if (queue_completed) {
        rate.sleep();
        continue;
      }

      // === C.1 Deteksi antrian di path homing (Opsi 4: Multi-Person Queue Chain) ==
      double closest_x    = 1e9;
      double closest_y    = 0.0;
      double closest_dist = 1e9;
      bool   person_in_corridor = false;
      bool   queue_has_back_facing = false;
      size_t detected_queue_size = 0;

      struct QueueCand {
        int id{-1};
        double px_b{0.0};
        double py_b{0.0};
        double cam_x{0.0};
        double cam_y{0.0};
        double dist{0.0};
        bool in_corridor{false};
        double dist_to_path{1e9};
        bool is_back{false};
        double bbox_x{0.0};
        double bbox_y{0.0};
        double bbox_w{0.0};
        double bbox_h{0.0};
        double bbox_cx{0.0};
        double bbox_cy{0.0};
      };
      std::vector<QueueCand> cands;

      // Ambil deteksi orang terkini dari kamera vision
      {
        std::lock_guard<std::mutex> lock(person_mutex_);
        if ((now() - latest_person_time_).seconds() < 1.0) {
          for (const auto & p : latest_persons_) {
            const double px_b = p.x;
            const double py_b = -p.y;
            const double d = std::hypot(px_b, py_b);

            // Syarat 1: Orang berada dalam jarak < max_detect dan di depan robot (px_b > 0.10 m)
            // Saat queue_engaged, gunakan homing_queue_resume_distance_ (mis. 2.0m) agar jika
            // orang menjauh melewati batas resume_distance, robot segera keluar dari antrian dan lanjut homing.
            const double max_detect = queue_engaged
              ? homing_queue_resume_distance_
              : std::max(2.50, homing_queue_max_detect_dist_);
            if (px_b <= 0.10 || d >= max_detect) {
              continue;
            }

            QueueCand qc;
            qc.id = p.id;
            qc.px_b = px_b;
            qc.py_b = py_b;
            qc.cam_x = p.x;
            qc.cam_y = p.y;
            qc.dist = d;
            qc.is_back = p.is_back;
            qc.bbox_x = p.bbox_x;
            qc.bbox_y = p.bbox_y;
            qc.bbox_w = p.bbox_w;
            qc.bbox_h = p.bbox_h;
            qc.bbox_cx = p.bbox_x + p.bbox_w * 0.5;
            qc.bbox_cy = p.bbox_y + p.bbox_h * 0.5;

            // Bebas path homing Nav2: orang antrian tidak dibatasi harus di koridor path
            qc.in_corridor = true;
            is_person_blocking_path(px_b, py_b, homing_queue_corridor_, qc.dist_to_path);

            // Cek apakah orang ini terkonfirmasi menghadap belakang via /vision/person_back
            {
              std::lock_guard<std::mutex> b_lock(person_back_mutex_);
              if (has_back_person_ && (now() - latest_back_time_).seconds() < 1.5) {
                if (std::hypot(p.x - latest_back_x_, p.y - latest_back_y_) < 0.85) {
                  qc.is_back = true;
                }
              }
            }

            cands.push_back(qc);
          }
        }
      }

      // ── DETEKSI / TRACKING ANTRIAN ────────────────────────────────────────
      // Aturan antrian (sesuai permintaan user):
      // 1. Inisiasi antrian: butuh >= 2 orang menghadap belakang (back) dalam jarak <= 2.5m.
      // 2. Saat menyesuaikan posisi (queue_engaged): ubah menjadi mode SINGLE BACK saja,
      //    sehingga robot fokus mensejajarkan posisi X dan Y dengan 1 orang terdekat di depannya
      //    tanpa terpengaruh jika orang kedua terhalang/teroklusi di kamera.

      if (queue_engaged) {
        // ── MODE PENYESUAIAN POSISI: TRUE SINGLE LOCK TRACKING ─────────────────
        double rx_w = 0.0, ry_w = 0.0, ryaw_w = 0.0;
        const bool has_pose_w = get_robot_pose_world(rx_w, ry_w, ryaw_w);

        // Referensi posisi terakhir target di frame base_link
        double ref_bx = last_queue_x;
        double ref_by = last_queue_y;
        if (has_locked_world && has_pose_w) {
          const double dx = locked_queue_wx - rx_w;
          const double dy = locked_queue_wy - ry_w;
          ref_bx =  dx * std::cos(ryaw_w) + dy * std::sin(ryaw_w);
          ref_by = -dx * std::sin(ryaw_w) + dy * std::cos(ryaw_w);
        }

        size_t best_back_idx = cands.size();
        if (!is_queue_nav_to_slot_.load() && need_lock_closest_at_slot) {
          // Tiba di koordinat antrian: prioritaskan /vision/person_back orang terdekat
          double pb_x = 0.0, pb_y = 0.0;
          bool has_pb = false;
          {
            std::lock_guard<std::mutex> b_lock(person_back_mutex_);
            if (has_back_person_ && (now() - latest_back_time_).seconds() < 1.5) {
              pb_x = latest_back_x_;
              pb_y = -latest_back_y_;
              const double pb_d = std::hypot(pb_x, pb_y);
              if (pb_x > 0.10 && pb_d < homing_queue_resume_distance_) {
                has_pb = true;
              }
            }
          }

          if (has_pb) {
            double best_pb_err = 0.85;
            for (size_t i = 0; i < cands.size(); ++i) {
              const double err = std::hypot(cands[i].px_b - pb_x, cands[i].py_b - pb_y);
              if (err < best_pb_err) {
                best_pb_err = err;
                best_back_idx = i;
              }
            }
            if (best_back_idx == cands.size()) {
              // Gunakan koordinat /vision/person_back langsung jika belum ada di cands
              closest_x = pb_x;
              closest_y = pb_y;
              closest_dist = std::hypot(pb_x, pb_y);
              person_in_corridor = true;
              need_lock_closest_at_slot = false;
              RCLCPP_INFO(
                get_logger(),
                "\033[1;32m[Homing Queue]\033[0m Mengunci person_back terdekat langsung: "
                "pos=(%.2f, %.2f), jarak=%.2fm.",
                closest_x, closest_y, closest_dist);
            }
          }

          if (best_back_idx == cands.size() && need_lock_closest_at_slot) {
            double best_back_dist = 1e9;
            for (size_t i = 0; i < cands.size(); ++i) {
              if (cands[i].is_back && cands[i].dist < best_back_dist) {
                best_back_dist = cands[i].dist;
                best_back_idx = i;
              }
            }
            if (best_back_idx == cands.size()) {
              double best_any_dist = 1e9;
              for (size_t i = 0; i < cands.size(); ++i) {
                if (cands[i].dist < best_any_dist) {
                  best_any_dist = cands[i].dist;
                  best_back_idx = i;
                }
              }
            }
          }
          if (best_back_idx < cands.size()) {
            need_lock_closest_at_slot = false;
            RCLCPP_INFO(
              get_logger(),
              "\033[1;32m[Homing Queue]\033[0m Mengunci person_back paling dekat di koordinat antrian: "
              "ID=%d, jarak=%.2fm, is_back=%s.",
              cands[best_back_idx].id, cands[best_back_idx].dist,
              cands[best_back_idx].is_back ? "true" : "false");
          }
        } else {
          // Prioritas 1: cocokkan ID yang sudah dikunci (harus tetap terdeteksi back dalam < resume_distance)
          if (locked_queue_id != -1) {
            for (size_t i = 0; i < cands.size(); ++i) {
              if (cands[i].id == locked_queue_id && cands[i].is_back) {
                best_back_idx = i;
                break;
              }
            }
          }

          // Prioritas 2: kandidat is_back terdekat dengan posisi target terkunci sebelumnya
          if (best_back_idx == cands.size()) {
            double best_ref_err = 0.90;
            for (size_t i = 0; i < cands.size(); ++i) {
              if (!cands[i].is_back) continue;
              const double err = std::hypot(cands[i].px_b - ref_bx, cands[i].py_b - ref_by);
              if (err < best_ref_err) {
                best_ref_err = err;
                best_back_idx = i;
              }
            }
          }
        }

        if (best_back_idx < cands.size()) {
          closest_dist = cands[best_back_idx].dist;
          closest_x = cands[best_back_idx].px_b;
          closest_y = cands[best_back_idx].py_b;
          if (cands[best_back_idx].id != -1 &&
              (locked_queue_id == -1 || std::hypot(closest_x - ref_bx, closest_y - ref_by) < 0.45))
          {
            locked_queue_id = cands[best_back_idx].id;
          }
          if (has_pose_w) {
            locked_queue_wx = rx_w + closest_x * std::cos(ryaw_w) - closest_y * std::sin(ryaw_w);
            locked_queue_wy = ry_w + closest_x * std::sin(ryaw_w) + closest_y * std::cos(ryaw_w);
            has_locked_world = true;

            // Perbarui vektor arah baris antrian secara halus jika kandidat orang back lain terlihat
            if (has_queue_vector) {
              for (size_t i = 0; i < cands.size(); ++i) {
                if (i == best_back_idx || !cands[i].is_back) continue;
                double cand_wx = rx_w + cands[i].px_b * std::cos(ryaw_w) - cands[i].py_b * std::sin(ryaw_w);
                double cand_wy = ry_w + cands[i].px_b * std::sin(ryaw_w) + cands[i].py_b * std::cos(ryaw_w);
                double q_dx = cand_wx - locked_queue_wx;
                double q_dy = cand_wy - locked_queue_wy;
                double q_len = std::hypot(q_dx, q_dy);
                if (q_len > 0.35 && q_len < 2.5) {
                  double u_x = q_dx / q_len;
                  double u_y = q_dy / q_len;
                  if ((u_x * queue_unit_wx + u_y * queue_unit_wy) > 0.5) {
                    queue_unit_wx = 0.85 * queue_unit_wx + 0.15 * u_x;
                    queue_unit_wy = 0.85 * queue_unit_wy + 0.15 * u_y;
                    const double norm = std::hypot(queue_unit_wx, queue_unit_wy);
                    if (norm > 1e-4) {
                      queue_unit_wx /= norm;
                      queue_unit_wy /= norm;
                      queue_yaw_w = std::atan2(queue_unit_wy, queue_unit_wx);
                    }
                    break;
                  }
                }
              }
            }
          }
          person_in_corridor = true;
          queue_has_back_facing = true;
          detected_queue_size = 1;

          RCLCPP_INFO_THROTTLE(
            get_logger(), *get_clock(), 1000,
            "\033[1;36m[Homing Queue]\033[0m Menyesuaikan posisi antrian (Single Lock ID=%d): "
            "Target orang antri di (%.2f, %.2f) jarak=%.2fm.",
            locked_queue_id, closest_x, closest_y, closest_dist);
        } else {
          person_in_corridor = false;
        }

      } else {
        // ── MODE INISIASI: DETEKSI >= 2 PERSON BACK DALAM JARAK <= 2.5M ───
        // Walau orang antri tidak berada pada path homing, tetap masuk ke fungsi antri
        // jika sudah melihat 2 back atau lebih dalam jarak <= 2.5 meter.
        std::vector<size_t> raw_back_indices;
        for (size_t i = 0; i < cands.size(); ++i) {
          if (cands[i].is_back) {
            raw_back_indices.push_back(i);
          }
        }

        // Cari cluster back yang saling berdekatan (jarak antar-orang <= homing_queue_inter_dist_)
        std::vector<size_t> back_indices;
        double best_cluster_min_dist = 1e9;
        for (size_t seed : raw_back_indices) {
          std::vector<size_t> cluster;
          double cluster_min_dist = 1e9;
          for (size_t cand : raw_back_indices) {
            const double d_pair = std::hypot(
              cands[cand].px_b - cands[seed].px_b,
              cands[cand].py_b - cands[seed].py_b);
            if (d_pair <= homing_queue_inter_dist_) {
              cluster.push_back(cand);
              if (cands[cand].dist < cluster_min_dist) {
                cluster_min_dist = cands[cand].dist;
              }
            }
          }
          if (cluster.size() >= static_cast<size_t>(homing_queue_min_persons_) &&
              cluster_min_dist < best_cluster_min_dist)
          {
            best_cluster_min_dist = cluster_min_dist;
            back_indices = std::move(cluster);
          }
        }

        // Fallback: Jika terlihat >= 2 back dalam jarak <= 2.5m, tetap masuk ke fungsi antri
        // walau jarak antar-orang melebihi toleransi cluster (permintaan user: asal melihat 2 back atau lebih)
        if (back_indices.size() < static_cast<size_t>(homing_queue_min_persons_) &&
            raw_back_indices.size() >= static_cast<size_t>(homing_queue_min_persons_))
        {
          back_indices = raw_back_indices;
          RCLCPP_INFO_THROTTLE(
            get_logger(), *get_clock(), 1000,
            "\033[1;33m[Homing Queue]\033[0m Terdeteksi %zu orang back dalam jarak <= 2.5m! "
            "Langsung masuk fungsi antri (fallback multi-back).",
            raw_back_indices.size());
        }

        if (back_indices.size() >= static_cast<size_t>(homing_queue_min_persons_)) {
          // Terdeteksi >= 2 orang facing back unik!
          double rx_w = 0.0, ry_w = 0.0, ryaw_w = 0.0;
          const bool has_pose_w = get_robot_pose_world(rx_w, ry_w, ryaw_w);

          // Cari orang paling belakang (terdekat ke robot) dan orang di depannya (terjauh dari robot)
          size_t best_back_idx = back_indices[0];
          size_t best_front_idx = back_indices[0];
          double min_dist_to_robot = 1e9;
          double max_dist_to_robot = -1.0;

          for (size_t idx : back_indices) {
            if (cands[idx].dist < min_dist_to_robot) {
              min_dist_to_robot = cands[idx].dist;
              best_back_idx = idx; // Orang paling belakang antrian (terdekat ke robot)
            }
            if (cands[idx].dist > max_dist_to_robot) {
              max_dist_to_robot = cands[idx].dist;
              best_front_idx = idx; // Orang paling depan antrian (terjauh dari robot)
            }
          }

          // Hitung koordinat baris antrian selaras sumbu X/Y dari 2 orang back (frame map)
          if (best_back_idx != best_front_idx && has_pose_w) {
            double f_wx = rx_w + cands[best_front_idx].px_b * std::cos(ryaw_w) - cands[best_front_idx].py_b * std::sin(ryaw_w);
            double f_wy = ry_w + cands[best_front_idx].px_b * std::sin(ryaw_w) + cands[best_front_idx].py_b * std::cos(ryaw_w);
            double b_wx = rx_w + cands[best_back_idx].px_b * std::cos(ryaw_w) - cands[best_back_idx].py_b * std::sin(ryaw_w);
            double b_wy = ry_w + cands[best_back_idx].px_b * std::sin(ryaw_w) + cands[best_back_idx].py_b * std::cos(ryaw_w);

            const double abs_dx = std::abs(f_wx - b_wx);
            const double abs_dy = std::abs(f_wy - b_wy);

            if (abs_dy <= abs_dx) {
              // Selaras di sumbu Y -> antrian memanjang sepanjang sumbu X
              const double dir_x = (f_wx >= b_wx) ? 1.0 : -1.0;
              queue_unit_wx = dir_x;
              queue_unit_wy = 0.0;
              locked_slot_wx = b_wx - dir_x * homing_queue_distance_;
              locked_slot_wy = 0.5 * (b_wy + f_wy);
            } else {
              // Selaras di sumbu X -> antrian memanjang sepanjang sumbu Y
              const double dir_y = (f_wy >= b_wy) ? 1.0 : -1.0;
              queue_unit_wx = 0.0;
              queue_unit_wy = dir_y;
              locked_slot_wx = 0.5 * (b_wx + f_wx);
              locked_slot_wy = b_wy - dir_y * homing_queue_distance_;
            }
            has_locked_slot = true;
            queue_yaw_w = std::atan2(queue_unit_wy, queue_unit_wx);
            has_queue_vector = true;

            RCLCPP_INFO(
              get_logger(),
              "\033[1;32m[Homing Queue Axis-Aligned]\033[0m Selaras sumbu %s | P1=(%.2f, %.2f), P2=(%.2f, %.2f) -> "
              "Slot antrian dikunci di (%.2f, %.2f), arah=%.1f°.",
              (abs_dy <= abs_dx) ? "Y (baris sepanjang X)" : "X (baris sepanjang Y)",
              b_wx, b_wy, f_wx, f_wy,
              locked_slot_wx, locked_slot_wy, queue_yaw_w * 180.0 / M_PI);
          }

          if (!has_queue_vector && has_pose_w) {
            double b_wx = rx_w + cands[best_back_idx].px_b * std::cos(ryaw_w) - cands[best_back_idx].py_b * std::sin(ryaw_w);
            double b_wy = ry_w + cands[best_back_idx].px_b * std::sin(ryaw_w) + cands[best_back_idx].py_b * std::cos(ryaw_w);
            queue_yaw_w = std::atan2(b_wy - ry_w, b_wx - rx_w);
            queue_unit_wx = std::cos(queue_yaw_w);
            queue_unit_wy = std::sin(queue_yaw_w);
            locked_slot_wx = b_wx - queue_unit_wx * homing_queue_distance_;
            locked_slot_wy = b_wy - queue_unit_wy * homing_queue_distance_;
            has_locked_slot = true;
            has_queue_vector = true;
          }

          closest_dist = cands[best_back_idx].dist;
          closest_x = cands[best_back_idx].px_b;
          closest_y = cands[best_back_idx].py_b;
          person_in_corridor = true;
          queue_has_back_facing = true;
          detected_queue_size = back_indices.size();
          queue_engaged = true; // Kunci antrian!
          locked_queue_id = cands[best_back_idx].id;
          has_locked_world = false;

          if (has_pose_w) {
            locked_queue_wx = rx_w + closest_x * std::cos(ryaw_w) - closest_y * std::sin(ryaw_w);
            locked_queue_wy = ry_w + closest_x * std::sin(ryaw_w) + closest_y * std::cos(ryaw_w);
            has_locked_world = true;
          }

          // 1. Jika saat search sedang aktif, langsung stop search seketika dan hentikan putaran robot
          if (search_state != QueueSearchState::INACTIVE || is_queue_search_active_.load()) {
            search_state = QueueSearchState::INACTIVE;
            is_queue_search_active_ = false;
            queue_cmd_vx_smooth = 0.0;
            queue_cmd_vy_smooth = 0.0;
            queue_cmd_wz_smooth = 0.0;
            geometry_msgs::msg::Twist stop_twist;
            cmd_vel_pub_->publish(stop_twist);
            RCLCPP_INFO(
              get_logger(),
              "\033[1;32m[Homing Queue Search]\033[0m ANTRIAN DITEMUKAN SAAT SEARCH (terdeteksi %zu orang facing back)! "
              "Search langsung dihentikan seketika.",
              detected_queue_size);
          }

          // 2. Kirim goal Nav2 menuju koordinat baris antrian yang sudah dikunci (pakai avoidance Nav2)
          if (nav_goal_active_) {
            cancel_homing_nav2_goal();
          }
          if (has_locked_slot && has_locked_world) {
            const double face_yaw = std::atan2(locked_queue_wy - locked_slot_wy, locked_queue_wx - locked_slot_wx);
            locked_slot_yaw = face_yaw;
            const double qz = std::sin(face_yaw * 0.5);
            const double qw = std::cos(face_yaw * 0.5);
            if (send_pose_goal_to_nav2(locked_slot_wx, locked_slot_wy, qz, qw, nav_promise, nav_future, "slot antrian")) {
              is_queue_nav_to_slot_ = true;
              is_homing_queuing_ = false;
              need_lock_closest_at_slot = true;
              queue_nav_to_slot_start = now();
              queue_slot_progress_time = now();
              queue_slot_best_dist = 1e9;
              RCLCPP_INFO(
                get_logger(),
                "\033[1;32m[Homing Queue Nav2]\033[0m Mengirim Nav2 menuju koordinat slot antrian (%.2f, %.2f) "
                "menghadap orang terdekat di (%.2f, %.2f)!",
                locked_slot_wx, locked_slot_wy, locked_queue_wx, locked_queue_wy);
            } else {
              is_queue_nav_to_slot_ = false;
              is_homing_queuing_ = true;
            }
          } else {
            is_queue_nav_to_slot_ = false;
            is_homing_queuing_ = true;
          }
        }
      }

      // ── LOGIKA PENCARIAN ANTRIAN (SEARCH SWEEP KIRI/KANAN +-20 DEG DI TEMPAT) ───────────
      // Dikontrol oleh parameter: homing_queue_search_enabled (true = search sweep aktif, false = mati)
      if (homing_queue_search_enabled_) {
        // 1. Jika antrian sudah terkonfirmasi saat sedang search: langsung batalkan search!
        if (queue_engaged && search_state != QueueSearchState::INACTIVE) {
          search_state = QueueSearchState::INACTIVE;
          is_queue_search_active_ = false;
          geometry_msgs::msg::Twist stop_twist;
          cmd_vel_pub_->publish(stop_twist);
          RCLCPP_INFO(
            get_logger(),
            "\033[1;32m[Homing Queue Search]\033[0m ANTRIAN DITEMUKAN SAAT SEARCH! Search dihentikan langsung & masuk fungsi antri.");
        }

        // 2. Deteksi kapan robot sudah selesai menyelaraskan theta pada path & mulai melaju di path
        if (!has_started_following_path && nav_goal_active_ && !queue_engaged && !is_homing_queuing_) {
          double cur_vx = 0.0;
          {
            std::lock_guard<std::mutex> lock(cmd_vel_mon_mutex_);
            cur_vx = monitored_cmd_vel_.linear.x;
          }
          if (cur_vx > 0.02 || (now() - t_start).seconds() > 3.0) {
            has_started_following_path = true;
            last_search_time = now();
            RCLCPP_INFO(
              get_logger(),
              "\033[1;35m[Homing Queue Search]\033[0m Robot mulai melaju pada path. Timer search aktif (interval 5.0s).");
          }
        }

        // 3. Picu pencarian setiap 5 detik sekali jika antrian belum ditemukan
        if (has_started_following_path && !queue_engaged && !queue_completed && !is_homing_queuing_ && nav_goal_active_) {
          if (search_state == QueueSearchState::INACTIVE && (now() - last_search_time).seconds() >= kSearchIntervalSec) {
            search_state = QueueSearchState::SWEEP_LEFT;
            is_queue_search_active_ = true;
            search_center_yaw = get_robot_heading();
            RCLCPP_INFO(
              get_logger(),
              "\033[1;35m[Homing Queue Search]\033[0m Interval 5s tercapai! Memulai sweep search antrian (~%.1f deg kiri & kanan di tempat)...",
              homing_queue_search_angle_deg_);
          }
        }

        // 4. Eksekusi gerakan sweep pencarian jika search aktif
        if (search_state != QueueSearchState::INACTIVE) {
          const double cur_yaw = get_robot_heading();
          const double search_sweep_angle = homing_queue_search_angle_deg_ * M_PI / 180.0;
          const double max_search_wz = homing_queue_search_speed_;
          const double min_search_wz = std::min(0.12, max_search_wz);
          auto compute_search_wz = [max_search_wz, min_search_wz](double err) {
            double wz = std::clamp(1.20 * err, -max_search_wz, max_search_wz);
            if (std::abs(wz) < min_search_wz) {
              wz = (err > 0.0) ? min_search_wz : -min_search_wz;
            }
            return wz;
          };
          geometry_msgs::msg::Twist search_twist;

          if (search_state == QueueSearchState::SWEEP_LEFT) {
            const double target_left = normalize_angle(search_center_yaw + search_sweep_angle);
            const double err = normalize_angle(target_left - cur_yaw);
            if (std::abs(err) <= 0.05) {
              search_state = QueueSearchState::HOLD_LEFT;
              search_hold_start_time = now();
              cmd_vel_pub_->publish(search_twist); // stop sejenak
            } else {
              search_twist.angular.z = compute_search_wz(err);
              cmd_vel_pub_->publish(search_twist);
            }
            rate.sleep();
            continue;

          } else if (search_state == QueueSearchState::HOLD_LEFT) {
            cmd_vel_pub_->publish(search_twist); // diam sejenak untuk frame kamera
            if ((now() - search_hold_start_time).seconds() >= 0.25) {
              search_state = QueueSearchState::SWEEP_RIGHT;
            }
            rate.sleep();
            continue;

          } else if (search_state == QueueSearchState::SWEEP_RIGHT) {
            const double target_right = normalize_angle(search_center_yaw - search_sweep_angle);
            const double err = normalize_angle(target_right - cur_yaw);
            if (std::abs(err) <= 0.05) {
              search_state = QueueSearchState::HOLD_RIGHT;
              search_hold_start_time = now();
              cmd_vel_pub_->publish(search_twist); // stop sejenak
            } else {
              search_twist.angular.z = compute_search_wz(err);
              cmd_vel_pub_->publish(search_twist);
            }
            rate.sleep();
            continue;

          } else if (search_state == QueueSearchState::HOLD_RIGHT) {
            cmd_vel_pub_->publish(search_twist); // diam sejenak
            if ((now() - search_hold_start_time).seconds() >= 0.25) {
              search_state = QueueSearchState::RETURN_CENTER;
            }
            rate.sleep();
            continue;

          } else if (search_state == QueueSearchState::RETURN_CENTER) {
            const double err = normalize_angle(search_center_yaw - cur_yaw);
            if (std::abs(err) <= 0.06) {
              cmd_vel_pub_->publish(search_twist); // stop
              search_state = QueueSearchState::INACTIVE;
              is_queue_search_active_ = false;
              last_search_time = now();
              RCLCPP_INFO(
                get_logger(),
                "\033[1;35m[Homing Queue Search]\033[0m Sweep search selesai (belum ada antrian). Melanjutkan path Nav2.");
            } else {
              search_twist.angular.z = compute_search_wz(err);
              cmd_vel_pub_->publish(search_twist);
            }
            rate.sleep();
            continue;
          }
        }
      } else {
        // Jika parameter homing_queue_search_enabled bernilai false:
        // Pastikan gerakan sweep tidak pernah aktif
        if (search_state != QueueSearchState::INACTIVE) {
          search_state = QueueSearchState::INACTIVE;
          is_queue_search_active_ = false;
        }
      }

      // Jika Nav2 sedang mengantar robot ke koordinat slot antrian:
      // Biarkan Nav2 (dan obstacle avoidance-nya) berjalan hingga tiba di slot
      if (is_queue_nav_to_slot_.load() && nav_goal_active_) {
        last_corridor_person_time = now();
        if (person_in_corridor) {
          last_queue_dist = closest_dist;
          last_queue_x    = closest_x;
          last_queue_y    = closest_y;
        }
        double rx_w = 0.0, ry_w = 0.0, ryaw_w = 0.0;
        if (has_locked_slot && get_robot_pose_world(rx_w, ry_w, ryaw_w)) {
          const double d_slot = std::hypot(locked_slot_wx - rx_w, locked_slot_wy - ry_w);
          const double slot_yaw_err = std::abs(normalize_angle(locked_slot_yaw - ryaw_w));

          if (d_slot < queue_slot_best_dist - 0.05) {
            queue_slot_best_dist = d_slot;
            queue_slot_progress_time = now();
          }

          // Cek apakah Nav2 masih aktif menggerakkan robot (agar tidak dianggap stuck saat sedang memutar/berjalan)
          double nav_vx = 0.0, nav_vy = 0.0, nav_wz = 0.0;
          {
            std::lock_guard<std::mutex> lock(cmd_vel_mon_mutex_);
            nav_vx = monitored_cmd_vel_.linear.x;
            nav_vy = monitored_cmd_vel_.linear.y;
            nav_wz = monitored_cmd_vel_.angular.z;
          }
          if (std::abs(nav_vx) > 0.03 || std::abs(nav_vy) > 0.03 || std::abs(nav_wz) > 0.08) {
            queue_slot_progress_time = now();
          }

          // Cek jarak rintangan depan via LiDAR untuk mendeteksi slot terhalang / mepet
          double min_front_slot_x = 999.0;
          if (enable_avoidance_) {
            sensor_msgs::msg::LaserScan::SharedPtr scan;
            {
              std::lock_guard<std::mutex> lock(scan_mutex_);
              scan = latest_scan_;
            }
            if (scan && !scan->ranges.empty()) {
              double laser_tx = 0.0, laser_ty = 0.0, laser_yaw = M_PI;
              try {
                auto tf_laser = tf_buffer_->lookupTransform(
                  frame_base_, scan->header.frame_id, tf2::TimePointZero);
                laser_tx = tf_laser.transform.translation.x;
                laser_ty = tf_laser.transform.translation.y;
                const auto & rq = tf_laser.transform.rotation;
                laser_yaw = std::atan2(2.0 * (rq.w * rq.z + rq.x * rq.y),
                                       1.0 - 2.0 * (rq.y * rq.y + rq.z * rq.z));
              } catch (const tf2::TransformException &) {
                laser_yaw = M_PI;
              }
              const int n_scan = static_cast<int>(scan->ranges.size());
              for (int i = 0; i < n_scan; ++i) {
                const float r = scan->ranges[i];
                if (!std::isfinite(r) || r < scan->range_min || r > scan->range_max) continue;
                const double angle_base = std::atan2(
                  std::sin(scan->angle_min + i * scan->angle_increment + laser_yaw),
                  std::cos(scan->angle_min + i * scan->angle_increment + laser_yaw));
                const double ox = laser_tx + r * std::cos(angle_base);
                const double oy = laser_ty + r * std::sin(angle_base);
                if (std::hypot(ox, oy) < footprint_radius_) continue;
                if (ox > footprint_radius_ && std::abs(oy) < corridor_width_ && ox < min_front_slot_x) {
                  min_front_slot_x = ox;
                }
              }
            }
          }

          const double no_progress_sec = (now() - queue_slot_progress_time).seconds();
          const double nav_slot_elapsed = (now() - queue_nav_to_slot_start).seconds();
          const bool slot_blocked_or_stuck =
            (nav_slot_elapsed >= 3.0 && d_slot <= 0.65 && no_progress_sec >= 2.5) ||
            (nav_slot_elapsed >= 3.0 && min_front_slot_x <= (min_stop_x_ + 0.05) && no_progress_sec >= 2.5) ||
            (nav_slot_elapsed >= 15.0);

          RCLCPP_INFO_THROTTLE(
            get_logger(), *get_clock(), 1000,
            "\033[1;36m[Homing Queue Nav2]\033[0m Menuju koordinat slot antrian (%.2f, %.2f) | sisa jarak=%.2fm | yaw_err=%.1f° | front=%.2fm",
            locked_slot_wx, locked_slot_wy, d_slot, slot_yaw_err * 180.0 / M_PI, min_front_slot_x);

          if (d_slot <= 0.10 && slot_yaw_err <= 0.15) {
            cancel_homing_nav2_goal();
            nav_goal_active_ = false;
            is_queue_nav_to_slot_ = false;
            is_homing_queuing_ = true;
            locked_queue_id = -1;
            has_locked_world = false;
            need_lock_closest_at_slot = true;
            last_corridor_person_time = now();
            geometry_msgs::msg::Twist stop_twist;
            cmd_vel_pub_->publish(stop_twist);
            RCLCPP_INFO(
              get_logger(),
              "\033[1;32m[Homing Queue Nav2]\033[0m Tiba di koordinat slot antrian (sisa=%.2fm). "
              "Masuk mode antri & mengunci orang terdekat!",
              d_slot);
          } else if (slot_blocked_or_stuck) {
            cancel_homing_nav2_goal();
            nav_goal_active_ = false;
            is_queue_nav_to_slot_ = false;
            locked_queue_id = -1;
            has_locked_world = false;
            need_lock_closest_at_slot = true;
            is_queue_aligning_yaw = true;
            queue_slot_align_start = now();
            last_corridor_person_time = now();
            geometry_msgs::msg::Twist stop_twist;
            cmd_vel_pub_->publish(stop_twist);
            RCLCPP_WARN(
              get_logger(),
              "\033[1;33m[Homing Queue Nav2]\033[0m Koordinat slot terhalang/mepet (sisa=%.2fm, front=%.2fm, stagnan=%.1fs). "
              "Hentikan Nav2, sesuaikan yaw ke arah antrian lalu lanjut antri!",
              d_slot, min_front_slot_x, no_progress_sec);
          }
        }
        rate.sleep();
        continue;
      }

      // ── FASE PENYESUAIAN YAW DI TEMPAT SEBELUM MASUK MODE ANTRI ────────────
      if (is_queue_aligning_yaw) {
        double rx_w = 0.0, ry_w = 0.0, ryaw_w = 0.0;
        double yaw_err = 0.0;
        bool has_pose_w = get_robot_pose_world(rx_w, ry_w, ryaw_w);
        if (has_pose_w) {
          yaw_err = normalize_angle(locked_slot_yaw - ryaw_w);
        }
        const double align_elapsed = (now() - queue_slot_align_start).seconds();
        if (!has_pose_w || std::abs(yaw_err) <= 0.15 || align_elapsed >= 4.0) {
          is_queue_aligning_yaw = false;
          is_homing_queuing_ = true;
          last_corridor_person_time = now();
          geometry_msgs::msg::Twist stop_twist;
          cmd_vel_pub_->publish(stop_twist);
          RCLCPP_INFO(
            get_logger(),
            "\033[1;32m[Homing Queue Align]\033[0m Penyesuaian yaw selesai (err=%.1f°, t=%.1fs). "
            "Lanjut mode antri & mengunci orang terdekat!",
            yaw_err * 180.0 / M_PI, align_elapsed);
        } else {
          geometry_msgs::msg::Twist align_twist;
          double wz = std::clamp(1.30 * yaw_err, -max_wz_, max_wz_);
          if (std::abs(wz) < 0.12) {
            wz = (yaw_err > 0.0) ? 0.12 : -0.12;
          }
          align_twist.angular.z = wz;
          cmd_vel_pub_->publish(align_twist);
          last_corridor_person_time = now();
          rate.sleep();
          continue;
        }
      }

      // Update timestamp dan posisi terakhir jika orang terdeteksi menghalangi path
      if (person_in_corridor) {
        last_corridor_person_time = now();
        last_queue_dist = closest_dist;
        last_queue_x    = closest_x;
        last_queue_y    = closest_y;
      }

      double target_dist = person_in_corridor ? closest_dist : last_queue_dist;
      double target_x    = person_in_corridor ? closest_x    : last_queue_x;
      double target_y    = person_in_corridor ? closest_y    : last_queue_y;
      if (!person_in_corridor && queue_engaged && has_locked_world) {
        double rx_w = 0.0, ry_w = 0.0, ryaw_w = 0.0;
        if (get_robot_pose_world(rx_w, ry_w, ryaw_w)) {
          const double dx_w = locked_queue_wx - rx_w;
          const double dy_w = locked_queue_wy - ry_w;
          target_x    =  dx_w * std::cos(ryaw_w) + dy_w * std::sin(ryaw_w);
          target_y    = -dx_w * std::sin(ryaw_w) + dy_w * std::cos(ryaw_w);
          target_dist = std::hypot(target_x, target_y);
        }
      }

      // Hysteresis: tetap antri jika orang baru saja terdeteksi (< homing_queue_clear_hysteresis_ detik)
      // Beri waktu ekstra jika robot masih memutar badan menghadap ke koordinat orang yang di-lock
      const double yaw_to_locked_abs = std::abs(std::atan2(target_y, target_x));
      const double effective_clear_timeout = (queue_engaged && has_locked_world && yaw_to_locked_abs > 0.35)
        ? (homing_queue_clear_hysteresis_ + 4.0)
        : homing_queue_clear_hysteresis_;

      const bool recent_person =
        person_in_corridor ||
        (is_homing_queuing_ && (now() - last_corridor_person_time).seconds() < effective_clear_timeout);

      // === C.2 Keputusan: antri atau lanjutkan navigasi ======================
      if (recent_person && target_dist < 1e8) {
        // ── LANGSUNG MASUK KE FUNGSI ANTRI (Pause Nav2 seketika) ──────────────
        // Sesuai permintaan user: saat mendeteksi multi back, langsung masuk ke fungsi antri
        is_queue_facing_active_ = false;
        if (nav_goal_active_) {
          cancel_homing_nav2_goal();
          nav_goal_active_   = false;
          is_homing_queuing_ = true;

          // Hentikan robot seketika dari navigasi Nav2
          geometry_msgs::msg::Twist stop_twist;
          cmd_vel_pub_->publish(stop_twist);

          RCLCPP_INFO(
            get_logger(),
            "\033[1;32m[Homing Queue]\033[0m LANGSUNG MASUK KE FUNGSI ANTRI: Nav2 di-pause! "
            "Robot masuk/mengikuti antrian (%zu orang%s): target di (%.2f, %.2f) jarak=%.2fm.",
            detected_queue_size,
            queue_has_back_facing ? " [ORANG MENGHADAP BELAKANG]" : "",
            target_x, target_y, target_dist);
        } else {
          is_homing_queuing_ = true;
        }

        // =====================================================================
        // MODE ANTRI SETELAH TIBA DI KOORDINAT SLOT (via Nav2):
        // Fokus menyesuaikan arah hadap (wz) ke punggung orang terdekat yang di-lock.
        // Hanya maju pelan (vx) jika orang di depan bergerak maju menjauh.
        // =====================================================================
        const double yaw_err = std::atan2(target_y, target_x);
        const double dist_err = target_dist - homing_queue_distance_;

        double cmd_vx = 0.0;
        double cmd_vy = 0.0;
        double cmd_wz = 0.0;
        std::string queue_motion_status = "HOMING_QUEUING_STANDBY";

        if (std::abs(yaw_err) > 0.05) {
          cmd_wz = std::clamp(1.30 * yaw_err, -max_wz_, max_wz_);
          if (std::abs(cmd_wz) < 0.10) {
            cmd_wz = (yaw_err > 0.0) ? 0.10 : -0.10;
          }
        }
        if (person_in_corridor && dist_err > 0.10 && std::abs(yaw_err) < 0.55) {
          cmd_vx = std::clamp(0.40 * dist_err, homing_queue_crawl_speed_, 0.22);
          cmd_vx *= std::max(0.25, std::cos(yaw_err));
          queue_motion_status = "HOMING_QUEUING_FOLLOWING_FORWARD";
        } else {
          cmd_vx = 0.0;
          has_reached_queue_stop = true;
          queue_motion_status = (std::abs(yaw_err) > 0.05)
            ? "HOMING_QUEUING_FACING_LOCKED_PERSON"
            : "HOMING_QUEUING_IN_SLOT_STANDBY";
        }

        RCLCPP_INFO_THROTTLE(
          get_logger(), *get_clock(), 800,
          "\033[1;36m[Homing Queue Standby]\033[0m dist=%.2fm (err=%+.2fm) | yaw_err=%+.1f° | "
          "cmd: vx=%+.2f, wz=%+.2f | %s",
          target_dist, dist_err, yaw_err * 180.0 / M_PI,
          cmd_vx, cmd_wz, queue_motion_status.c_str());

        double target_vx = cmd_vx;
        double target_vy = cmd_vy;
        double target_wz = cmd_wz;
        bool queue_obstacle_detected = false;

        if (enable_avoidance_) {
          sensor_msgs::msg::LaserScan::SharedPtr scan;
          {
            std::lock_guard<std::mutex> lock(scan_mutex_);
            scan = latest_scan_;
          }

          if (scan && !scan->ranges.empty()) {
            double laser_tx = 0.0;
            double laser_ty = 0.0;
            double laser_yaw = 3.1415926535;
            try {
              auto tf_laser = tf_buffer_->lookupTransform(
                frame_base_, scan->header.frame_id, tf2::TimePointZero);
              laser_tx = tf_laser.transform.translation.x;
              laser_ty = tf_laser.transform.translation.y;
              const auto & rq = tf_laser.transform.rotation;
              const double siny = 2.0 * (rq.w * rq.z + rq.x * rq.y);
              const double cosy = 1.0 - 2.0 * (rq.y * rq.y + rq.z * rq.z);
              laser_yaw = std::atan2(siny, cosy);
            } catch (const tf2::TransformException &) {
              laser_yaw = 3.1415926535;
            }

            double rep_y = 0.0;
            double min_front_x = 999.0;
            double left_clearance = 0.0;
            double right_clearance = 0.0;
            int left_count = 0;
            int right_count = 0;
            double min_flank_left = 999.0;
            double min_flank_right = 999.0;
            double min_rear_dist = 999.0;

            const int num_readings = static_cast<int>(scan->ranges.size());
            for (int i = 0; i < num_readings; ++i) {
              const float r = scan->ranges[i];
              if (!std::isfinite(r) || r < scan->range_min || r > scan->range_max) {
                continue;
              }

              // Hitung sudut beam di frame robot (base_link)
              const double angle_laser = scan->angle_min + i * scan->angle_increment;
              double angle_base = angle_laser + laser_yaw;
              angle_base = std::atan2(std::sin(angle_base), std::cos(angle_base));

              // Titik koordinat obstacle di base_link
              const double obs_x = laser_tx + r * std::cos(angle_base);
              const double obs_y = laser_ty + r * std::sin(angle_base);

              // 1. FILTER FOOTPRINT ROBOT: Abaikan pantulan fisik bodi robot sendiri
              if (std::hypot(obs_x, obs_y) < footprint_radius_) {
                continue;
              }

              // 2. Evaluasi jarak sektor belakang robot (obs_x < -0.12m)
              if (obs_x < -0.12 && std::abs(obs_y) < (corridor_width_ + 0.10)) {
                const double d_rear = std::hypot(obs_x, obs_y);
                if (d_rear < min_rear_dist) {
                  min_rear_dist = d_rear;
                }
              }

              // 3. Evaluasi jarak sisi samping (|obs_x| < footprint_radius_ + 0.22m)
              // Mencegah robot menggeser lateral dan menyenggol dinding/meja di samping bodi
              if (std::abs(obs_x) < (footprint_radius_ + 0.22)) {
                if (obs_y > 0.0 && obs_y < min_flank_left) {
                  min_flank_left = obs_y;
                } else if (obs_y < 0.0 && -obs_y < min_flank_right) {
                  min_flank_right = -obs_y;
                }
              }

              // 4. Evaluasi clearance sektor depan robot (-75 deg s.d. +75 deg)
              if (angle_base < -1.30 || angle_base > 1.30) {
                continue;
              }

              if (angle_base > 0.15 && angle_base < 1.20) {
                left_clearance += std::min(r, 2.0f);
                left_count++;
              } else if (angle_base < -0.15 && angle_base > -1.20) {
                right_clearance += std::min(r, 2.0f);
                right_count++;
              }

              // 4. SMART TARGET EXCLUSION (Kaki/tubuh orang antri yang di-lock):
              // Abaikan titik LiDAR dalam radius kecil (0.25m) dari koordinat orang target.
              // Mencegah LiDAR menganggap kaki orang target sebagai obstacle sehingga robot tidak mengerem sendiri,
              // namun tiang antrian, dinding, dan objek lain di sekitar tetap 100% diproteksi.
              if (target_dist < 4.0) {
                const double d_to_target = std::hypot(obs_x - target_x, obs_y - target_y);
                if (d_to_target < 0.25) {
                  continue;
                }
              }

              // 6. KORIDOR BAHAYA DI DEPAN ROBOT:
              // Rintangan lain (orang lain di depan, dinding, tiang, meja) di koridor depan
              if (obs_x > footprint_radius_ && obs_x < obstacle_distance_ && std::abs(obs_y) < corridor_width_) {
                queue_obstacle_detected = true;
                if (obs_x < min_front_x) {
                  min_front_x = obs_x;
                }
              }

              // Gaya tolak lateral repulsive (Y)
              if (obs_x > footprint_radius_ * 0.8 && r < obstacle_distance_) {
                const double weight = (1.0 / std::max(0.20f, r)) - (1.0 / obstacle_distance_);
                rep_y -= weight * std::sin(angle_base);
              }
            }

            // =====================================================================
            // ESCAPE & DIAGONAL REPOSITIONING STATE MACHINE
            // Sesuai permintaan user:
            // "apakah saat ada obstacle dekat dia, dia stack saja,
            //  buat dia dapat ke area yang lebih bebas seperti mundur lalu
            //  bergerak serong ke arah orangnya biar tidak menabrak dinding"
            // =====================================================================
            const bool front_blocked = (min_front_x <= (min_stop_x_ + 0.06));
            const bool flank_blocked_left = (min_flank_left < (footprint_radius_ + 0.08) && target_vy > 0.02);
            const bool flank_blocked_right = (min_flank_right < (footprint_radius_ + 0.08) && target_vy < -0.02);
            const bool rear_clear_for_escape = (min_rear_dist > (footprint_radius_ + 0.12));

            // Deteksi stagnasi gerak: jika robot terhenti karena terhadang obstacle saat belum tiba di stop antrian
            if ((front_blocked || flank_blocked_left || flank_blocked_right) && dist_err > 0.12) {
              queue_stuck_cycles++;
            } else if (queue_stuck_cycles > 0) {
              queue_stuck_cycles--;
            }

            // Pemicu masuk ke state BACKING_UP jika ada obstacle/dinding dekat dan belum di posisi stop
            if (queue_avoid_state == QueueAvoidState::NORMAL) {
              if ((front_blocked || flank_blocked_left || flank_blocked_right || queue_stuck_cycles >= 6) &&
                  rear_clear_for_escape && dist_err > 0.12 && !has_reached_queue_stop)
              {
                queue_avoid_state = QueueAvoidState::BACKING_UP;
                queue_avoid_state_start = now();

                // Tentukan arah area bebas (serong menjauhi dinding & mengarah ke target orang)
                if (std::abs(target_y) > 0.04) {
                  queue_escape_prefer_left = (target_y > 0.0);
                  if (queue_escape_prefer_left && min_flank_left < (footprint_radius_ + 0.08)) {
                    queue_escape_prefer_left = false;
                  } else if (!queue_escape_prefer_left && min_flank_right < (footprint_radius_ + 0.08)) {
                    queue_escape_prefer_left = true;
                  }
                } else {
                  double avg_l = (left_count > 0) ? (left_clearance / left_count) : 0.0;
                  double avg_r = (right_count > 0) ? (right_clearance / right_count) : 0.0;
                  queue_escape_prefer_left = (avg_l >= avg_r) || (min_flank_left > min_flank_right);
                }

                RCLCPP_WARN(
                  get_logger(),
                  "\033[1;31m[Homing Queue Avoidance]\033[0m OBSTACLE DEKAT ROBOT (front=%.2fm, flank_l=%.2fm, flank_r=%.2fm)! "
                  "MENGHINDARI STACK: Memulai manuver MUNDUR ke area lebih bebas (%s)...",
                  min_front_x, min_flank_left, min_flank_right,
                  queue_escape_prefer_left ? "bias KIRI" : "bias KANAN");
              }
            }

            if (queue_avoid_state == QueueAvoidState::BACKING_UP) {
              const double elapsed_backup = (now() - queue_avoid_state_start).seconds();

              // Selesai mundur jika:
              // 1. Sudah ada clearance aman di depan (>= 0.72m) dan durasi >= 0.5s, ATAU
              // 2. Ruang belakang mulai mendekati batas (min_rear_dist <= footprint_radius_ + 0.10m), ATAU
              // 3. Timeout mundur (1.5s)
              if ((min_front_x >= 0.72 && elapsed_backup >= 0.5) ||
                  (min_rear_dist <= (footprint_radius_ + 0.10) && elapsed_backup >= 0.25) ||
                  elapsed_backup >= 1.5)
              {
                queue_avoid_state = QueueAvoidState::DIAGONAL_APPROACH;
                queue_avoid_state_start = now();
                RCLCPP_INFO(
                  get_logger(),
                  "\033[1;32m[Homing Queue Avoidance]\033[0m Ruang bebas tercapai (front=%.2fm)! "
                  "Beralih ke GERAK SERONG ke arah orang antrian.",
                  min_front_x);
              } else {
                // Eksekusi gerak MUNDUR:
                target_vx = -0.12; // Mundur terkontrol untuk membuka clearance
                target_vy = queue_escape_prefer_left ? 0.05 : -0.05; // Sedikit serong menjauhi dinding sempit
                target_wz = std::clamp(0.80 * yaw_err, -0.22, 0.22); // Moncong tetap mengunci target orang

                // Proteksi darurat bagian belakang
                if (min_rear_dist <= (footprint_radius_ + 0.08)) {
                  target_vx = 0.0;
                }

                std_msgs::msg::String st; st.data = "HOMING_QUEUING_ESCAPE_BACKUP";
                follow_status_pub_->publish(st);

                RCLCPP_INFO_THROTTLE(
                  get_logger(), *get_clock(), 500,
                  "\033[1;33m[Homing Queue Avoidance]\033[0m MUNDUR KE AREA BEBAS — vx=%.2f | vy=%+.2f | rear=%.2fm | front=%.2fm",
                  target_vx, target_vy, min_rear_dist, min_front_x);
              }

            } else if (queue_avoid_state == QueueAvoidState::DIAGONAL_APPROACH) {
              const double elapsed_diag = (now() - queue_avoid_state_start).seconds();

              // Selesai gerak serong jika:
              // 1. Sudah sejajar dengan orang (|lateral_err| <= 0.10m) dan depan aman, ATAU
              // 2. Timeout manuver serong (2.2s)
              if ((std::abs(target_y) <= 0.10 && min_front_x >= 0.65 && elapsed_diag >= 0.5) ||
                  elapsed_diag >= 2.2)
              {
                queue_avoid_state = QueueAvoidState::NORMAL;
                queue_stuck_cycles = 0;
                RCLCPP_INFO(
                  get_logger(),
                  "\033[1;32m[Homing Queue Avoidance]\033[0m Manuver serong selesai. Kembali ke pengaturan antrian normal.");
              } else {
                // Eksekusi gerak SERONG KE ARAH ORANG:
                // Maju (vx) sekaligus bergerak lateral (vy) menuju orang sambil menghindari dinding
                double diag_vx = std::clamp(0.35 * dist_err, homing_queue_crawl_speed_, 0.22);
                if (min_front_x < obstacle_distance_ && min_front_x > min_stop_x_) {
                  double brake = (min_front_x - min_stop_x_) / (obstacle_distance_ - min_stop_x_);
                  diag_vx *= std::clamp(brake, 0.3, 1.0);
                }

                // Arah lateral serong: utamakan ke arah orang yang di-single-lock
                double diag_vy = 0.0;
                if (target_y > 0.04 && min_flank_left >= (footprint_radius_ + 0.08)) {
                  diag_vy = 0.16;
                } else if (target_y < -0.04 && min_flank_right >= (footprint_radius_ + 0.08)) {
                  diag_vy = -0.16;
                } else {
                  diag_vy = queue_escape_prefer_left ? 0.12 : -0.12;
                }

                // Proteksi dinding samping saat serong
                if (diag_vy > 0.0 && min_flank_left < (footprint_radius_ + 0.08)) {
                  diag_vy = 0.0;
                } else if (diag_vy < 0.0 && min_flank_right < (footprint_radius_ + 0.08)) {
                  diag_vy = 0.0;
                }

                target_vx = diag_vx;
                target_vy = diag_vy;
                target_wz = std::clamp(1.20 * yaw_err, -0.35, 0.35);

                std_msgs::msg::String st; st.data = "HOMING_QUEUING_DIAGONAL_APPROACH";
                follow_status_pub_->publish(st);

                RCLCPP_INFO_THROTTLE(
                  get_logger(), *get_clock(), 500,
                  "\033[1;32m[Homing Queue Avoidance]\033[0m BERGERAK SERONG KE ARAH ORANG — vx=%.2fm/s | vy=%+.2fm/s | wz=%.2f | front=%.2fm",
                  target_vx, target_vy, target_wz, min_front_x);
              }

            } else {
              // --- NORMAL AVOIDANCE LOGIC ---
              const double flank_safe_margin = footprint_radius_ + 0.08;
              const bool left_safe = (min_flank_left >= flank_safe_margin);
              const bool right_safe = (min_flank_right >= flank_safe_margin);

              // Proteksi stop maju jika rintangan depan <= min_stop_x_ (0.48m)
              if (min_front_x <= min_stop_x_ || target_dist <= min_stop_x_) {
                target_vx = 0.0;
                if (min_front_x < (footprint_radius_ + 0.12) || target_dist < (footprint_radius_ + 0.15)) {
                  target_vx = -0.06; // Terlalu mepet: mundur perlahan demi keselamatan
                }
              }

              // Proteksi geser lateral ke dinding samping
              if (!left_safe && target_vy > 0.0) {
                target_vy = 0.0;
              }
              if (!right_safe && target_vy < 0.0) {
                target_vy = 0.0;
              }

              if (queue_obstacle_detected) {
                // 1. Pengereman progresif jika mendekati obstacle
                if (min_front_x <= min_stop_x_) {
                  target_vx = 0.0;
                } else if (min_front_x < obstacle_distance_) {
                  double brake_ratio = (min_front_x - min_stop_x_) / (obstacle_distance_ - min_stop_x_);
                  target_vx *= std::clamp(brake_ratio, 0.0, 1.0);
                }

                // 2. TANGENTIAL STRAFE VIA OMNI (Avoidance ke arah relevan dengan posisi orang yang di-single-lock):
                // Sesuai instruksi: AVOIDANCE SELALU DIDAHULUKAN DAN UTAMAKAN MENGHINDAR KE ARAH
                // YANG RELEVAN DIMANA ORANG YANG DI-SINGLE-LOCK BERADA (target_y)
                double avoid_vy = 0.0;

                if (target_y > 0.04) {
                  // Orang berada di sebelah KIRI -> utamakan menghindar ke arah KIRI
                  if (left_safe) {
                    avoid_vy = std::clamp(0.18 + 0.25 * std::abs(target_y), 0.14, max_vy_);
                  } else if (right_safe) {
                    // Kiri terhalang dinding/obstacle mepet, terpaksa bypass kanan
                    avoid_vy = -0.14;
                  }
                } else if (target_y < -0.04) {
                  // Orang berada di sebelah KANAN -> utamakan menghindar ke arah KANAN
                  if (right_safe) {
                    avoid_vy = -std::clamp(0.18 + 0.25 * std::abs(target_y), 0.14, max_vy_);
                  } else if (left_safe) {
                    // Kanan terhalang dinding/obstacle mepet, terpaksa bypass kiri
                    avoid_vy = 0.14;
                  }
                } else {
                  // Orang berada tepat di tengah robot (|target_y| <= 0.04):
                  // Tentukan celah lewat sisi obstacle: jika obstacle di kanan, hindar kiri; jika di kiri, hindar kanan
                  if (rep_y > 0.2 && left_safe) {
                    avoid_vy = 0.16;
                  } else if (rep_y < -0.2 && right_safe) {
                    avoid_vy = -0.16;
                  } else {
                    double avg_left = (left_count > 0) ? (left_clearance / left_count) : 0.0;
                    double avg_right = (right_count > 0) ? (right_clearance / right_count) : 0.0;
                    if (avg_left >= avg_right && left_safe) {
                      avoid_vy = 0.16;
                    } else if (right_safe) {
                      avoid_vy = -0.16;
                    } else if (left_safe) {
                      avoid_vy = 0.16;
                    }
                  }
                }

                // Proteksi mutlak bodi samping dari rintangan mepet
                if (avoid_vy > 0.0 && !left_safe) avoid_vy = 0.0;
                if (avoid_vy < 0.0 && !right_safe) avoid_vy = 0.0;

                target_vy = avoid_vy; // Prioritas mutlak avoidance di atas penyesuaian antrian normal

                // Moncong robot tetap selalu mengunci arah punggung orang terdekat yang di-lock
                target_wz = std::clamp(1.20 * yaw_err, -max_wz_, max_wz_);

                RCLCPP_WARN_THROTTLE(
                  get_logger(), *get_clock(), 500,
                  "\033[1;33m[Homing Queue Avoidance]\033[0m OBSTACLE TERDETEKSI (min_front=%.2fm)! "
                  "MENGUTAMAKAN AVOIDANCE KE ARAH ORANG (target_y=%+.2fm): vx=%.2fm/s | vy=%+.2fm/s | wz=%.2f rad/s",
                  min_front_x, target_y, target_vx, target_vy, target_wz);
              }
            }
          }
        }

        // --- FILTER & SMOOTHING (Persis seperti follow_person agar gerak mulus tanpa sentakan) ---
        target_vx = std::clamp(target_vx, -0.16, max_vx_);
        target_vy = std::clamp(target_vy, -max_vy_, max_vy_);
        target_wz = std::clamp(target_wz, -max_wz_, max_wz_);

        queue_cmd_vx_smooth = (1.0 - alpha_v_) * queue_cmd_vx_smooth + alpha_v_ * target_vx;
        queue_cmd_vy_smooth = (1.0 - alpha_v_) * queue_cmd_vy_smooth + alpha_v_ * target_vy;
        queue_cmd_wz_smooth = (1.0 - alpha_w_) * queue_cmd_wz_smooth + alpha_w_ * target_wz;

        if (std::abs(queue_cmd_vx_smooth) < 0.015) queue_cmd_vx_smooth = 0.0;
        if (std::abs(queue_cmd_vy_smooth) < 0.015) queue_cmd_vy_smooth = 0.0;
        if (std::abs(queue_cmd_wz_smooth) < 0.02)  queue_cmd_wz_smooth = 0.0;

        geometry_msgs::msg::Twist final_queue_cmd;
        final_queue_cmd.linear.x  = queue_cmd_vx_smooth;
        final_queue_cmd.linear.y  = queue_cmd_vy_smooth;
        final_queue_cmd.angular.z = queue_cmd_wz_smooth;
        cmd_vel_pub_->publish(final_queue_cmd);

      } else {
        is_queue_facing_active_ = false;

        // ── ANTRIAN SUDAH TIDAK ADA: KEMBALI / MENUJU POSISI HOMING ───────────
        if (is_homing_queuing_ || queue_engaged) {
          is_homing_queuing_ = false;
          queue_engaged      = false;
          is_queue_aligning_yaw = false;
          has_queue_vector   = false;
          locked_queue_id    = -1;
          has_locked_world   = false;
          queue_completed    = true;
          has_reached_queue_stop = false;
          last_queue_dist    = 1e9;
          queue_cmd_vx_smooth = 0.0;
          queue_cmd_vy_smooth = 0.0;
          queue_cmd_wz_smooth = 0.0;
          queue_avoid_state   = QueueAvoidState::NORMAL;
          queue_stuck_cycles  = 0;

          // Hentikan gerak antrian seketika
          geometry_msgs::msg::Twist stop_twist;
          cmd_vel_pub_->publish(stop_twist);

          // Hitung jarak robot saat ini ke titik koordinat homing (origin)
          double dist_to_homing = 1e9;
          double rx = 0.0, ry = 0.0;
          try {
            auto trans = tf_buffer_->lookupTransform(frame_map_, frame_base_, tf2::TimePointZero);
            rx = trans.transform.translation.x;
            ry = trans.transform.translation.y;
            const double ox = origin_recorded_ ? origin_x_ : 0.0;
            const double oy = origin_recorded_ ? origin_y_ : 0.0;
            dist_to_homing = std::hypot(rx - ox, ry - oy);
          } catch (...) {}

          if (dist_to_homing <= 0.50) {
            // KASUS A: Jarak robot SUDAH DEKAT dengan posisi homing (<= 0.50m)
            // Robot dinyatakan sudah tiba di posisi homing!
            RCLCPP_INFO(
              get_logger(),
              "\033[1;32m[Homing Queue]\033[0m ANTRIAN SUDAH TIDAK ADA & Jarak robot sudah dekat dengan posisi homing (%.2fm <= 0.50m). "
              "Robot tiba di posisi homing!",
              dist_to_homing);

            nav_finished = true;
            nav_result = rclcpp_action::ResultCode::SUCCEEDED;
            break;
          } else {
            // KASUS B: Robot belum di posisi homing -> buat rute baru & update path ke titik homing
            // Sesuai permintaan user:
            // "buat path ulang ke titik homing, karena bisa saja setelah sampai akhir antrian,
            //  robot dapat path yang lebih dekat, jadi update path homing setelah selesai antri"
            RCLCPP_INFO(
              get_logger(),
              "\033[1;32m[Homing Queue]\033[0m ANTRIAN SELESAI / SUDAH TIDAK ADA! "
              "Membuat path baru ke titik homing dari posisi akhir antrian (%.2f, %.2f) -> jarak ke homing: %.2fm.",
              rx, ry, dist_to_homing);

            // 1. Bersihkan costmap dari jejak rintangan orang antrian yang lama agar path lurus bersih
            clear_costmaps();

            // 2. Reset plan lama agar path homing benar-benar baru
            {
              std::lock_guard<std::mutex> lock(homing_plan_mutex_);
              latest_homing_plan_.reset();
            }

            // 3. Kirim goal baru ke Nav2 untuk mengkalkulasi rute terpendek dari posisi saat ini
            if (!send_homing_goal_to_nav2(nav_promise, nav_future)) {
              RCLCPP_ERROR(get_logger(), "[Homing] Gagal mengirim goal Nav2 baru ke posisi homing!");
              break;
            }
            nav_goal_active_ = true;

            std_msgs::msg::String st; st.data = "HOMING_PATH_UPDATED_AFTER_QUEUE";
            follow_status_pub_->publish(st);
          }
        }
      }

      rate.sleep();
    }  // end while

    // ── Cleanup ───────────────────────────────────────────────────────────────
    is_homing_active_       = false;
    is_homing_queuing_      = false;
    nav_goal_active_        = false;
    is_queue_nav_to_slot_   = false;
    is_queue_facing_active_ = false;
    is_queue_search_active_ = false;
    {
      std::lock_guard<std::mutex> lock(queue_facing_mutex_);
      queue_facing_wz_ = 0.0;
    }
    {
      std::lock_guard<std::mutex> lock(homing_plan_mutex_);
      latest_homing_plan_.reset();
    }

    // Pastikan robot berhenti sepenuhnya setelah selesai
    geometry_msgs::msg::Twist stop_twist;
    cmd_vel_pub_->publish(stop_twist);

    if (nav_finished) {
      if (nav_result == rclcpp_action::ResultCode::SUCCEEDED) {
        resp->success = true;
        resp->message = "Robot tiba di posisi awal (origin).";
        RCLCPP_INFO(get_logger(), "[Homing] %s", resp->message.c_str());
      } else {
        resp->success = false;
        resp->message = "Navigasi homing dibatalkan atau gagal.";
        RCLCPP_WARN(get_logger(), "[Homing] %s", resp->message.c_str());
      }
    } else {
      resp->success = false;
      resp->message = "Navigasi homing timeout.";
      RCLCPP_WARN(get_logger(), "[Homing] %s", resp->message.c_str());
      cancel_homing_nav2_goal();
    }
    RCLCPP_INFO(get_logger(), "[Homing] Selesai: success=%s, message=%s",
      resp->success ? "true" : "false", resp->message.c_str());
  }

    std::string person_topic_;
  std::string gesture_topic_;
  std::string bag_topic_;
  std::string yaw_topic_;
  std::string cmd_vel_topic_;
  std::string path_topic_;
  std::string goal_update_topic_;
  std::string action_name_;
  std::string frame_map_;
  std::string frame_base_;
  int target_index_{0};
  bool strict_id_lock_{true};
  double stop_distance_{0.5};
  double start_distance_{0.7};
  double bag_stop_distance_{0.60};
  double bag_frame_width_{672.0};
  double bag_frame_height_{376.0};
  double bag_crosshair_x_offset_px_{0.0};
  double bag_crosshair_y_offset_px_{0.0};
  double bag_center_deadband_px_{15.0};
  double bag_align_tol_left_px_{8.0};
  double bag_align_tol_right_px_{8.0};
  double max_range_{3.0};
  double max_lost_time_{3.0};
  double occlusion_timeout_{1.5};
  std::string bt_xml_;

  double min_vx_{0.08};
  double max_vx_{0.32};
  double max_vy_{0.22};
  double max_wz_{0.40};
  double occlusion_max_vx_{0.22};
  double kp_dist_{0.45};
  double kp_yaw_{0.75};
  double kd_yaw_{0.15};
  double deadband_moving_{0.04};
  double deadband_stop_{0.12};

  double alpha_v_{0.35};
  double alpha_w_{0.40};
  double bearing_beta_{0.35};

  bool enable_avoidance_{true};
  double obstacle_distance_{0.85};
  double footprint_radius_{0.40};
  double min_stop_x_{0.48};
  double corridor_width_{0.38};
  double bypass_theta_offset_deg_{10.0};
  double peeking_avoid_dist_{1.10};
  double peeking_strafe_speed_{0.22};
  double peeking_timeout_{4.0};

  bool is_peeking_avoidance_{false};
  bool peeking_dodge_left_{true};
  double peeking_start_yaw_{0.0};
  double peeking_target_yaw_{0.0};
  rclcpp::Time peeking_start_time_{0, 0, RCL_ROS_TIME};

  double kf_process_noise_{1.2};
  double kf_measurement_noise_{0.15};
  help_me_carry::PersonKalmanFilter kf_{1.2, 0.15};
  bool enable_lidar_fusion_{true};
  double kf_lidar_noise_{0.25};
  double lidar_leg_gate_{0.60};
  double min_lidar_fusion_dist_{1.2};

  int locked_person_id_{-1};
  bool has_locked_once_{false};
  bool has_last_operator_map_pose_{false};
  bool is_seeking_last_map_{false};
  double last_operator_map_x_{0.0};
  double last_operator_map_y_{0.0};
  std::atomic<bool> is_following_{false};
  std::atomic<bool> is_nav_active_{false};
  bool is_moving_{false};
  bool has_moved_once_{false};
  bool in_stop_threshold_{false};
  bool has_session_op_start_map_{false};
  double session_op_start_map_x_{0.0};
  double session_op_start_map_y_{0.0};
  double max_op_displacement_{0.0};
  double current_cmd_vx_{0.0};
  double current_cmd_vy_{0.0};
  double current_cmd_wz_{0.0};
  double last_seen_sec_{0.0};
  rclcpp::Time last_goal_pub_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_nav_fail_time_{0, 0, RCL_ROS_TIME};

  std::mutex scan_mutex_;
  sensor_msgs::msg::LaserScan::SharedPtr latest_scan_;
  std::mutex bag_mutex_;
  std::string latest_gesture_{"NONE"};
  std::vector<Bag> latest_bags_;
  double current_yaw_deg_{0.0};
  rclcpp::Time latest_bag_time_{0, 0, RCL_ROS_TIME};

  std::mutex person_mutex_;
  std::vector<Person> latest_persons_;
  rclcpp::Time latest_person_time_{0, 0, RCL_ROS_TIME};

  double step_back_person_distance_{1.8};
  double step_back_speed_{0.25};
  double step_back_timeout_{30.0};
  int step_back_target_bags_{2};
  double step_back_bag_keep_sec_{1.0};
  double operator_approach_distance_{0.70};
  double operator_approach_speed_{0.25};
  double operator_approach_timeout_{15.0};

  rclcpp::Time last_filter_time_;
  bool has_last_filter_time_{false};

  double prev_bearing_{0.0};
  double filtered_bearing_{0.0};
  bool has_prev_bearing_{false};

  bool origin_recorded_{false};
  double origin_x_{0.0};
  double origin_y_{0.0};
  double origin_qz_{0.0};
  double origin_qw_{1.0};

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp_action::Client<NavigateToPose>::SharedPtr action_client_;
  GoalHandle::SharedPtr goal_handle_;
  GoalHandle::SharedPtr homing_goal_handle_;

  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr goal_update_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr follow_status_pub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr clean_map_pub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::TimerBase::SharedPtr map_clean_timer_;
  std::mutex raw_map_mutex_;
  nav_msgs::msg::OccupancyGrid::SharedPtr latest_raw_map_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_monitor_sub_;
  std::mutex cmd_vel_mon_mutex_;
  geometry_msgs::msg::Twist monitored_cmd_vel_{};
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr person_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr gesture_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr bag_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr yaw_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  std::string plan_topic_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr plan_sub_;
  std::mutex homing_plan_mutex_;
  nav_msgs::msg::Path::SharedPtr latest_homing_plan_;
  rclcpp::Service<Trigger>::SharedPtr start_srv_;
  rclcpp::Service<Trigger>::SharedPtr start_follow_srv_alias_;
  rclcpp::Service<Trigger>::SharedPtr stop_srv_;
  rclcpp::Service<Trigger>::SharedPtr stop_follow_srv_alias_;
  rclcpp::Service<Trigger>::SharedPtr align_bag_srv_;
  rclcpp::Service<Trigger>::SharedPtr step_back_srv_;
  rclcpp::Service<Trigger>::SharedPtr step_back_srv_alias_;
  rclcpp::Service<Trigger>::SharedPtr approach_operator_srv_;
  rclcpp::Service<Trigger>::SharedPtr approach_operator_srv_alias_;
  rclcpp::Service<Trigger>::SharedPtr rotate_safe_srv_;
  rclcpp::Service<Trigger>::SharedPtr rotate_safe_srv_alias_;
  rclcpp::Service<Trigger>::SharedPtr homing_srv_;
  std::atomic<bool> is_homing_active_{false};
  std::atomic<bool> is_homing_queuing_{false};
  bool homing_queue_enabled_{true};
  bool homing_queue_search_enabled_{true};
  double homing_queue_search_angle_deg_{20.0};
  double homing_queue_search_speed_{0.32};
  double homing_queue_distance_{1.00};
  double homing_queue_resume_distance_{1.80};
  double homing_queue_corridor_{1.20};
  double homing_queue_max_detect_dist_{2.50};
  int homing_queue_min_persons_{2};
  double homing_queue_inter_dist_{2.00};
  double homing_queue_crawl_speed_{0.14};
  double homing_queue_wait_duration_{60.0};
  double homing_queue_clear_hysteresis_{1.0};
  double homing_queue_start_delay_{5.0};
  double homing_timeout_{300.0};
  std::string person_back_topic_{"/vision/person_back"};
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr person_back_sub_;
  std::mutex person_back_mutex_;
  double latest_back_x_{0.0};
  double latest_back_y_{0.0};
  rclcpp::Time latest_back_time_{0, 0, RCL_ROS_TIME};
  bool has_back_person_{false};
  std::string scan_topic_{"/scan"};
  std::string nav_cmd_vel_topic_{"/nav_cmd_vel"};
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr nav_cmd_vel_sub_;
  std::atomic<bool> nav_goal_active_{false};
  std::atomic<bool> is_queue_nav_to_slot_{false};
  std::atomic<bool> is_queue_facing_active_{false};
  std::atomic<bool> is_queue_search_active_{false};
  std::mutex queue_facing_mutex_;
  double queue_facing_wz_{0.0};
  rclcpp::TimerBase::SharedPtr watchdog_timer_;
  rclcpp::CallbackGroup::SharedPtr cb_group_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;
  rclcpp::Client<nav2_msgs::srv::ClearEntireCostmap>::SharedPtr clear_global_costmap_client_;
  rclcpp::Client<nav2_msgs::srv::ClearEntireCostmap>::SharedPtr clear_local_costmap_client_;
  rclcpp::Client<Trigger>::SharedPtr helpmecarry_1_client_;
  rclcpp::Client<Trigger>::SharedPtr helpmecarry_grasp_client_;
  rclcpp::Client<Trigger>::SharedPtr helpmecarry_2_client_;
  rclcpp::Client<Trigger>::SharedPtr lifter_down_client_;
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr lifter_state_sub_;
  std::atomic<bool> lifter_state_received_{false};
  std::atomic<uint8_t> lifter_state_{255};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  std::string node_name = "help_me_carry_node";
  if (argc > 0 && argv[0]) {
    const std::string exe = std::filesystem::path(argv[0]).filename().string();
    if (exe == "tracking_controller" || exe == "follow_controller" || exe == "person_follower") {
      node_name = exe;
    }
  }
  auto node = std::make_shared<HelpMeCarryNode>(node_name);
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}