// 多航点巡逻（路线 A：话题驱动，配合 wp_map_tools）
//
// 数据流：
//   config/waypoints.xml  ──load──▶  wp_edit_node  ──waterplus/get_waypoint_name──▶
//   wp_navi_server ──NavigateToPose action──▶ Nav2
//
// 本节点只做两件事：
//  1. 按顺序把航点名字发到 /waterplus/navi_waypoint
//  2. 等 /waterplus/navi_result 回 "navi done" 再发下一个
//
// 用法：
//   ros2 run nav_pkg waypoint_navigation                        # 默认 1,2,3
//   ros2 run nav_pkg waypoint_navigation --ros-args -p waypoints:="1,3,2"
//   ros2 run nav_pkg waypoint_navigation --ros-args -p waypoints:="2" -p timeout_sec:=180.0

#include <chrono>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

using namespace std::chrono_literals;

class WaypointNavigationNode : public rclcpp::Node
{
public:
  WaypointNavigationNode()
  : Node("waypoint_navigation_node")
  {
    waypoints_param_ = declare_parameter<std::string>("waypoints", "1,2,3");
    timeout_sec_ = declare_parameter<double>("timeout_sec", 120.0);

    navigation_pub_ = create_publisher<std_msgs::msg::String>(
      "/waterplus/navi_waypoint", 10);

    // 必须先订阅再发目标：wp_navi_server 的 result 话题是普通 QoS（非 latched），
    // 晚订阅就会漏掉结果，白白等到超时
    result_sub_ = create_subscription<std_msgs::msg::String>(
      "/waterplus/navi_result", 10,
      [this](const std_msgs::msg::String::SharedPtr msg) { result_ = msg->data; });

    RCLCPP_INFO(get_logger(), "航点序列: [%s]，单点超时 %.0f 秒",
      waypoints_param_.c_str(), timeout_sec_);
  }

  // 主循环：self 是自身的 shared_ptr（rclcpp::spin_some 需要 Node::SharedPtr）
  void run(const rclcpp::Node::SharedPtr & self)
  {
    const auto names = split(waypoints_param_, ',');
    if (names.empty()) {
      RCLCPP_ERROR(get_logger(), "参数 waypoints 为空，退出");
      return;
    }

    // 给 wp_edit_node / wp_navi_server / Nav2 一点启动时间
    RCLCPP_INFO(get_logger(), "等待 2 秒让导航栈就绪...");
    rclcpp::sleep_for(2s);

    int ok = 0;
    for (std::size_t i = 0; i < names.size() && rclcpp::ok(); ++i) {
      RCLCPP_INFO(get_logger(), "=== [%zu/%zu] 前往航点 \"%s\" ===",
        i + 1, names.size(), names[i].c_str());

      if (!goto_waypoint(self, names[i])) {
        RCLCPP_ERROR(get_logger(), "航点 \"%s\" 失败，中止后续任务", names[i].c_str());
        break;
      }
      ++ok;
    }

    if (rclcpp::ok()) {
      RCLCPP_INFO(get_logger(), "巡游结束：成功 %d / 共 %zu 个航点", ok, names.size());
    }
  }

private:
  // 发一个航点，阻塞等结果
  bool goto_waypoint(const rclcpp::Node::SharedPtr & self, const std::string & name)
  {
    result_.clear();

    std_msgs::msg::String msg;
    msg.data = name;
    navigation_pub_->publish(msg);

    const auto deadline = std::chrono::steady_clock::now() +
      std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(timeout_sec_));

    while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
      rclcpp::spin_some(self);

      if (!result_.empty()) {
        if (result_ == "navi done") {
          RCLCPP_INFO(get_logger(), "到达航点 \"%s\"", name.c_str());
          return true;
        }
        RCLCPP_ERROR(get_logger(), "航点 \"%s\" 返回: %s", name.c_str(), result_.c_str());
        return false;
      }
      rclcpp::sleep_for(50ms);
    }

    if (rclcpp::ok()) {
      RCLCPP_ERROR(get_logger(),
        "航点 \"%s\" 超时（%.0f 秒）：检查地图上该点是否可达、AMCL 是否定位成功",
        name.c_str(), timeout_sec_);
    }
    return false;
  }

  static std::vector<std::string> split(const std::string & s, char sep)
  {
    std::vector<std::string> out;
    std::stringstream ss(s);
    std::string item;
    while (std::getline(ss, item, sep)) {
      // 去掉首尾空格，跳过空项
      const auto b = item.find_first_not_of(" \t");
      if (b == std::string::npos) {continue;}
      const auto e = item.find_last_not_of(" \t");
      out.push_back(item.substr(b, e - b + 1));
    }
    return out;
  }

  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr navigation_pub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr result_sub_;
  std::string result_;
  std::string waypoints_param_;
  double timeout_sec_{120.0};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<WaypointNavigationNode>();
  node->run(node);
  rclcpp::shutdown();
  return 0;
}
