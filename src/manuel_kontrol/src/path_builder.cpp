// ROS 2 and message includes

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/path.hpp>
#include <turtlesim/srv/teleport_absolute.hpp>
#include <vector>
#include <utility>
#include <cmath>

using ii = std::pair<float, float>;     // (x, y)
using iii = std::pair<ii, float>;       // ((x, y), yaw_deg)

// pose un orientationunda sadece z yi ayarlayacağım (2D hareket)
// position da da x ve y yi ayarlayacağım
static std::vector<iii> g_path; // x,y,theta_deg

static geometry_msgs::msg::PoseStamped make_pose(float x, float y, float yaw_deg, const std::string &frame_id, const rclcpp::Time &stamp)
{
    const double yaw = static_cast<double>(yaw_deg) * M_PI / 180.0; // deg -> rad
    geometry_msgs::msg::PoseStamped ps;
    ps.header.frame_id = frame_id;
    ps.header.stamp = stamp;
    ps.pose.position.x = x;
    ps.pose.position.y = y;
    ps.pose.position.z = 0.0;
    ps.pose.orientation.x = 0.0;
    ps.pose.orientation.y = 0.0;
    ps.pose.orientation.z = std::sin(yaw * 0.5);
    ps.pose.orientation.w = std::cos(yaw * 0.5);
    return ps;
}

// Helper: Add a quarter-circle arc to g_path
// center: (cx, cy), radius: r, start_angle and end_angle in degrees
// CCW if end > start, CW if end < start
static void add_arc(float cx, float cy, float radius, float start_deg, float end_deg, int samples)
{
    const float start_rad = start_deg * M_PI / 180.0f;
    const float end_rad   = end_deg * M_PI / 180.0f;
    const float d_angle   = (end_rad - start_rad) / static_cast<float>(samples - 1);
    
    for (int i = 0; i < samples; ++i) {
        const float angle = start_rad + i * d_angle;
        const float x = cx + radius * std::cos(angle);
        const float y = cy + radius * std::sin(angle);
        // Tangent heading: perpendicular to radius (add 90° for CCW motion)
        const float yaw_deg = (angle + M_PI / 2.0f) * 180.0f / M_PI;
        g_path.push_back({{x, y}, yaw_deg});
    }
}

class path_builder : public rclcpp::Node
{
public:
    path_builder()
    : Node("path_builder")
    {
        publisher_ = this->create_publisher<nav_msgs::msg::Path>("stanley_path", 10);
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(500), std::bind(&path_builder::timer_callback, this));
    }

private:
    void timer_callback()
    {
        nav_msgs::msg::Path msg;
        msg.header.frame_id = "map"; // ihtiyaca göre "odom" yapabilirsiniz
        msg.header.stamp = this->get_clock()->now();

        msg.poses.reserve(g_path.size());
        const auto stamp = this->get_clock()->now();
        for (const auto &p : g_path) {
            const auto &xy = p.first;
            const float yaw_deg = p.second;
            msg.poses.emplace_back(make_pose(xy.first, xy.second, yaw_deg, msg.header.frame_id, stamp));
        }

        publisher_->publish(msg);
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000, "Published Path with %zu poses", msg.poses.size());
    }

    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr publisher_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char * argv[])
{
    // Build a square path with rounded corners (quarter-circle arcs)
    // Square: 6×6 centered at TurtleSim center (5.5, 5.5)
    // Corners at approximately (2.5, 2.5) to (8.5, 8.5)
    // Arc radius: 0.5 (tune as needed)
    g_path.clear();
    
    const float center_x = 5.5f;  // TurtleSim center
    const float center_y = 5.5f;
    const float half_size = 3.0f;  // 6×6 square
    const float corner_radius = 0.5f;
    const int arc_samples = 40;  // points per arc (increased from 10 for smoother corners)
    const int straight_samples = 30; // points per straight edge (increased from 15)
    
    // Calculate corners
    const float left = center_x - half_size;
    const float right = center_x + half_size;
    const float bottom = center_y - half_size;
    const float top = center_y + half_size;
    
    // Bottom edge: left to right, ending before bottom-right corner
    const float straight_len = 2.0f * half_size - 2.0f * corner_radius;
    for (int j = 0; j < straight_samples; ++j) {
        const float t = static_cast<float>(j) / static_cast<float>(straight_samples - 1);
        const float x = left + t * straight_len;
        g_path.push_back({{x, bottom}, 0.0f}); // heading east
    }
    
    // Bottom-right corner: quarter arc, center at (right-r, bottom+r), from 270° to 0°
    add_arc(right - corner_radius, bottom + corner_radius, corner_radius, -90.0f, 0.0f, arc_samples);
    
    // Right edge: bottom to top
    for (int j = 0; j < straight_samples; ++j) {
        const float t = static_cast<float>(j) / static_cast<float>(straight_samples - 1);
        const float y = (bottom + corner_radius) + t * straight_len;
        g_path.push_back({{right, y}, 90.0f}); // heading north
    }
    
    // Top-right corner: quarter arc, center at (right-r, top-r), from 0° to 90°
    add_arc(right - corner_radius, top - corner_radius, corner_radius, 0.0f, 90.0f, arc_samples);
    
    // Top edge: right to left
    for (int j = 0; j < straight_samples; ++j) {
        const float t = static_cast<float>(j) / static_cast<float>(straight_samples - 1);
        const float x = (right - corner_radius) - t * straight_len;
        g_path.push_back({{x, top}, 180.0f}); // heading west
    }
    
    // Top-left corner: quarter arc, center at (left+r, top-r), from 90° to 180°
    add_arc(left + corner_radius, top - corner_radius, corner_radius, 90.0f, 180.0f, arc_samples);
    
    // Left edge: top to bottom
    for (int j = 0; j < straight_samples; ++j) {
        const float t = static_cast<float>(j) / static_cast<float>(straight_samples - 1);
        const float y = (top - corner_radius) - t * straight_len;
        g_path.push_back({{left, y}, -90.0f}); // heading south
    }
    
    // Bottom-left corner: quarter arc, center at (left+r, bottom+r), from 180° to 270°
    add_arc(left + corner_radius, bottom + corner_radius, corner_radius, 180.0f, 270.0f, arc_samples);

    rclcpp::init(argc, argv);
    
    // Teleport turtle to path start (first waypoint)
    auto node = rclcpp::Node::make_shared("teleport_client");
    auto teleport_client = node->create_client<turtlesim::srv::TeleportAbsolute>("/turtle1/teleport_absolute");
    
    if (teleport_client->wait_for_service(std::chrono::seconds(2))) {
        auto request = std::make_shared<turtlesim::srv::TeleportAbsolute::Request>();
        request->x = g_path[0].first.first;
        request->y = g_path[0].first.second;
        request->theta = g_path[0].second * M_PI / 180.0f; // deg to rad
        
        auto result = teleport_client->async_send_request(request);
        if (rclcpp::spin_until_future_complete(node, result, std::chrono::seconds(1)) == 
            rclcpp::FutureReturnCode::SUCCESS) {
            RCLCPP_INFO(node->get_logger(), "Turtle teleported to path start: (%.2f, %.2f, %.1f°)",
                       request->x, request->y, g_path[0].second);
        }
    } else {
        RCLCPP_WARN(node->get_logger(), "Teleport service not available. Start turtlesim_node first!");
    }
    
    rclcpp::spin(std::make_shared<path_builder>());
    rclcpp::shutdown();
    return 0;
}