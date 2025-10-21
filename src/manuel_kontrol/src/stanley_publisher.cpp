#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/path.hpp>
#include <turtlesim/msg/pose.hpp>
#include <std_msgs/msg/header.hpp>
#include <cmath>

#include <algorithm>
#include <functional>
#include <utility>
#include <limits>

class stanley_publisher : public rclcpp::Node {
public:
    stanley_publisher() : rclcpp::Node("stanley_publisher") {
        // Parameters
        k_gain_ = this->declare_parameter<double>("k_gain", 1.8);       // Slightly reduced for smoother tracking
        v_max_  = this->declare_parameter<double>("v_max",  0.8);       // Maximum velocity on straight segments
        v_min_  = this->declare_parameter<double>("v_min",  0.1);       // Very low speed for sharp turns
        lookahead_ = this->declare_parameter<int>("lookahead", 18);     // Increased for better anticipation
        goal_tolerance_ = this->declare_parameter<double>("goal_tolerance", 0.15);
        smoothing_ = this->declare_parameter<double>("smoothing", 0.6); // More smoothing for gentler transitions
        turn_slowdown_ = this->declare_parameter<double>("turn_slowdown", 2.0); // Higher = slower in turns
        // Subscribe to a planned path (optional)
        path_sub_ = this->create_subscription<nav_msgs::msg::Path>(
                "stanley_path", 10,
                std::bind(&stanley_publisher::path_callback, this, std::placeholders::_1));

        // Subscribe to turtlesim pose to know where the turtle is
        pose_sub_ = this->create_subscription<turtlesim::msg::Pose>(
                "/turtle1/pose", 10,
                std::bind(&stanley_publisher::pose_callback, this, std::placeholders::_1));

        // Publisher for velocity commands (not required to get pose, but handy)
        cmd_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/turtle1/cmd_vel", 10);
        pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("/stanley_pose", 10);
        trajectory_pub_ = this->create_publisher<nav_msgs::msg::Path>("/turtle_trajectory", 10);
        // Control loop timer
        timer_ = this->create_wall_timer(
                std::chrono::milliseconds(50),
                std::bind(&stanley_publisher::timer_callback, this));
    }

private:
    static double wrap_to_pi(double a) {
        while (a > M_PI)  a -= 2.0 * M_PI;
        while (a < -M_PI) a += 2.0 * M_PI;
        return a;
    }
    void path_callback(const nav_msgs::msg::Path::SharedPtr msg) {
        latest_path_ = *msg; // store latest path
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
                                                 "Received Path with %zu poses", latest_path_.poses.size());
    }

    void pose_callback(const turtlesim::msg::Pose::SharedPtr msg) {
        last_pose_ = *msg;
        have_pose_ = true;
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
                                                 "Turtle pose x=%.2f y=%.2f theta=%.2f", msg->x, msg->y, msg->theta);
        
        // Publish turtle pose as PoseStamped for RViz visualization
        geometry_msgs::msg::PoseStamped pose_msg;
        pose_msg.header.frame_id = "map";
        pose_msg.header.stamp = this->get_clock()->now();
        pose_msg.pose.position.x = msg->x;
        pose_msg.pose.position.y = msg->y;
        pose_msg.pose.position.z = 0.0;
        pose_msg.pose.orientation.x = 0.0;
        pose_msg.pose.orientation.y = 0.0;
        pose_msg.pose.orientation.z = std::sin(msg->theta / 2.0);
        pose_msg.pose.orientation.w = std::cos(msg->theta / 2.0);
        pose_pub_->publish(pose_msg);
        
        // Add to trajectory (traveled path)
        // Only add if moved enough distance from last point
        if (trajectory_.poses.empty() || 
            std::hypot(msg->x - trajectory_.poses.back().pose.position.x,
                      msg->y - trajectory_.poses.back().pose.position.y) > 0.05) {
            trajectory_.poses.push_back(pose_msg);
            
            // Limit trajectory size to prevent memory issues
            if (trajectory_.poses.size() > 2000) {
                trajectory_.poses.erase(trajectory_.poses.begin());
            }
            
            // Publish trajectory
            trajectory_.header.frame_id = "map";
            trajectory_.header.stamp = this->get_clock()->now();
            trajectory_pub_->publish(trajectory_);
        }
    }

    void timer_callback() {
        if (!have_pose_ || latest_path_.poses.size() < 2) return;

        RCLCPP_DEBUG(get_logger(), "(timer) x=%.2f y=%.2f theta=%.2f", last_pose_.x, last_pose_.y, last_pose_.theta);

        // 1) Nearest point index and distance
        const auto [idx, dist] = nearest_node(latest_path_, last_pose_.x, last_pose_.y);
        if (idx < 0) return;

        const int goal_idx = static_cast<int>(latest_path_.poses.size()) - 1;
        
        // Check if goal reached
        // if (idx >= goal_idx - 2 && dist < goal_tolerance_) {
        //     geometry_msgs::msg::Twist stop;
        //     cmd_pub_->publish(stop);
        //     RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000, "Goal reached! Stopping.");
        //     return;
        // }

        // 2) Use lookahead segment for tangent (forward direction)
        int i0 = idx;
        int i1 = std::min(idx + lookahead_, goal_idx);
        if (i0 == i1) i0 = std::max(0, i1 - 1); // fallback if at end

        const auto& p0 = latest_path_.poses[i0].pose.position;
        const auto& p1 = latest_path_.poses[i1].pose.position;

        // Tangent t = p1 - p0 (unit)
        double tx = static_cast<double>(p1.x) - static_cast<double>(p0.x);
        double ty = static_cast<double>(p1.y) - static_cast<double>(p0.y);
        const double len = std::hypot(tx, ty);
        if (len < 1e-9) return;
        tx /= len; ty /= len;

        // Normal (left) n = [-ty, tx]
        const double nx = -ty;
        const double ny =  tx;

        // Vector from p0 to robot
        const double rx = static_cast<double>(last_pose_.x) - static_cast<double>(p0.x);
        const double ry = static_cast<double>(last_pose_.y) - static_cast<double>(p0.y);

        // 3) Signed cross-track error e_ct = dot(n, r)
        // NOTE: Negated to match turtlesim's steering convention
        const double e_ct = -(nx * rx + ny * ry);

        // 4) Heading error theta_e = path_yaw - robot_yaw (path_yaw from tangent)
        const double path_yaw  = std::atan2(ty, tx);
        const double robot_yaw = static_cast<double>(last_pose_.theta);
        const double theta_e   = wrap_to_pi(path_yaw - robot_yaw);

        // 5) Stanley control: delta = theta_e + atan2(k * e_ct, v_x)
        // Use estimated cmd velocity for better response
        const double vx = std::max(1e-3, v_min_ + (v_max_ - v_min_) * 0.8);  // Estimate velocity ahead of time
        const double delta_raw = theta_e * 1.2 + std::atan2(k_gain_ * e_ct, vx);  // Weight heading error more
        
        // Apply smoothing to reduce oscillations
        const double delta = smoothing_ * last_delta_ + (1.0 - smoothing_) * delta_raw;
        last_delta_ = delta;

        // 6) Adaptive velocity based on steering angle with enhanced slowdown in turns
        // Using turn_slowdown_ parameter to make the speed reduction more aggressive
        const double max_steering = M_PI / 2.0; // 90 degrees max steering consideration
        
        // Non-linear speed reduction based on steering angle (more aggressive than linear)
        double norm_steering = std::min(std::abs(delta) / max_steering, 1.0);
        
        // Apply power function to create sharper speed reduction in turns
        // Higher turn_slowdown_ means more aggressive speed reduction in turns
        const double speed_factor = std::pow(1.0 - norm_steering, turn_slowdown_);
        
        // Calculate speed with enhanced slowdown in turns
        const double v_cmd = v_min_ + (v_max_ - v_min_) * speed_factor;

        // 7) Publish Twist with reduced yaw rate
        geometry_msgs::msg::Twist cmd;
        cmd.linear.x = v_cmd;
        
        // Scale down max yaw rate based on speed (slower turns at low speeds)
        const double speed_ratio = std::max(v_cmd / v_max_, 0.2); // Don't go below 20% of max rate
        const double base_max_yaw_rate = 1.5; // Base yaw rate limit
        const double adjusted_max_rate = base_max_yaw_rate * speed_ratio;
        
        // Apply smoother angular velocity
        cmd.angular.z = std::clamp(delta, -adjusted_max_rate, adjusted_max_rate);
        cmd_pub_->publish(cmd);

        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
                             "idx=%d dist=%.3f e_ct=%.3f theta_e=%.3f delta=%.3f v=%.3f",
                             idx, dist, e_ct, theta_e, cmd.angular.z, v_cmd);
    }

        // Returns (index, Euclidean distance) of the closest waypoint in path to (x,y)
        static std::pair<int, double> nearest_node(const nav_msgs::msg::Path& path, double x, double y) {
            double best_dist_sq = std::numeric_limits<double>::infinity();
            int best_idx = -1;
            for (int i = 0; i < static_cast<int>(path.poses.size()); ++i) {
                const auto& p = path.poses[i].pose.position;
                const double dx = static_cast<double>(p.x) - x;
                const double dy = static_cast<double>(p.y) - y;
                const double d2 = dx * dx + dy * dy;
                if (d2 < best_dist_sq) {
                    best_dist_sq = d2;
                    best_idx = i;
                }
            }
            return {best_idx, std::sqrt(best_dist_sq)};
        }

    // Members
    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
    rclcpp::Subscription<turtlesim::msg::Pose>::SharedPtr pose_sub_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr trajectory_pub_;
    rclcpp::TimerBase::SharedPtr timer_;

    nav_msgs::msg::Path latest_path_;
    nav_msgs::msg::Path trajectory_;  // Traveled path
    turtlesim::msg::Pose last_pose_{};
    bool have_pose_{false};

    // Stanley parameters
    double k_gain_{1.8};       // Path tracking gain (reduced for smoother tracking)
    double v_max_{0.8};        // Max velocity on straight segments
    double v_min_{0.1};        // Very low speed for sharp turns
    int lookahead_{18};        // Increased lookahead for better anticipation
    double goal_tolerance_{0.15};
    double smoothing_{0.6};    // More smoothing for gentler transitions
    double turn_slowdown_{2.0}; // Higher = slower in turns
    double last_delta_{0.0};   // For smoothing
};

int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<stanley_publisher>());
    rclcpp::shutdown();
    return 0;
}