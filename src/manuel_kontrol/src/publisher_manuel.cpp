    // ROS 2 and message includes
    #include <rclcpp/rclcpp.hpp>
    #include <geometry_msgs/msg/twist.hpp>

// SFML for keyboard state
#include <SFML/Window.hpp>

#include <chrono>
#include <utility>

using namespace std::chrono_literals;

// Returns {linear_x, angular_z} based on WASD keyboard state.
// W=+1, S=-1 for linear.x; A=-1, D=+1 for angular.z
bool previus=0;
bool otonom=0;
static std::pair<float, float> keyboard_input()
{
        float linear_x = 0.0f;
        float angular_z = 0.0f;

        const bool up    = sf::Keyboard::isKeyPressed(sf::Keyboard::W);
        const bool down  = sf::Keyboard::isKeyPressed(sf::Keyboard::S);
        const bool left  = sf::Keyboard::isKeyPressed(sf::Keyboard::A);
        const bool right = sf::Keyboard::isKeyPressed(sf::Keyboard::D);
        ;
        if(sf::Keyboard::isKeyPressed(sf::Keyboard::X)){
            if(!previus){
                previus=1;
                otonom=otonom^sf::Keyboard::isKeyPressed(sf::Keyboard::X);
            }
        }
        else 
            previus=0;
        

        if (up)   linear_x += 1.0f;
        if (down) linear_x -= 1.0f;
        if (left)  angular_z += 1.0f;
        if (right) angular_z +=  -1.0f;
        if (otonom) {linear_x = 1.5f; angular_z = 1.5f;}
        return {linear_x, angular_z};
}

class Manuel : public rclcpp::Node
{
public:
    Manuel()
    : Node("manuel")
    {
        publisher_ = this->create_publisher<geometry_msgs::msg::Twist>(
            "turtle1/cmd_vel", 10);
        timer_ = this->create_wall_timer(
            63ms, std::bind(&Manuel::timer_callback, this));
    }

private:
    void timer_callback()
    {
        geometry_msgs::msg::Twist msg;
        auto [lin, ang] = keyboard_input();
        msg.linear.x = lin;
        msg.angular.z = ang;

        RCLCPP_INFO(this->get_logger(), "Publishing Twist: linear.x=%.1f angular.z=%.1f", lin, ang);
        publisher_->publish(msg);
    }

    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr publisher_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<Manuel>());
    rclcpp::shutdown();
    return 0;
}