#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <fstream>
#include <string>
#include <sstream>
#include <vector>
#include <queue>
#include <chrono>

using NavigateToPose = nav2_msgs::action::NavigateToPose;
using GoalHandleNavigateToPose = rclcpp_action::ClientGoalHandle<NavigateToPose>;

class NavigateClient : public rclcpp::Node {
public:
    NavigateClient() : Node("navigate_client") {
        this->client_ptr = rclcpp_action::create_client<NavigateToPose>(
            this,
            "navigate_to_pose"
        );
        
        load_goals_from_file("goals.txt");

        this->timer = this->create_wall_timer(
            std::chrono::seconds(1),
            std::bind(&NavigateClient::check_and_send_next_goal, this));
    }

private:
    rclcpp_action::Client<NavigateToPose>::SharedPtr client_ptr;
    rclcpp::TimerBase::SharedPtr timer;
    std::queue<geometry_msgs::msg::PoseStamped> goal_queue;

    void load_goals_from_file(const std::string& filename) {
        std::ifstream points(filename);
        std::string coords;

        if (!points.is_open()) {
            RCLCPP_ERROR(this->get_logger(), "Failed to open goal file: %s", filename.c_str());
            return;
        }

        while (getline(points, coords)) {
            std::stringstream stream(coords);
            std::vector<double> coordList;
            std::string temp;

            while (getline(stream, temp, ' ')) {
                try {
                    coordList.push_back(std::stod(temp));
                } catch (const std::exception& e) {
                    RCLCPP_WARN(this->get_logger(), "Invalid coordinate format: %s. Skipping line.", temp.c_str());
                    coordList.clear();
                    break;
                }
            }
            
            if (coordList.size() < 4) {
                RCLCPP_WARN(this->get_logger(), "Goal line incomplete (need X Y Z W): %s. Skipping.", coords.c_str());
                continue;
            }

            geometry_msgs::msg::PoseStamped new_goal;
            new_goal.pose.position.x = coordList[0];
            new_goal.pose.position.y = coordList[1];
            new_goal.pose.position.z = coordList[2]; // Using Z from file
            
            // Nav2 requires an orientation (usually a quaternion)
            new_goal.pose.orientation.x = 0.0;
            new_goal.pose.orientation.y = 0.0;
            new_goal.pose.orientation.z = coordList[3]; // Assuming Z component of orientation
            new_goal.pose.orientation.w = coordList[4]; // Assuming W component of orientation

            new_goal.header.frame_id = "map";
            new_goal.header.stamp = this->now();

            goal_queue.push(new_goal);
            RCLCPP_INFO(this->get_logger(), "Loaded goal: (%.2f, %.2f)", new_goal.pose.position.x, new_goal.pose.position.y);
        }
        RCLCPP_INFO(this->get_logger(), "Total goals loaded: %zu", goal_queue.size());
    }

    void check_and_send_next_goal() {
        this->timer->cancel(); // Cancel the initial check timer

        if (goal_queue.empty()) {
            RCLCPP_INFO(this->get_logger(), "All goals completed or no goals loaded. Shutting down.");
            rclcpp::shutdown();
            return;
        }

        if (!this->client_ptr->wait_for_action_server(std::chrono::seconds(10))) {
            RCLCPP_ERROR(this->get_logger(), "Action server not available after waiting");
            rclcpp::shutdown();
            return;
        }

        geometry_msgs::msg::PoseStamped next_pose = goal_queue.front();
        goal_queue.pop();

        RCLCPP_INFO(this->get_logger(), "Sending goal: (%.2f, %.2f)", next_pose.pose.position.x, next_pose.pose.position.y);

        auto goal_msg = NavigateToPose::Goal();
        goal_msg.pose = next_pose;

        auto send_goal_options = rclcpp_action::Client<NavigateToPose>::SendGoalOptions();
        send_goal_options.goal_response_callback = 
            std::bind(&NavigateClient::goal_response_callback, this, std::placeholders::_1);
        send_goal_options.feedback_callback = 
            std::bind(&NavigateClient::feedback_callback, this, std::placeholders::_1, std::placeholders::_2);
        send_goal_options.result_callback = 
            std::bind(&NavigateClient::result_callback, this, std::placeholders::_1);

        this->client_ptr->async_send_goal(goal_msg, send_goal_options);
    }

    void goal_response_callback(const GoalHandleNavigateToPose::SharedPtr & goal_handle) {
        if (!goal_handle) {
            RCLCPP_ERROR(this->get_logger(), "Goal was rejected by server");
        } else {
            RCLCPP_INFO(this->get_logger(), "Goal accepted by server, waiting for result...");
        }
    }

    void feedback_callback(GoalHandleNavigateToPose::SharedPtr, const std::shared_ptr<const NavigateToPose::Feedback> feedback) {
        RCLCPP_INFO(this->get_logger(), "Distance remaining: %f meters", feedback->distance_remaining);
    }

    void result_callback(const GoalHandleNavigateToPose::WrappedResult & result) {
        switch (result.code) {
            case rclcpp_action::ResultCode::SUCCEEDED:
                RCLCPP_INFO(this->get_logger(), "Goal SUCCEEDED! Moving to next point.");
                break;
            case rclcpp_action::ResultCode::ABORTED:
                RCLCPP_ERROR(this->get_logger(), "Goal ABORTED! Moving to next point.");
                break;
            case rclcpp_action::ResultCode::CANCELED:
                RCLCPP_WARN(this->get_logger(), "Goal CANCELED! Moving to next point.");
                break;
            default:
                RCLCPP_ERROR(this->get_logger(), "Unknown result code! Moving to next point.");
                break;
        }
        
        check_and_send_next_goal();
    }
};

int main(int argc, char * argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<NavigateClient>()); 
    return 0;
}