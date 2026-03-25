#include <memory>
#include <chrono>
#include <thread>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

using namespace std::chrono_literals;

class NavigationClient : public rclcpp::Node
{
public:
    using NavigateToPose = nav2_msgs::action::NavigateToPose;
    using GoalHandleNav = rclcpp_action::ClientGoalHandle<NavigateToPose>;

    NavigationClient() : Node("cpp_navigator")
    {
        // 1. 初始化 Action Client (用于发送导航目标)
        client_ptr_ = rclcpp_action::create_client<NavigateToPose>(
            this,
            "navigate_to_pose");

        // 2. 初始化 Publisher (用于发布初始位姿)
        initial_pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
            "initialpose", 10);
            
        // 等待 Action Server 上线
        this->wait_for_action_server();
    }

    // 设置初始位姿 (对应 Python 的 setInitialPose)
    void set_initial_pose(double x, double y, double yaw)
    {
        auto msg = geometry_msgs::msg::PoseWithCovarianceStamped();
        msg.header.frame_id = "map";
        msg.header.stamp = this->get_clock()->now();
        msg.pose.pose.position.x = x;
        msg.pose.pose.position.y = y;
        msg.pose.pose.orientation = create_quaternion(yaw);
        
        // 设置协方差 (表示我们对位置的确信度)
        msg.pose.covariance[0] = 0.25;
        msg.pose.covariance[7] = 0.25;
        msg.pose.covariance[35] = 0.068;

        RCLCPP_INFO(this->get_logger(), "正在发布初始位姿...");
        initial_pose_pub_->publish(msg);
        
        // 给一点时间让 AMCL 接收消息
        std::this_thread::sleep_for(2s);
    }

    // 发送目标点并等待结果 (阻塞式，对应 Python 的 goToPose + isTaskComplete)
    bool go_to_pose(double x, double y, double yaw)
    {
        auto goal_msg = NavigateToPose::Goal();
        goal_msg.pose.header.frame_id = "map";
        goal_msg.pose.header.stamp = this->get_clock()->now();
        goal_msg.pose.pose.position.x = x;
        goal_msg.pose.pose.position.y = y;
        goal_msg.pose.pose.orientation = create_quaternion(yaw);

        RCLCPP_INFO(this->get_logger(), "正在前往目标: x=%.2f, y=%.2f", x, y);

        auto send_goal_options = rclcpp_action::Client<NavigateToPose>::SendGoalOptions();
        
        // 发送目标
        auto future_goal_handle = client_ptr_->async_send_goal(goal_msg, send_goal_options);

        // 等待服务器接收目标
        if (rclcpp::spin_until_future_complete(this->get_node_base_interface(), future_goal_handle) !=
            rclcpp::FutureReturnCode::SUCCESS)
        {
            RCLCPP_ERROR(this->get_logger(), "发送目标失败");
            return false;
        }

        auto goal_handle = future_goal_handle.get();
        if (!goal_handle) {
            RCLCPP_ERROR(this->get_logger(), "目标被服务器拒绝");
            return false;
        }

        // 等待执行结果
        auto result_future = client_ptr_->async_get_result(goal_handle);

        RCLCPP_INFO(this->get_logger(), "正在导航中...");
        
        // 阻塞直到任务完成
        if (rclcpp::spin_until_future_complete(this->get_node_base_interface(), result_future) !=
            rclcpp::FutureReturnCode::SUCCESS)
        {
            RCLCPP_ERROR(this->get_logger(), "等待结果超时或失败");
            return false;
        }

        auto result = result_future.get();
        if (result.code == rclcpp_action::ResultCode::SUCCEEDED) {
            RCLCPP_INFO(this->get_logger(), "导航成功到达！");
            return true;
        } else {
            RCLCPP_ERROR(this->get_logger(), "导航失败或被取消");
            return false;
        }
    }

private:
    rclcpp_action::Client<NavigateToPose>::SharedPtr client_ptr_;
    rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_pose_pub_;

    void wait_for_action_server()
    {
        RCLCPP_INFO(this->get_logger(), "等待导航 Action Server 上线...");
        if (!client_ptr_->wait_for_action_server(std::chrono::seconds(10))) {
            RCLCPP_ERROR(this->get_logger(), "Action Server 未上线，请检查 nav2 是否启动");
            throw std::runtime_error("Action server not available");
        }
        RCLCPP_INFO(this->get_logger(), "Nav2 Action Server 已连接");
    }

    // 辅助函数：欧拉角转四元数
    geometry_msgs::msg::Quaternion create_quaternion(double yaw)
    {
        tf2::Quaternion q;
        q.setRPY(0, 0, yaw);
        return tf2::toMsg(q);
    }
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);

    try {
        auto navigator = std::make_shared<NavigationClient>();

        // 1. 设置初始位置 (0, 0, 0)
        // 注意：如果你在 launch 文件中已经开启了 set_initial_pose，这一步其实可以省略
        // 但为了代码完整性保留
        navigator->set_initial_pose(0.0, 0.0, 0.0);

        // 2. 前往 A 点 (x=2.0, y=1.0, yaw=1.57)
        if (navigator->go_to_pose(2.0, 1.0, 1.57)) {
            RCLCPP_INFO(rclcpp::get_logger("main"), "任务 A 完成，准备前往任务 B");
        } else {
            RCLCPP_ERROR(rclcpp::get_logger("main"), "任务 A 失败，终止");
            rclcpp::shutdown();
            return 1;
        }

        // 3. 前往 B 点 (x=0.5, y=-1.0, yaw=0.0)
        // 可以增加一点延时
        std::this_thread::sleep_for(1s);
        
        if (navigator->go_to_pose(0.5, -1.0, 0.0)) {
            RCLCPP_INFO(rclcpp::get_logger("main"), "所有任务完成！");
        } else {
            RCLCPP_ERROR(rclcpp::get_logger("main"), "任务 B 失败");
        }

    } catch (const std::exception &e) {
        RCLCPP_ERROR(rclcpp::get_logger("main"), "发生异常: %s", e.what());
    }

    rclcpp::shutdown();
    return 0;
}
