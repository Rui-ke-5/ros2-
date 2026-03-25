#include <memory>
#include <chrono>
#include <functional>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"

using std::placeholders::_1;
using std::placeholders::_2;

class SimpleNavigator : public rclcpp::Node
{
public:
    using NavigateToPose = nav2_msgs::action::NavigateToPose;
    using GoalHandleNav = rclcpp_action::ClientGoalHandle<NavigateToPose>;

    SimpleNavigator() : Node("simple_navigator")
    {
        // 1. 初始化 Action Client
        client_ptr_ = rclcpp_action::create_client<NavigateToPose>(
            this,
            "navigate_to_pose");

        // 2. 初始化 Subscriber
        // 【重要】我们监听 "/my_goal" 而不是 "/goal_pose"，避免和 Nav2 默认行为冲突
        goal_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
            "/my_goal", 
            10, 
            std::bind(&SimpleNavigator::goal_callback, this, _1));

        RCLCPP_INFO(this->get_logger(), "单点导航节点已启动！");
        RCLCPP_INFO(this->get_logger(), "请在 RViz 中将 '2D Goal Pose' 的话题修改为 '/my_goal'");
    }

private:
    rclcpp_action::Client<NavigateToPose>::SharedPtr client_ptr_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
    GoalHandleNav::SharedPtr current_goal_handle_; // 保存当前句柄，用于取消旧任务

    // 回调函数：一收到 RViz 的点，就触发
    void goal_callback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
    {
        RCLCPP_INFO(this->get_logger(), "收到新目标: (%.2f, %.2f)", 
            msg->pose.position.x, msg->pose.position.y);

        // 检查 Action Server 是否在线
        if (!client_ptr_->wait_for_action_server(std::chrono::seconds(2))) {
            RCLCPP_ERROR(this->get_logger(), "Nav2 Action Server 未就绪，忽略该指令");
            return;
        }

        // 构建目标消息
        auto goal_msg = NavigateToPose::Goal();
        goal_msg.pose = *msg; // 直接透传 RViz 的位姿

        // 设置回调选项
        auto send_goal_options = rclcpp_action::Client<NavigateToPose>::SendGoalOptions();
        
        // 结果回调：告诉我们任务是成功了还是失败了
        send_goal_options.result_callback = 
            std::bind(&SimpleNavigator::result_callback, this, _1);

        // 发送目标 (异步，不阻塞)
        // Nav2 默认会自动抢占（Preempt），即新目标会自动覆盖旧目标，不需要手动取消
        auto future_goal_handle = client_ptr_->async_send_goal(goal_msg, send_goal_options);
    }

    // 任务完成时的回调
    void result_callback(const GoalHandleNav::WrappedResult & result)
    {
        switch (result.code) {
            case rclcpp_action::ResultCode::SUCCEEDED:
                RCLCPP_INFO(this->get_logger(), ">>> 成功到达目的地！");
                break;
            case rclcpp_action::ResultCode::ABORTED:
                RCLCPP_ERROR(this->get_logger(), ">>> 导航异常中止");
                break;
            case rclcpp_action::ResultCode::CANCELED:
                RCLCPP_WARN(this->get_logger(), ">>> 导航被取消 (可能是收到了新目标)");
                break;
            default:
                RCLCPP_ERROR(this->get_logger(), ">>> 未知结果代码");
                break;
        }
    }
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<SimpleNavigator>();
    // 只要节点活着，就一直在这个循环里等待回调
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
