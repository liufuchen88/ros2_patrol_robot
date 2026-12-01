#include "nav2_custom_controller/custom_controller.hpp"
#include <chrono>
#include <iostream>
#include <memory>
#include <string>
#include <thread>

// 包含参数声明的头文件
#include "nav2_util/node_utils.hpp"

// 包含参数声明的头文件
// 💡 新增：包含计算欧式距离的头文件
#include "nav2_util/geometry_utils.hpp"

#include "nav2_core/exceptions.hpp"

namespace nav2_custom_controller {

// 1. 插件配置函数
void CustomController::configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr &parent, std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) {
    
    node_ = parent.lock();
    costmap_ros_ = costmap_ros;
    tf_ = tf;
    plugin_name_ = name;

    // 声明并获取参数，设置最大线速度和最大角速度
    // 默认最大线速度为 0.1 m/s，角速度为 1.0 rad/s
    nav2_util::declare_parameter_if_not_declared(
        node_, plugin_name_ + ".max_linear_speed", rclcpp::ParameterValue(0.1));
    node_->get_parameter(plugin_name_ + ".max_linear_speed", max_linear_speed_);

    nav2_util::declare_parameter_if_not_declared(
        node_, plugin_name_ + ".max_angular_speed", rclcpp::ParameterValue(1.0));
    node_->get_parameter(plugin_name_ + ".max_angular_speed", max_angular_speed_);
}

// 2. 生命周期管理函数（目前仅打印日志）
void CustomController::cleanup() {
    RCLCPP_INFO(node_->get_logger(),
                "清理控制器: %s 类型为 nav2_custom_controller::CustomController",
                plugin_name_.c_str());
}

void CustomController::activate() {
    RCLCPP_INFO(node_->get_logger(),
                "激活控制器: %s 类型为 nav2_custom_controller::CustomController",
                plugin_name_.c_str());
}

void CustomController::deactivate() {
    RCLCPP_INFO(node_->get_logger(),
                "停用控制器: %s 类型为 nav2_custom_controller::CustomController",
                plugin_name_.c_str());
}

// 3. 核心方法：计算并返回速度指令
geometry_msgs::msg::TwistStamped CustomController::computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped &pose,
    const geometry_msgs::msg::Twist &, nav2_core::GoalChecker *) {

    // 1. 检查路径是否为空
    if (global_plan_.poses.empty()) {
        throw nav2_core::PlannerException("收到长度为零的路径");
    }

    // 2. 将机器人当前姿态转换到全局计划坐标系中
    // 因为控制器接收到的 pose 可能是 odom 坐标系，而路径是 map 坐标系，需要转换
    geometry_msgs::msg::PoseStamped pose_in_globalframe;
    if (!nav2_util::transformPoseInTargetFrame(
            pose, pose_in_globalframe, *tf_, global_plan_.header.frame_id, 0.1)) {
        throw nav2_core::PlannerException("无法将机器人姿态转换为全局计划的坐标系");
    }

    // 3. 获取最近的目标点和计算角度差
    auto target_pose = getNearestTargetPose(pose_in_globalframe);
    auto angle_diff = calculateAngleDifference(pose_in_globalframe, target_pose);

    // 4. 根据角度差计算线速度和角速度
    geometry_msgs::msg::TwistStamped cmd_vel;
    cmd_vel.header.frame_id = pose_in_globalframe.header.frame_id;
    cmd_vel.header.stamp = node_->get_clock()->now();

    // 根据角度差计算速度，角度差大于 0.3 (即 M_PI/10.0 约 18 度) 则原地旋转，否则直行
    if (fabs(angle_diff) > M_PI / 10.0) {
        cmd_vel.twist.linear.x = 0.0;
        // 原地旋转：速度大小固定为最大角速度，方向由 angle_diff 决定（正数左转，负数右转）
        cmd_vel.twist.angular.z = fabs(angle_diff) / angle_diff * max_angular_speed_;
    } else {
        // 直行：角度偏差不大时，全速前进，不转向
        cmd_vel.twist.linear.x = max_linear_speed_;
        cmd_vel.twist.angular.z = 0.0;
    }

    RCLCPP_INFO(node_->get_logger(), "控制器: %s 发送速度(%f,%f)",
                plugin_name_.c_str(), cmd_vel.twist.linear.x,
                cmd_vel.twist.angular.z);
                
    return cmd_vel;
}

// 4. 速度限制接口（目前未实现具体逻辑）
void CustomController::setSpeedLimit(const double &speed_limit,
                                     const bool &percentage) {
    (void)percentage;
    (void)speed_limit;
}

// 5. 接收全局规划路径
void CustomController::setPlan(const nav_msgs::msg::Path &path) { // 修正了拼写
    global_plan_ = path;
}

// 6. 辅助函数：获取距离当前位置最近的目标点
geometry_msgs::msg::PoseStamped CustomController::getNearestTargetPose(
    const geometry_msgs::msg::PoseStamped &current_pose) {
    
    // 1. 遍历路径获取路径中距离当前点最近的索引，存储到 nearest_pose_index
    using nav2_util::geometry_utils::euclidean_distance;
    int nearest_pose_index = 0;
    double min_dist = euclidean_distance(current_pose, global_plan_.poses.at(0));
    
    for (unsigned int i = 1; i < global_plan_.poses.size(); i++) {
        double dist = euclidean_distance(current_pose, global_plan_.poses.at(i));
        if (dist < min_dist) {
            nearest_pose_index = i;
            min_dist = dist;
        }
    }

    // 2. 从路径中擦除头部到最近点的路径
    // 把机器人已经走过（或者距离当前位置之前）的点全部删掉，防止控制器“回头看”
    global_plan_.poses.erase(std::begin(global_plan_.poses),
                             std::begin(global_plan_.poses) + nearest_pose_index);

    // 3. 如果只有一个点则直接返回，否则返回最近点的下一个点
    if (global_plan_.poses.size() == 1) {
        return global_plan_.poses.at(0);
    }
    return global_plan_.poses.at(1); 
    
    // return current_pose; // 注意：这行代码永远不会执行到，是截图里的多余代码，建议删除
}

// 7. 辅助函数：计算目标点与当前位置的角度差
double CustomController::calculateAngleDifference(
    const geometry_msgs::msg::PoseStamped &current_pose,
    const geometry_msgs::msg::PoseStamped &target_pose) {

    // 计算当前姿态与目标姿态之间的角度差

    // 1. 获取当前角度
    float current_robot_yaw = tf2::getYaw(current_pose.pose.orientation);

    // 2. 获取目标点朝向
    float target_angle =
        std::atan2(target_pose.pose.position.y - current_pose.pose.position.y,
                   target_pose.pose.position.x - current_pose.pose.position.x);

    // 3. 计算角度差，并转换到 -M_PI 到 M_PI 之间
    double angle_diff = target_angle - current_robot_yaw;
    if (angle_diff < -M_PI) {
        angle_diff += 2.0 * M_PI;
    } else if (angle_diff > M_PI) {
        angle_diff -= 2.0 * M_PI;
    }
    
    return angle_diff;
}

}  // namespace nav2_custom_controller

// 8. 插件导出宏
#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(nav2_custom_controller::CustomController, nav2_core::Controller)