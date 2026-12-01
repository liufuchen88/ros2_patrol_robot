#ifndef NAV2_CUSTOM_CONTROLLER__NAV2_CUSTOM_CONTROLLER_HPP_
#define NAV2_CUSTOM_CONTROLLER__NAV2_CUSTOM_CONTROLLER_HPP_

#include <memory>
#include <string>
#include <vector>

#include "nav2_core/controller.hpp"
#include "rclcpp/rclcpp.hpp"
#include "nav2_util/robot_utils.hpp"
// 注意：代码中用到了 Costmap2D，需补全该头文件
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"
// 修正：拼写错误，应为 nav_msgs
#include "nav_msgs/msg/path.hpp"

namespace nav2_custom_controller {

class CustomController : public nav2_core::Controller {
public:
    CustomController() = default;
    ~CustomController() override = default;

    // 配置插件，由 Nav2 框架在加载时调用，传入 TF 缓冲和代价地图
    void configure(
        const rclcpp_lifecycle::LifecycleNode::WeakPtr &parent, std::string name,
        std::shared_ptr<tf2_ros::Buffer> tf,
        std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;

    // 生命周期管理函数
    void cleanup() override;
    void activate() override;
    void deactivate() override;

    // 核心方法：计算速度指令
    // 传入：当前机器人的位姿、当前速度、目标检查器（判断是否到达终点）
    // 返回：TwistStamped（包含线速度 x 和角速度 z）
    geometry_msgs::msg::TwistStamped
    computeVelocityCommands(const geometry_msgs::msg::PoseStamped &pose,
                            const geometry_msgs::msg::Twist &velocity,
                            nav2_core::GoalChecker *goal_checker) override;

    // 接收全局规划器传递过来的全局路径
    void setPlan(const nav_msgs::msg::Path &path) override; // 修正了拼写

    // 设置速度限制（可选实现）
    void setSpeedLimit(const double &speed_limit,
                       const bool &percentage) override;

protected:
    // 存储插件名称
    std::string plugin_name_;
    // 存储坐标变换缓存指针，可用于查询坐标关系
    std::shared_ptr<tf2_ros::Buffer> tf_;
    // 存储代价地图的 ROS 节点封装
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
    // 存储节点指针（用于打印日志、获取参数等）
    nav2_util::LifecycleNode::SharedPtr node_;
    // 存储底层全局代价地图（用于查询障碍物代价值）
    nav2_costmap_2d::Costmap2D *costmap_;
    // 存储 setPlan 提供的全局路径
    nav_msgs::msg::Path global_plan_; // 修正了拼写
    
    // 参数：最大线速度角速度
    double max_angular_speed_;
    double max_linear_speed_;

    // 辅助函数：获取路径中距离当前点最近的点
    geometry_msgs::msg::PoseStamped
    getNearestTargetPose(const geometry_msgs::msg::PoseStamped &current_pose);
    
    // 辅助函数：计算目标点方向和当前朝向的角度差
    double
    calculateAngleDifference(const geometry_msgs::msg::PoseStamped &current_pose,
                             const geometry_msgs::msg::PoseStamped &target_pose);
};

}  // namespace nav2_custom_controller

#endif  // NAV2_CUSTOM_CONTROLLER__NAV2_CUSTOM_CONTROLLER_HPP_