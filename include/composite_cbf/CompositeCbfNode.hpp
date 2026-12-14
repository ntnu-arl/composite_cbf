#pragma once

#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <mavros_msgs/msg/position_target.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "composite_cbf/CbfSafetyFilter.hpp"


class CompositeCbfNode : public rclcpp::Node
{
public:
    CompositeCbfNode();

private:
    void obstacleCb(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg);
    void odometryCb(const nav_msgs::msg::Odometry::ConstSharedPtr msg);
    void commandCb(const geometry_msgs::msg::Twist::ConstSharedPtr msg);
    void commandStampedCb(const geometry_msgs::msg::TwistStamped::ConstSharedPtr msg);
    void handleCommand(const geometry_msgs::msg::Twist& twist);
    void cmdTimerCb();
    bool lookupOdomTransform(const std::string& child_frame);
    void publishDebug(uint32_t status, bool cmd_fresh, const Eigen::Vector3f& out, float wz_out, double now);

    CbfSafetyFilter _cbf;
    bool _velocity_mode = false;

    std::string _frame_viz;    // frame_id of the published stamped messages
    std::string _frame_body;   // frame the odometry twist is transformed into ("" = use the twist as is)
    float _ctrl_freq;
    float _wz_des = 0.f;
    float _cmd_to = 0.f;        // [s] command timeout (cfg.cmd_to)
    double _t_last_cmd = -1.0;  // receive time of the last nominal command, < 0: none yet
    double _t_last_odom = -1.0; // receive times of the last odometry / obstacle message, < 0: none yet
    double _t_last_obs = -1.0;
    Eigen::Vector3f _cmd_last = Eigen::Vector3f::Zero();   // last nominal command (unfiltered) and measured
    Eigen::Vector3f _vel_meas = Eigen::Vector3f::Zero();   // velocity in the body frame, for ~/debug
    float _wz_meas = 0.f;
    bool _lidar_offset_set = false;

    // static transform odometry child frame -> body frame, looked up once
    std::shared_ptr<tf2_ros::Buffer> _tf_buffer;
    std::shared_ptr<tf2_ros::TransformListener> _tf_listener;
    bool _odom_tf_ready = false;
    std::string _odom_tf_child;
    Eigen::Matrix3f _R_body_child = Eigen::Matrix3f::Identity();
    Eigen::Vector3f _t_body_child = Eigen::Vector3f::Zero();

    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr _obstacle_sub;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr _odometry_sub;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr _command_sub;
    rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr _command_stamped_sub;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr _command_pub_twist;
    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr _command_pub_twist_stamped;
    rclcpp::Publisher<mavros_msgs::msg::PositionTarget>::SharedPtr _command_pub_postarget;  // acceleration mode only
    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr _output_viz_pub;
    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr _input_viz_pub;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr _debug_pub;  // filter internals, see publishDebug
    rclcpp::TimerBase::SharedPtr _cmd_timer;
};
