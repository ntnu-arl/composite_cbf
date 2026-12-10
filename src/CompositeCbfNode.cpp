#include "composite_cbf/CompositeCbfNode.hpp"

#include <algorithm>
#include <cstring>
#include <stdexcept>

#include <tf2/exceptions.h>


using std::placeholders::_1;

CompositeCbfNode::CompositeCbfNode()
: rclcpp::Node("composite_cbf_node")
{
    _cbf = CbfSafetyFilter();

    // load config
    this->declare_parameter("input_mode", "acceleration");  // "acceleration" (multirotor) or "velocity" (ANYmal)
    this->declare_parameter("output_frame_viz", "");
    this->declare_parameter("frame_body", "");
    this->declare_parameter("ctrl_freq", 0.f);
    this->declare_parameter("epsilon", 0.f);
    this->declare_parameter("gain", 0.f);
    this->declare_parameter("power", 1.f);
    this->declare_parameter("sigma", 1.f);
    this->declare_parameter("kappa", 0.f);
    this->declare_parameter("gamma", 0.f);
    this->declare_parameter("alpha", 0.f);
    this->declare_parameter("lp_gain_in", 0.f);
    this->declare_parameter("lp_gain_out", 0.f);
    this->declare_parameter("max_acc_xy", 0.f);
    this->declare_parameter("max_acc_z", 0.f);
    this->declare_parameter("obs_to", 0.f);
    this->declare_parameter("cmd_to", 0.f);
    this->declare_parameter("rho", 1.f);
    this->declare_parameter("planar", false);
    this->declare_parameter("lidar_offset_x", 0.f);
    this->declare_parameter("lidar_offset_y", 0.f);
    this->declare_parameter("lidar_offset_z", 0.f);
    // velocity mode
    this->declare_parameter("tau", 0.3f);
    this->declare_parameter("max_vel_xy", 1.f);
    this->declare_parameter("max_vel_z", 0.f);
    this->declare_parameter("odom_to", 0.2f);
    this->declare_parameter("control_point_x", 0.f);
    this->declare_parameter("control_point_y", 0.f);
    this->declare_parameter("obs_stream_stop", false);

    std::string input_mode;
    this->get_parameter("input_mode", input_mode);
    if (input_mode == "velocity")
        _velocity_mode = true;
    else if (input_mode != "acceleration")
        throw std::invalid_argument("input_mode must be 'acceleration' or 'velocity', got '" + input_mode + "'");

    this->get_parameter("output_frame_viz", _frame_viz);
    this->get_parameter("frame_body", _frame_body);
    this->get_parameter("ctrl_freq", _ctrl_freq);

    CbfConfig cfg;
    cfg.input_mode = _velocity_mode ? CbfInputMode::VELOCITY : CbfInputMode::ACCELERATION;
    this->get_parameter("epsilon", cfg.epsilon);
    this->get_parameter("gain", cfg.gain);
    this->get_parameter("power", cfg.power);
    this->get_parameter("sigma", cfg.sigma);
    this->get_parameter("kappa", cfg.kappa);
    this->get_parameter("gamma", cfg.gamma);
    this->get_parameter("alpha", cfg.alpha);
    this->get_parameter("lp_gain_in", cfg.lp_gain_in);
    this->get_parameter("lp_gain_out", cfg.lp_gain_out);
    this->get_parameter("max_acc_xy", cfg.max_acc_xy);
    this->get_parameter("max_acc_z", cfg.max_acc_z);
    this->get_parameter("obs_to", cfg.obs_to);
    this->get_parameter("cmd_to", cfg.cmd_to);
    this->get_parameter("rho", cfg.rho);
    this->get_parameter("planar", cfg.planar);
    this->get_parameter("lidar_offset_x", cfg.lidar_offset_x);
    this->get_parameter("lidar_offset_y", cfg.lidar_offset_y);
    this->get_parameter("lidar_offset_z", cfg.lidar_offset_z);
    this->get_parameter("tau", cfg.tau);
    this->get_parameter("max_vel_xy", cfg.max_vel_xy);
    this->get_parameter("max_vel_z", cfg.max_vel_z);
    this->get_parameter("odom_to", cfg.odom_to);
    this->get_parameter("control_point_x", cfg.control_point_x);
    this->get_parameter("control_point_y", cfg.control_point_y);
    this->get_parameter("obs_stream_stop", cfg.obs_stream_stop);

    if (_velocity_mode && cfg.tau <= 0.f)
        throw std::invalid_argument("tau must be > 0 in velocity mode");
    if (!_velocity_mode && (cfg.control_point_x != 0.f || cfg.control_point_y != 0.f))
    {
        RCLCPP_WARN(get_logger(), "control_point is only supported in velocity mode - ignored");
        cfg.control_point_x = cfg.control_point_y = 0.f;
    }
    _cbf.setConfig(cfg);
    _lidar_offset_set = cfg.lidar_offset_x != 0.f || cfg.lidar_offset_y != 0.f || cfg.lidar_offset_z != 0.f;

    if (_velocity_mode)
    {
        RCLCPP_INFO(get_logger(), "velocity mode: tau=%.3f s, rho=%.3f, epsilon=%.3f m, control point (%.3f, %.3f) m, "
                    "planar=%s, obs_stream_stop=%s", cfg.tau, cfg.rho, cfg.epsilon, cfg.control_point_x,
                    cfg.control_point_y, cfg.planar ? "true" : "false", cfg.obs_stream_stop ? "true" : "false");
        if (_frame_body.empty())
            RCLCPP_WARN(get_logger(), "frame_body not set: the odometry twist is used as is and must be in the base frame");
    }
    else
        RCLCPP_INFO(get_logger(), "acceleration mode: rho=%.3f, epsilon=%.3f m", cfg.rho, cfg.epsilon);

    _tf_buffer = std::make_shared<tf2_ros::Buffer>(this->get_clock());
    _tf_listener = std::make_shared<tf2_ros::TransformListener>(*_tf_buffer);

    // sub & pub
    _command_pub_twist = this->create_publisher<geometry_msgs::msg::Twist>("~/safe_cmd_twist", 10);
    _command_pub_twist_stamped = this->create_publisher<geometry_msgs::msg::TwistStamped>("~/safe_cmd_twist_stamped", 10);
    if (!_velocity_mode)
        _command_pub_postarget = this->create_publisher<mavros_msgs::msg::PositionTarget>("~/safe_cmd_postarget", 10);
    _output_viz_pub = this->create_publisher<geometry_msgs::msg::TwistStamped>("~/output_viz", 10);
    _input_viz_pub = this->create_publisher<geometry_msgs::msg::TwistStamped>("~/input_viz", 10);

    _obstacle_sub = this->create_subscription<sensor_msgs::msg::PointCloud2>(
    "~/obstacles", rclcpp::SensorDataQoS(),
    std::bind(&CompositeCbfNode::obstacleCb, this, _1));
    // best effort subscriber: compatible with both reliable and best effort odometry publishers
    _odometry_sub = this->create_subscription<nav_msgs::msg::Odometry>(
    "~/odom", rclcpp::SensorDataQoS(), std::bind(&CompositeCbfNode::odometryCb, this, _1));
    _command_sub = this->create_subscription<geometry_msgs::msg::Twist>(
    "~/cmd_in", 10, std::bind(&CompositeCbfNode::commandCb, this, _1));
    _command_stamped_sub = this->create_subscription<geometry_msgs::msg::TwistStamped>(
    "~/cmd_in_stamped", 10, std::bind(&CompositeCbfNode::commandStampedCb, this, _1));

    // timer
    const auto period = std::chrono::duration<double>(1.0 / std::max(1.f, _ctrl_freq));

    _cmd_timer = this->create_wall_timer(
        std::chrono::duration_cast<std::chrono::milliseconds>(period),
        std::bind(&CompositeCbfNode::cmdTimerCb, this)
    );
}

void CompositeCbfNode::obstacleCb(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
{
    if (_lidar_offset_set && !_frame_body.empty() && msg->header.frame_id == _frame_body)
        RCLCPP_WARN_ONCE(get_logger(), "obstacle cloud is in '%s' but lidar_offset is non-zero: the offset is applied "
                         "on top, set it to 0 if the cloud is already in the body frame", _frame_body.c_str());

    // locate x, y, z (FLOAT32) by name
    int off[3] = {-1, -1, -1};
    for (const auto& field : msg->fields)
    {
        const int idx = field.name == "x" ? 0 : field.name == "y" ? 1 : field.name == "z" ? 2 : -1;
        if (idx >= 0 && field.datatype == sensor_msgs::msg::PointField::FLOAT32)
            off[idx] = static_cast<int>(field.offset);
    }
    if (off[0] < 0 || off[1] < 0 || off[2] < 0)
    {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "obstacle cloud has no FLOAT32 x/y/z fields, skipping");
        return;
    }

    const size_t nb_points = static_cast<size_t>(msg->height) * msg->width;
    const size_t point_step = msg->point_step;
    if (msg->data.size() < nb_points * point_step)
    {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "obstacle cloud data shorter than width*height*point_step, skipping");
        return;
    }
    const uint8_t* data_ptr = msg->data.data();

    std::vector<Eigen::Vector3f> obstacles;
    obstacles.reserve(nb_points);
    bool has_nan = false;
    for (size_t i=0; i<nb_points; ++i)
    {
        const uint8_t* point_ptr = data_ptr + i * point_step;
        float x, y, z;
        memcpy(&x, point_ptr + off[0], sizeof(float));
        memcpy(&y, point_ptr + off[1], sizeof(float));
        memcpy(&z, point_ptr + off[2], sizeof(float));

        Eigen::Vector3f v(x, y, z);
        if (v.hasNaN())
            has_nan = true;
        else
            obstacles.push_back(v);
    }
    if (has_nan)
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "NaN in input pointcloud, skipping these points");

    double now = rclcpp::Time(msg->header.stamp).seconds();
    _cbf.setObstacles(obstacles, now);
}

bool CompositeCbfNode::lookupOdomTransform(const std::string& child_frame)
{
    try
    {
        const auto tf = _tf_buffer->lookupTransform(_frame_body, child_frame, tf2::TimePointZero);
        const auto& q = tf.transform.rotation;
        const auto& t = tf.transform.translation;
        _R_body_child = Eigen::Quaternionf(q.w, q.x, q.y, q.z).normalized().toRotationMatrix();
        _t_body_child = Eigen::Vector3f(t.x, t.y, t.z);
        _odom_tf_child = child_frame;
        _odom_tf_ready = true;
        RCLCPP_INFO(get_logger(), "odometry twist: transforming '%s' -> '%s' (t = %.3f %.3f %.3f)",
                    child_frame.c_str(), _frame_body.c_str(), t.x, t.y, t.z);
        return true;
    }
    catch (const tf2::TransformException& e)
    {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "waiting for transform '%s' -> '%s': %s",
                             child_frame.c_str(), _frame_body.c_str(), e.what());
        return false;
    }
}

void CompositeCbfNode::odometryCb(const nav_msgs::msg::Odometry::ConstSharedPtr msg)
{
    // nav_msgs/Odometry twist is expressed in child_frame_id
    Eigen::Vector3f v(
        msg->twist.twist.linear.x,
        msg->twist.twist.linear.y,
        msg->twist.twist.linear.z
    );
    Eigen::Vector3f w(
        msg->twist.twist.angular.x,
        msg->twist.twist.angular.y,
        msg->twist.twist.angular.z
    );

    // rigid-body transform of the twist to the body frame origin:
    //   w_B = R w_C,   v_B = R v_C + w_B x (p_B - p_C) = R v_C - w_B x t_BC
    const std::string& child = msg->child_frame_id;
    if (!_frame_body.empty() && child != _frame_body)
    {
        if (child.empty())
            RCLCPP_WARN_ONCE(get_logger(), "odometry child_frame_id is empty: using the twist as is");
        else
        {
            if (!_odom_tf_ready || child != _odom_tf_child)
                if (!lookupOdomTransform(child))
                    return;  // no velocity until the transform is known (velocity mode then stops near obstacles)
            w = _R_body_child * w;
            v = _R_body_child * v - w.cross(_t_body_child);
        }
    }

    _cbf.setVel(v, w.z(), rclcpp::Time(this->now()).seconds());
}

void CompositeCbfNode::commandCb(const geometry_msgs::msg::Twist::ConstSharedPtr msg)
{
    handleCommand(*msg);
}

void CompositeCbfNode::commandStampedCb(const geometry_msgs::msg::TwistStamped::ConstSharedPtr msg)
{
    handleCommand(msg->twist);
}

void CompositeCbfNode::handleCommand(const geometry_msgs::msg::Twist& twist)
{
    Eigen::Vector3f setpoint(
        twist.linear.x,
        twist.linear.y,
        twist.linear.z
    );  // acceleration or velocity depending on input_mode, assumed to be body frame
    double now = rclcpp::Time(this->now()).seconds();
    _wz_des = twist.angular.z;
    _cbf.setCmd(setpoint, _wz_des, now);

    // publish viz input msg
    geometry_msgs::msg::TwistStamped msg_viz_in;
    msg_viz_in.header.stamp = this->now();
    msg_viz_in.header.frame_id = _frame_viz;
    msg_viz_in.twist.linear.x = setpoint(0);
    msg_viz_in.twist.linear.y = setpoint(1);
    msg_viz_in.twist.linear.z = setpoint(2);
    msg_viz_in.twist.angular.z = _wz_des;
    _input_viz_pub->publish(msg_viz_in);
}

void CompositeCbfNode::cmdTimerCb()
{
    // cbf filtering
    double now = rclcpp::Time(this->now()).seconds();
    Eigen::Vector3f sp = _cbf.apply_filter(now);

    // check status
    uint32_t status = _cbf.popStatus();  // this resets the status
    if (status & CBF_WARN_OBS_TIMEOUT)
        RCLCPP_WARN(get_logger(), "obstacle timeout - clearing buffer");
    if (status & CBF_WARN_CMD_TIMEOUT)
        RCLCPP_WARN(get_logger(), "input cmd timeout - defaulting to (0,0,0)");
    if (status & CBF_ERR_NAN_OUTPUT)
        RCLCPP_ERROR(get_logger(), "NaN detected in QP solution - defaulting to (0,0,0)");
    if (status & CBF_ERR_ODOM_TIMEOUT)
        RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 1000, "odometry timeout with obstacles present - commanding zero velocity");
    if (status & CBF_ERR_OBS_STREAM_LOST)
        RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 1000, "no obstacle message within obs_to - commanding zero velocity");

    // velocity mode: also stop the yaw rate whenever the filter falls back to a stop
    float wz = _wz_des;
    if (_velocity_mode)
    {
        if (status & CBF_WARN_CMD_TIMEOUT)
            _wz_des = 0.f;
        const uint32_t stop_flags = CBF_WARN_CMD_TIMEOUT | CBF_ERR_NAN_OUTPUT | CBF_ERR_ODOM_TIMEOUT | CBF_ERR_OBS_STREAM_LOST;
        wz = (status & stop_flags) ? 0.f : _wz_des;
    }

    // publish twist msg
    geometry_msgs::msg::Twist msg_safe_twist{};
    msg_safe_twist.linear.x = sp(0);
    msg_safe_twist.linear.y = sp(1);
    msg_safe_twist.linear.z = sp(2);
    msg_safe_twist.angular.z = wz;
    _command_pub_twist->publish(msg_safe_twist);

    // publish stamped twist msg and viz output msg
    geometry_msgs::msg::TwistStamped msg_viz_out;
    msg_viz_out.header.stamp = this->now();
    msg_viz_out.header.frame_id = _frame_viz;
    msg_viz_out.twist = msg_safe_twist;
    _command_pub_twist_stamped->publish(msg_viz_out);
    _output_viz_pub->publish(msg_viz_out);

    if (!_command_pub_postarget)
        return;

    // publish mavros msg (acceleration mode)
    mavros_msgs::msg::PositionTarget msg_safe_postarget;
    msg_safe_postarget.header.stamp = msg_viz_out.header.stamp;
    msg_safe_postarget.header.frame_id = _frame_viz;
    msg_safe_postarget.coordinate_frame = mavros_msgs::msg::PositionTarget::FRAME_BODY_NED;
    msg_safe_postarget.type_mask =
        mavros_msgs::msg::PositionTarget::IGNORE_PX |
        mavros_msgs::msg::PositionTarget::IGNORE_PY |
        mavros_msgs::msg::PositionTarget::IGNORE_PZ |
        mavros_msgs::msg::PositionTarget::IGNORE_VX |
        mavros_msgs::msg::PositionTarget::IGNORE_VY |
        mavros_msgs::msg::PositionTarget::IGNORE_VZ |
        mavros_msgs::msg::PositionTarget::IGNORE_YAW;
    msg_safe_postarget.acceleration_or_force.x = sp(0);
    msg_safe_postarget.acceleration_or_force.y = sp(1);
    msg_safe_postarget.acceleration_or_force.z = sp(2);
    msg_safe_postarget.yaw_rate = _wz_des;
    _command_pub_postarget->publish(msg_safe_postarget);
}

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<CompositeCbfNode>());
    rclcpp::shutdown();
    return 0;
}
