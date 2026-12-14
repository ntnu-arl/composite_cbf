#pragma once

#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>
#include <Eigen/Dense>


enum CbfStatus : uint32_t {
    CBF_OK                   = 0,
    CBF_WARN_OBS_TIMEOUT     = 1u << 0,
    CBF_WARN_CMD_TIMEOUT     = 1u << 1,
    CBF_ERR_NAN_OUTPUT       = 1u << 2,
    CBF_ERR_ODOM_TIMEOUT     = 1u << 3,  // velocity mode only
    CBF_ERR_OBS_STREAM_LOST  = 1u << 4,  // velocity mode with obs_stream_stop only
};

enum class CbfInputMode : uint8_t {
    ACCELERATION,  // input / output are body accelerations (multirotors, original formulation)
    VELOCITY,      // input / output are body velocities (velocity-commanded robots, e.g. ANYmal)
};

struct CbfConfig {
    CbfInputMode input_mode = CbfInputMode::ACCELERATION;

    // composite CBF
    float epsilon = 0.7f;
    float gain = 2.5f;
    float power = 1.f;
    float sigma = 1.f;
    float kappa = 70.f;
    float gamma = 40.f;
    float alpha = 2.f;
    float rho = 1.f;

    // filtering and limits
    float lp_gain_in = 0.4f;
    float lp_gain_out = 0.6f;
    float max_acc_xy = 3.f;
    float max_acc_z = 3.f;
    float obs_to = 1.f;
    float cmd_to = 1.f;

    // geometry (both modes)
    bool planar = false;          // project obstacles / velocities / commands on the xy plane
    float lidar_offset_x = 0.f;   // origin of the obstacle cloud frame in the base frame (pure translation)
    float lidar_offset_y = 0.f;
    float lidar_offset_z = 0.f;

    // velocity mode only
    float tau = 0.3f;             // time constant of the velocity tracking (first-order lag model)
    float max_vel_xy = 1.f;
    float max_vel_z = 0.f;
    float odom_to = 0.2f;
    float control_point_x = 0.f;  // centre of the safety circle in the base frame
    float control_point_y = 0.f;
    bool obs_stream_stop = false; // command zero velocity if no obstacle message arrived within obs_to
};

// What the filter did in the last apply_filter() call, for logging. NaN: not computed in that call.
enum class CbfBranch : uint8_t {
    PASS_THROUGH = 0,  // no obstacles: command passed through (clamped)
    FILTERED = 1,      // composite CBF-QP evaluated (the correction may still be zero: see eta)
    STOP_OBS_LOST = 2, // velocity mode: no obstacle message within obs_to (obs_stream_stop)
    STOP_ODOM = 3,     // velocity mode: obstacles present but odometry stale
};

struct CbfDebug {
    static constexpr float nan = std::numeric_limits<float>::quiet_NaN();
    CbfBranch branch = CbfBranch::PASS_THROUGH;
    int n_obs = 0;            // obstacle points used
    float d_min = nan;        // [m] distance from the control point to the nearest obstacle (planar if planar)
    float h = nan;            // composite barrier value (>= 0: safe set)
    float lf_h = nan;         // L_f h
    float lg_h_norm = nan;    // |L_g h|
    float eta = nan;          // QP multiplier: > 0 when the filter modifies the command
    Eigen::Vector3f vel = Eigen::Vector3f::Constant(nan);       // velocity used (control point in velocity mode)
    Eigen::Vector3f vel_des = Eigen::Vector3f::Constant(nan);   // desired velocity (control point), velocity mode
    Eigen::Vector3f acc_nom = Eigen::Vector3f::Constant(nan);   // nominal (virtual) acceleration
    Eigen::Vector3f acc_safe = Eigen::Vector3f::Constant(nan);  // safe (virtual) acceleration, clamped
    Eigen::Vector3f out_raw = Eigen::Vector3f::Constant(nan);   // output before the output low-pass
};

/*
 * Composite CBF safety filter.
 *
 * ACCELERATION mode (original formulation): double integrator p_dot = -v, v_dot = a with acceleration input;
 * the robust composite CBF-QP is solved analytically for the safe acceleration.
 *
 * VELOCITY mode: obstacles are expressed relative to a control point c fixed in the base frame,
 *      q_i = p_i + t_lidar - c,      v_c = v + w x c   (w: yaw rate)
 * and the robot's velocity tracking is modelled as a first-order lag, v_c_dot = (u_c - v_c) / tau =: a.
 * The acceleration a is the virtual input of the same second-order robust composite CBF:
 *      a_nom  = (v_des + w_des x c - v_c) / tau
 *      a_safe = a_nom + eta * Lg_h
 *      u      = v_c + tau * a_safe - w_des x c      (base velocity command)
 * The yaw rate is not filtered. Model mismatch is covered by the robust term rho.
 */
class CbfSafetyFilter
{
public:
    CbfSafetyFilter() = default;
    ~CbfSafetyFilter() = default;

    void setConfig(const CbfConfig& c) { _cfg = c; }
    const CbfConfig& config() const { return _cfg; }

    // returns the safe body acceleration (ACCELERATION mode) or body velocity (VELOCITY mode)
    Eigen::Vector3f& apply_filter(double ts_now);

    // desired body acceleration / velocity and yaw rate (the yaw rate is passed through unfiltered)
    void setCmd(const Eigen::Vector3f& body_setpoint, float yaw_rate, double ts);
    // obstacle points in the cloud frame (shifted by lidar_offset into the base frame)
    void setObstacles(const std::vector<Eigen::Vector3f>& obstacles, double ts);
    // measured body velocity and yaw rate (base frame)
    void setVel(const Eigen::Vector3f& body_vel, float yaw_rate, double ts);

    // pop (get and reset) status
    uint32_t popStatus();

    // internals of the last apply_filter() call
    const CbfDebug& debug() const { return _dbg; }

private:
    Eigen::Vector3f& applyAcceleration();
    Eigen::Vector3f& applyVelocity(double ts_now);
    // robust composite CBF-QP: acceleration correction for nominal acceleration acc_nom at velocity vel
    Eigen::Vector3f cbfCorrection(const Eigen::Vector3f& vel, const Eigen::Vector3f& acc_nom);

    void timeoutObstacles(double ts_now);
    void timeoutCmd(double ts_now);
    bool odomTimedOut(double ts_now) const;
    bool obsStreamLost(double ts_now) const;

    double _ts_obs = 0.;
    double _ts_cmd = 0.;
    double _ts_odom = 0.;
    bool _obs_received = false;
    bool _odom_received = false;
    std::vector<Eigen::Vector3f> _obstacles;   // base frame, relative to the control point
    Eigen::Vector3f _body_velocity = Eigen::Vector3f(0,0,0);
    float _yaw_rate = 0.f;
    float _yaw_rate_des = 0.f;

    Eigen::Vector3f _filtered_input = Eigen::Vector3f(0,0,0);
    Eigen::Vector3f _filtered_ouput = Eigen::Vector3f(0,0,0);

    CbfConfig _cfg;

    std::vector<float> _nu1_gamma;  // stored in class to avoid reallocating at each filter loop

    uint32_t _status{CBF_OK};
    CbfDebug _dbg;
    void setStatus(uint32_t flag);

    void clampAccSetpoint(Eigen::Vector3f& acceleration_setpoint);
    void clampVelSetpoint(Eigen::Vector3f& velocity_setpoint);
    void projectPlanar(Eigen::Vector3f& v) const;
    Eigen::Vector3f controlPointVel(float yaw_rate) const;  // w x c
    float saturate(float x);
    float saturateDerivative(float x);
    float kappaFunction(float h, float alpha);

    float class_k_fun(float h);
    float class_k_fun_grad(float h);
};
