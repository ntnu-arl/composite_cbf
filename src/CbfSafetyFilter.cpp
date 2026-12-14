#include "composite_cbf/CbfSafetyFilter.hpp"

#include <algorithm>


uint32_t CbfSafetyFilter::popStatus() {
    uint32_t tmp = _status;
    _status = CBF_OK;
    return tmp;
}

void CbfSafetyFilter::setStatus(uint32_t flag) {
    _status |= flag;
}

void CbfSafetyFilter::timeoutObstacles(double ts_now)
{
    if (_obstacles.size() && std::abs(_ts_obs - ts_now) > _cfg.obs_to)
    {
        _obstacles.clear();
        setStatus(CBF_WARN_OBS_TIMEOUT);
    }
}

void CbfSafetyFilter::setObstacles(const std::vector<Eigen::Vector3f>& obstacles, double ts)
{
    // cloud frame -> base frame -> relative to the control point (pure translation, axes aligned)
    Eigen::Vector3f shift(_cfg.lidar_offset_x, _cfg.lidar_offset_y, _cfg.lidar_offset_z);
    if (_cfg.input_mode == CbfInputMode::VELOCITY)
        shift -= Eigen::Vector3f(_cfg.control_point_x, _cfg.control_point_y, 0.f);

    _ts_obs = ts;
    _obs_received = true;
    _obstacles.clear();
    _obstacles.reserve(obstacles.size());
    for (const auto& o : obstacles)
    {
        Eigen::Vector3f q = o + shift;
        projectPlanar(q);
        _obstacles.push_back(q);
    }
}

void CbfSafetyFilter::timeoutCmd(double ts_now)
{
    if ((!_filtered_input.isZero() || _yaw_rate_des != 0.f) && std::abs(_ts_cmd - ts_now) > _cfg.cmd_to)
    {
        _filtered_input.setZero();
        _yaw_rate_des = 0.f;
        setStatus(CBF_WARN_CMD_TIMEOUT);
    }
}

void CbfSafetyFilter::setCmd(const Eigen::Vector3f& body_setpoint, float yaw_rate, double ts)
{
    _ts_cmd = ts;
    _filtered_input = (1.f - _cfg.lp_gain_in) * _filtered_input + _cfg.lp_gain_in * body_setpoint;
    _yaw_rate_des = yaw_rate;  // not low-passed: must match the yaw rate actually sent to the robot
}

void CbfSafetyFilter::setVel(const Eigen::Vector3f& body_vel, float yaw_rate, double ts)
{
    _body_velocity = body_vel;
    _yaw_rate = yaw_rate;
    _ts_odom = ts;
    _odom_received = true;
}

bool CbfSafetyFilter::odomTimedOut(double ts_now) const
{
    return !_odom_received || std::abs(_ts_odom - ts_now) > _cfg.odom_to;
}

bool CbfSafetyFilter::obsStreamLost(double ts_now) const
{
    return !_obs_received || std::abs(_ts_obs - ts_now) > _cfg.obs_to;
}

Eigen::Vector3f CbfSafetyFilter::controlPointVel(float yaw_rate) const
{
    // (0, 0, w) x (cx, cy, 0)
    return Eigen::Vector3f(-yaw_rate * _cfg.control_point_y, yaw_rate * _cfg.control_point_x, 0.f);
}

float CbfSafetyFilter::class_k_fun(float h) {
    float sq_term = std::pow(h, 2) + std::pow(_cfg.sigma, 2);
    float exp = (_cfg.power - 1.0) / 2.0;
    return _cfg.gain * h * std::pow(sq_term, exp);
}

float CbfSafetyFilter::class_k_fun_grad(float h) {
    float sq_term = std::pow(h, 2) + std::pow(_cfg.sigma, 2);
    float term1_exp = (_cfg.power - 3.0) / 2.0;
    float term1 = std::pow(sq_term, term1_exp);
    float term2 = _cfg.power * std::pow(h, 2) + _cfg.sigma * _cfg.sigma;
    return _cfg.gain * term1 * term2;
}



Eigen::Vector3f& CbfSafetyFilter::apply_filter(double ts_now)
{
    _dbg = CbfDebug{};

    // timeout old inputs
    timeoutCmd(ts_now);
    timeoutObstacles(ts_now);

    if (_cfg.input_mode == CbfInputMode::VELOCITY)
        return applyVelocity(ts_now);
    return applyAcceleration();
}

Eigen::Vector3f& CbfSafetyFilter::applyAcceleration()
{
    // pass through if no obstacles are recorded
    if (_obstacles.empty())
        return _filtered_input;

    Eigen::Vector3f vel = _body_velocity;
    Eigen::Vector3f body_acc = _filtered_input;
    projectPlanar(vel);
    projectPlanar(body_acc);

    _dbg.branch = CbfBranch::FILTERED;
    _dbg.vel = vel;
    _dbg.acc_nom = body_acc;
    Eigen::Vector3f unfiltered_ouput = body_acc + cbfCorrection(vel, body_acc);

    // clamp and low pass acceleration output
    clampAccSetpoint(unfiltered_ouput);
    _dbg.acc_safe = unfiltered_ouput;
    _dbg.out_raw = unfiltered_ouput;
    _filtered_ouput = (1.f - _cfg.lp_gain_out) * _filtered_ouput + _cfg.lp_gain_out * unfiltered_ouput;

    if (_filtered_ouput.hasNaN())
    {
        _filtered_ouput.setZero();
        setStatus(CBF_ERR_NAN_OUTPUT);
    }

    return _filtered_ouput;
}

Eigen::Vector3f& CbfSafetyFilter::applyVelocity(double ts_now)
{
    Eigen::Vector3f vel_des = _filtered_input;
    Eigen::Vector3f vel = _body_velocity;
    projectPlanar(vel_des);
    projectPlanar(vel);

    // optional fail-safe: no obstacle data (as opposed to no obstacles) -> stop
    if (_cfg.obs_stream_stop && obsStreamLost(ts_now))
    {
        _dbg.branch = CbfBranch::STOP_OBS_LOST;
        _filtered_ouput.setZero();
        setStatus(CBF_ERR_OBS_STREAM_LOST);
        return _filtered_ouput;
    }

    // pass through if no obstacles are recorded
    // (the output low-pass state is kept in sync so that it does not jump when obstacles appear)
    if (_obstacles.empty())
    {
        clampVelSetpoint(vel_des);
        _filtered_ouput = vel_des;
        return _filtered_ouput;
    }

    // the virtual acceleration input requires a fresh velocity estimate: stop if it is missing
    if (odomTimedOut(ts_now))
    {
        _dbg.branch = CbfBranch::STOP_ODOM;
        _dbg.n_obs = static_cast<int>(_obstacles.size());
        _filtered_ouput.setZero();
        setStatus(CBF_ERR_ODOM_TIMEOUT);
        return _filtered_ouput;
    }

    // move to the control point: v_c = v + w x c
    const Eigen::Vector3f cp_shift_des = controlPointVel(_yaw_rate_des);
    vel += controlPointVel(_yaw_rate);
    vel_des += cp_shift_des;

    // nominal virtual acceleration from the desired velocity (first-order lag model)
    const float tau = std::max(_cfg.tau, 1e-3f);
    const Eigen::Vector3f acc_nom = (vel_des - vel) / tau;

    _dbg.branch = CbfBranch::FILTERED;
    _dbg.vel = vel;
    _dbg.vel_des = vel_des;
    _dbg.acc_nom = acc_nom;
    Eigen::Vector3f safe_acc = acc_nom + cbfCorrection(vel, acc_nom);
    clampAccSetpoint(safe_acc);
    _dbg.acc_safe = safe_acc;

    // map the safe virtual acceleration back to a control point velocity, then to the base command
    Eigen::Vector3f unfiltered_ouput = vel + tau * safe_acc - cp_shift_des;
    projectPlanar(unfiltered_ouput);

    // clamp and low pass velocity output
    clampVelSetpoint(unfiltered_ouput);
    _dbg.out_raw = unfiltered_ouput;
    _filtered_ouput = (1.f - _cfg.lp_gain_out) * _filtered_ouput + _cfg.lp_gain_out * unfiltered_ouput;

    if (_filtered_ouput.hasNaN())
    {
        _filtered_ouput.setZero();
        setStatus(CBF_ERR_NAN_OUTPUT);
    }

    return _filtered_ouput;
}

Eigen::Vector3f CbfSafetyFilter::cbfCorrection(const Eigen::Vector3f& vel, const Eigen::Vector3f& body_acc)
{
    const size_t n = _obstacles.size();
    _dbg.n_obs = static_cast<int>(n);
    float d2_min = std::numeric_limits<float>::infinity();
    for (const auto& o : _obstacles)
        d2_min = std::min(d2_min, o.squaredNorm());
    _dbg.d_min = std::sqrt(d2_min);

    // composite collision CBF
    // nu1_i
    _nu1_gamma.clear();
    for (size_t i = 0; i < n; i++)
    {
        float nu_i0 = std::pow(_obstacles[i].norm(), 2) - (_cfg.epsilon * _cfg.epsilon);
        float Lf_nu_i0 = -2.f * _obstacles[i].dot(vel);
        _nu1_gamma.push_back((Lf_nu_i0 + class_k_fun( nu_i0)) / _cfg.gamma);
        // TODO compute tanh(nu1/gamma) only once and store to class array intead of nu1
    }

    // h(x)
    float exp_sum = 0.f;
    for (size_t i = 0; i < n; i++)
        exp_sum += exp(-_cfg.kappa * saturate(_nu1_gamma[i]));
    float h = -(_cfg.gamma / _cfg.kappa) * logf(exp_sum);

    // L_{f}h(x)
    float Lf_h = 0.f;
    for (size_t i = 0; i < n; i++)
    {
        float nu_i0 = std::pow(_obstacles[i].norm(), 2) - (_cfg.epsilon * _cfg.epsilon); // TODO: avoid recomputing this term
        float Lf_nu_i1 = 2.f * (vel - class_k_fun_grad(nu_i0) * _obstacles[i]).dot(vel);
        float lambda_i = exp(-_cfg.kappa * saturate(_nu1_gamma[i])) * saturateDerivative(_nu1_gamma[i]);
        Lf_h += lambda_i * Lf_nu_i1;
    }
    Lf_h /= exp_sum;

    // L_{g}h(x)
    Eigen::Vector3f Lg_h(0.f, 0.f, 0.f);
    for (size_t i = 0; i < n; i++)
    {
        Eigen::Vector3f Lg_nu_i1 = -2.f * _obstacles[i];
        float lambda_i = exp(-_cfg.kappa * saturate(_nu1_gamma[i])) * saturateDerivative(_nu1_gamma[i]);
        Lg_h += lambda_i * Lg_nu_i1;
    }
    Lg_h /= exp_sum;

    // L_{g}h(x) * u, u = k_n(x) = a
    float Lg_h_u = Lg_h.dot(body_acc);

    // analytical QP solution from: https://arxiv.org/abs/2206.03568
    float eta = 0.f;
    float Lg_h_mag2 = std::pow(Lg_h.norm(), 2);
    if (Lg_h_mag2 > 1e-5f)
    {
        float rho = _cfg.rho * (Lg_h.norm() + Lg_h_mag2);
        eta = -(Lf_h + Lg_h_u + _cfg.alpha*h - rho) / Lg_h_mag2;
    }
    _dbg.h = h;
    _dbg.lf_h = Lf_h;
    _dbg.lg_h_norm = std::sqrt(Lg_h_mag2);
    _dbg.eta = eta > 0.f ? eta : 0.f;

    return (eta > 0.f ? eta : 0.f) * Lg_h;
}

void CbfSafetyFilter::clampAccSetpoint(Eigen::Vector3f& acc) {
    acc(0) = std::min(std::max(acc(0), -_cfg.max_acc_xy), _cfg.max_acc_xy);
    acc(1) = std::min(std::max(acc(1), -_cfg.max_acc_xy), _cfg.max_acc_xy);
    acc(2) = std::min(std::max(acc(2), -_cfg.max_acc_z), _cfg.max_acc_z);
}

void CbfSafetyFilter::clampVelSetpoint(Eigen::Vector3f& vel) {
    vel(0) = std::min(std::max(vel(0), -_cfg.max_vel_xy), _cfg.max_vel_xy);
    vel(1) = std::min(std::max(vel(1), -_cfg.max_vel_xy), _cfg.max_vel_xy);
    vel(2) = std::min(std::max(vel(2), -_cfg.max_vel_z), _cfg.max_vel_z);
}

void CbfSafetyFilter::projectPlanar(Eigen::Vector3f& v) const {
    if (_cfg.planar)
        v.z() = 0.f;
}

float CbfSafetyFilter::saturate(float x) {
    return std::tanh(x);
}

float CbfSafetyFilter::saturateDerivative(float x) {
    float th = std::tanh(x);
    return 1.f - (th * th);
}

float CbfSafetyFilter::kappaFunction(float h, float alpha) {
    float a = alpha;
    float b = 1.f / alpha;
    if (h >= 0.f) {
        return alpha * h;
    }
    else {
        return a * b * ( h / (b + std::abs(h)) );
    }
}
