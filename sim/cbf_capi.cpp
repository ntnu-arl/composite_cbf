// Minimal C API around CbfSafetyFilter so the Python simulation can drive the exact same core as the ROS node.

#include "composite_cbf/CbfSafetyFilter.hpp"

#include <cstring>
#include <vector>

#define CBF_API extern "C" __attribute__((visibility("default")))

namespace {
struct Handle {
    CbfSafetyFilter filter;
    CbfConfig cfg;
};
}

CBF_API void* cbf_create()
{
    auto* h = new Handle();
    h->filter.setConfig(h->cfg);
    return h;
}

CBF_API void cbf_destroy(void* handle)
{
    delete static_cast<Handle*>(handle);
}

// Set one parameter by its yaml name. Returns 1 if the name is known, 0 otherwise.
CBF_API int cbf_set_param(void* handle, const char* name, double value)
{
    auto* h = static_cast<Handle*>(handle);
    CbfConfig& c = h->cfg;
    const float v = static_cast<float>(value);
    struct Entry { const char* name; float* field; };
    const Entry entries[] = {
        {"epsilon", &c.epsilon}, {"gain", &c.gain}, {"power", &c.power}, {"sigma", &c.sigma},
        {"kappa", &c.kappa}, {"gamma", &c.gamma}, {"alpha", &c.alpha},
        {"lp_gain_in", &c.lp_gain_in}, {"lp_gain_out", &c.lp_gain_out},
        {"max_acc_xy", &c.max_acc_xy}, {"max_acc_z", &c.max_acc_z},
        {"max_vel_xy", &c.max_vel_xy}, {"max_vel_z", &c.max_vel_z},
        {"tau", &c.tau}, {"obs_to", &c.obs_to}, {"cmd_to", &c.cmd_to}, {"odom_to", &c.odom_to},
        {"rho", &c.rho},
        {"lidar_offset_x", &c.lidar_offset_x}, {"lidar_offset_y", &c.lidar_offset_y},
        {"lidar_offset_z", &c.lidar_offset_z},
        {"control_point_x", &c.control_point_x}, {"control_point_y", &c.control_point_y},
    };
    bool known = false;
    for (const auto& e : entries)
        if (std::strcmp(name, e.name) == 0) { *e.field = v; known = true; }
    if (std::strcmp(name, "planar") == 0) { c.planar = value != 0.0; known = true; }
    if (std::strcmp(name, "obs_stream_stop") == 0) { c.obs_stream_stop = value != 0.0; known = true; }
    if (std::strcmp(name, "input_mode") == 0)
    {
        c.input_mode = value != 0.0 ? CbfInputMode::VELOCITY : CbfInputMode::ACCELERATION;
        known = true;
    }
    if (known)
        h->filter.setConfig(c);
    return known ? 1 : 0;
}

CBF_API void cbf_set_cmd(void* handle, double vx, double vy, double vz, double wz, double ts)
{
    Eigen::Vector3f v(vx, vy, vz);
    static_cast<Handle*>(handle)->filter.setCmd(v, static_cast<float>(wz), ts);
}

CBF_API void cbf_set_vel(void* handle, double vx, double vy, double vz, double wz, double ts)
{
    Eigen::Vector3f v(vx, vy, vz);
    static_cast<Handle*>(handle)->filter.setVel(v, static_cast<float>(wz), ts);
}

// xyz: n consecutive (x, y, z) float triplets in the cloud frame
CBF_API void cbf_set_obstacles(void* handle, const float* xyz, int n, double ts)
{
    std::vector<Eigen::Vector3f> obs;
    obs.reserve(n > 0 ? n : 0);
    for (int i = 0; i < n; ++i)
        obs.emplace_back(xyz[3*i], xyz[3*i + 1], xyz[3*i + 2]);
    static_cast<Handle*>(handle)->filter.setObstacles(obs, ts);
}

// Runs one filter step. Writes the safe velocity to out[3] and returns the (popped) status flags.
CBF_API unsigned int cbf_apply(void* handle, double ts, float* out)
{
    auto* h = static_cast<Handle*>(handle);
    const Eigen::Vector3f u = h->filter.apply_filter(ts);
    out[0] = u.x(); out[1] = u.y(); out[2] = u.z();
    return h->filter.popStatus();
}
