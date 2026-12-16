#pragma once

#include "controller.hpp"
#include "runtime_profile.hpp"

#include <algorithm>
#include <array>
#include <cmath>

namespace ae352_tuning {
using Controller = ae352::Controller<double>;

constexpr double PI = 3.14159265358979323846;
constexpr double DEFAULT_CLIMB_MAX = 1.409521484375;
constexpr double DEFAULT_AUTOLAND_V = 36.0;
constexpr double AUTOLAND_SETTLE_S = 1.0;
constexpr double AUTOLAND_GROUND_RAMP_S = 0.8;
constexpr double AUTOLAND_ESC_CUTOFF = 0.20;

constexpr std::array<std::array<double, 3>, 3> ALT_ANCHORS{{
    {{4.0846801809771325, 2.5592154639969715, 0.28065513951436977}},
    ae352::constants::K_ALT,
    {{15.446722934306264, 5.324045148614647, 0.14458608796153738}},
}};

constexpr std::array<std::array<double, 3>, 3> ROLL_ANCHORS{{
    {{8.88892960214366, 3.5510806981814786, 0.08019541002689905}},
    ae352::constants::K_ROLL,
    {{32.63877579057197, 7.87414468471745, 0.16593774953323662}},
}};

constexpr std::array<std::array<double, 3>, 3> PITCH_ANCHORS{{
    {{9.012079365100982, 3.4561187369898194, 0.07723406447284142}},
    ae352::constants::K_PITCH,
    {{32.93381083804109, 7.75402182938071, 0.1669048751920816}},
}};

constexpr std::array<std::array<double, 3>, 3> YAW_ANCHORS{{
    {{1.5239711669007647, 1.8472554170528865, 0.11657489117849171}},
    ae352::constants::K_YAW,
    {{6.007940723203323, 3.6156354620970252, 0.0878823714436808}},
}};

inline double clamp_finite(double value, double lo, double hi, double fallback)
{
    if (!std::isfinite(value)) {
        return fallback;
    }
    return std::clamp(value, lo, hi);
}

inline std::array<double, 3> interpolate_anchor(
    const std::array<std::array<double, 3>, 3> &anchors, double alpha)
{
    const double a = clamp_finite(alpha, 0.0, 1.0, 0.5);
    const std::array<double, 3> &lo = (a <= 0.5) ? anchors[0] : anchors[1];
    const std::array<double, 3> &hi = (a <= 0.5) ? anchors[1] : anchors[2];
    const double t = (a <= 0.5) ? (2.0 * a) : (2.0 * (a - 0.5));
    return {
        (1.0 - t) * lo[0] + t * hi[0],
        (1.0 - t) * lo[1] + t * hi[1],
        (1.0 - t) * lo[2] + t * hi[2],
    };
}

struct RuntimeTuning {
    double alpha_roll{0.5};
    double alpha_pitch{0.5};
    double alpha_yaw{0.5};
    double alpha_alt{0.5};
    double xy_max_m_s{3.0};
    double climb_max_m_s{DEFAULT_CLIMB_MAX};
    double yaw_max_rad_s{ae352::constants::YAW_RATE_MAX};
    double tilt_max_rad{ae352::constants::TILT_MAX};
    double autoland_v{DEFAULT_AUTOLAND_V};

    std::array<double, 3> k_alt{ae352::constants::K_ALT};
    std::array<double, 3> k_roll{ae352::constants::K_ROLL};
    std::array<double, 3> k_pitch{ae352::constants::K_PITCH};
    std::array<double, 3> k_yaw{ae352::constants::K_YAW};
    bool nominal_inner{true};

    static RuntimeTuning defaults()
    {
        return RuntimeTuning{};
    }

    static RuntimeTuning defaults_for(const RuntimeProfile *profile)
    {
        if (!profile || !profile->loaded) {
            return RuntimeTuning{};
        }
        return resolve(
            0.5, 0.5, 0.5, 0.5,
            profile->pilot_xy_speed,
            profile->pilot_climb_speed,
            profile->yaw_rate_max * 180.0 / PI,
            profile->tilt_max * 180.0 / PI,
            profile->autoland_v_default,
            profile);
    }

    static RuntimeTuning resolve(double a_roll, double a_pitch, double a_yaw, double a_alt,
                                 double xy_max, double climb_max, double yaw_deg_s, double tilt_deg,
                                 double autoland_volts = DEFAULT_AUTOLAND_V,
                                 const RuntimeProfile *profile = nullptr)
    {
        const bool use_prof = (profile != nullptr && profile->loaded);
        RuntimeTuning out;
        out.alpha_roll = clamp_finite(a_roll, 0.0, 1.0, 0.5);
        out.alpha_pitch = clamp_finite(a_pitch, 0.0, 1.0, 0.5);
        out.alpha_yaw = clamp_finite(a_yaw, 0.0, 1.0, 0.5);
        out.alpha_alt = clamp_finite(a_alt, 0.0, 1.0, 0.5);
        out.xy_max_m_s = clamp_finite(xy_max, 0.5, 5.0, use_prof ? profile->pilot_xy_speed : 3.0);
        out.climb_max_m_s = clamp_finite(climb_max, 0.1, 2.0, use_prof ? profile->pilot_climb_speed : DEFAULT_CLIMB_MAX);
        out.autoland_v = clamp_finite(autoland_volts, 0.0, 48.0, use_prof ? profile->autoland_v_default : DEFAULT_AUTOLAND_V);

        const double base_yaw_max = use_prof ? profile->yaw_rate_max : ae352::constants::YAW_RATE_MAX;
        const double base_tilt_max = use_prof ? profile->tilt_max : ae352::constants::TILT_MAX;
        const double def_yaw_deg = base_yaw_max * 180.0 / PI;
        const double def_tilt_deg = base_tilt_max * 180.0 / PI;
        if (std::isfinite(yaw_deg_s) && std::abs(yaw_deg_s - def_yaw_deg) <= 1e-4) {
            out.yaw_max_rad_s = base_yaw_max;
        } else {
            out.yaw_max_rad_s = clamp_finite(yaw_deg_s, 5.0, 45.0, def_yaw_deg) * PI / 180.0;
        }
        if (std::isfinite(tilt_deg) && std::abs(tilt_deg - def_tilt_deg) <= 1e-4) {
            out.tilt_max_rad = base_tilt_max;
        } else {
            out.tilt_max_rad = clamp_finite(tilt_deg, 5.0, 30.0, def_tilt_deg) * PI / 180.0;
        }
        const double base_climb_max = use_prof ? profile->pilot_climb_speed : DEFAULT_CLIMB_MAX;
        if (std::abs(out.climb_max_m_s - base_climb_max) <= 1e-5) {
            out.climb_max_m_s = base_climb_max;
        }

        out.nominal_inner =
            !use_prof &&
            std::abs(out.alpha_roll - 0.5) <= 1e-9 &&
            std::abs(out.alpha_pitch - 0.5) <= 1e-9 &&
            std::abs(out.alpha_yaw - 0.5) <= 1e-9 &&
            std::abs(out.alpha_alt - 0.5) <= 1e-9 &&
            out.yaw_max_rad_s == ae352::constants::YAW_RATE_MAX &&
            out.tilt_max_rad == ae352::constants::TILT_MAX;

        if (use_prof) {
            out.k_alt = interpolate_anchor(profile->anchors[0], out.alpha_alt);
            out.k_roll = interpolate_anchor(profile->anchors[1], out.alpha_roll);
            out.k_pitch = interpolate_anchor(profile->anchors[2], out.alpha_pitch);
            out.k_yaw = interpolate_anchor(profile->anchors[3], out.alpha_yaw);
        } else if (!out.nominal_inner) {
            out.k_roll = interpolate_anchor(ROLL_ANCHORS, out.alpha_roll);
            out.k_pitch = interpolate_anchor(PITCH_ANCHORS, out.alpha_pitch);
            out.k_yaw = interpolate_anchor(YAW_ANCHORS, out.alpha_yaw);
            out.k_alt = interpolate_anchor(ALT_ANCHORS, out.alpha_alt);
        }
        return out;
    }
};

inline Controller::Result manual_controller_block_tuned(
    const Controller::Command &cmd, bool armed, const Controller::State &s,
    double voltage, const Controller::Axis &estimate, const RuntimeTuning &tuning,
    double dt = ae352::constants::DT, const RuntimeProfile *profile = nullptr,
    std::array<double, PROFILE_MAX_ROTORS> *throttles_16 = nullptr)
{
    const bool use_prof = (profile != nullptr && profile->loaded);
    if (tuning.nominal_inner && !use_prof) {
        return Controller::manual_controller_block(cmd, armed, s, voltage, estimate, dt);
    }
    if (!armed) {
        if (throttles_16) {
            throttles_16->fill(0.0);
        }
        return {};
    }
    using namespace ae352::constants;
    const double g = use_prof ? profile->g : G;
    const double kp_pos = use_prof ? profile->kp_pos : KP_POS;
    const double kd_pos = use_prof ? profile->kd_pos : KD_POS;
    const double mass = use_prof ? profile->mass : MASS;
    const double ixx = use_prof ? profile->ixx : IXX;
    const double iyy = use_prof ? profile->iyy : IYY;
    const double izz = use_prof ? profile->izz : IZZ;
    const double tau_act = use_prof ? profile->tau_act : TAU_ACT;

    Controller::Waypoint w;
    w.ax = kp_pos * (cmd[0] - s[0]) + kd_pos * (cmd[3] - s[6]);
    w.ay = kp_pos * (cmd[1] - s[1]) + kd_pos * (cmd[4] - s[7]);
    const double c = std::cos(s[5]), sn = std::sin(s[5]);
    w.pitch = w.raw_pitch = -(w.ax * c + w.ay * sn) / g;
    w.roll = w.raw_roll = (-w.ax * sn + w.ay * c) / g;
    w.tilt = std::hypot(w.roll, w.pitch);
    if (w.tilt > tuning.tilt_max_rad) {
        const double scale = tuning.tilt_max_rad / w.tilt;
        w.roll *= scale;
        w.pitch *= scale;
    }

    Controller::Result out;
    out.waypoint = w;
    const double period = 2.0 * PI;
    double yaw = std::fmod(cmd[3 + 2] - s[5] + PI, period);
    if (yaw < 0.0) {
        yaw += period;
    }
    out.yaw_error = yaw - PI;
    const double limit = tuning.yaw_max_rad_s * tuning.k_yaw[1] / std::max(tuning.k_yaw[0], 1e-6);
    out.yaw_limited = std::clamp(out.yaw_error, -limit, limit);
    const Controller::Axis errors{cmd[2] - s[2], w.roll - s[3], w.pitch - s[4], out.yaw_limited};
    const Controller::Axis rates{s[8], s[9], s[10], s[11]};
    const std::array<std::array<double, 3>, 4> gains{tuning.k_alt, tuning.k_roll, tuning.k_pitch, tuning.k_yaw};
    for (size_t i = 0; i < errors.size(); ++i) {
        out.control[i] = gains[i][0] * errors[i] - gains[i][1] * rates[i] - gains[i][2] * estimate[i];
    }
    out.cos_tilt = std::cos(s[3]) * std::cos(s[4]);
    out.tilt_factor = std::max(0.5, out.cos_tilt);
    out.thrust = mass * (g - out.control[0]) / out.tilt_factor;
    out.effective = out.control;
    const double vertical = std::max(0.0, out.thrust);
    out.effective[0] = g - vertical * out.tilt_factor / mass;
    out.decay = std::exp(-dt / std::max(tau_act, 1e-4));
    for (size_t i = 0; i < errors.size(); ++i) {
        out.estimate[i] = out.decay * estimate[i] + (1.0 - out.decay) * out.effective[i];
    }
    out.wrench = {vertical, ixx * out.control[1], iyy * out.control[2], izz * out.control[3]};
    if (use_prof) {
        std::array<double, PROFILE_MAX_ROTORS> thr16{}, tmin16{};
        allocate_profile_wrench(*profile, out.wrench, voltage, thr16, tmin16,
                                out.allocation.collective, out.allocation.rp_scale, out.allocation.yaw_scale);
        const size_t ncopy = std::min(size_t(profile->n_rotors), size_t(ae352::constants::N_ROTORS));
        for (size_t i = 0; i < ncopy; ++i) {
            out.allocation.throttle[i] = thr16[i];
            out.allocation.tmin[i] = tmin16[i];
        }
        if (throttles_16) {
            *throttles_16 = thr16;
        }
    } else {
        out.allocation = Controller::allocation_matrix(out.wrench, voltage);
    }
    return out;
}

struct AutoLandState {
    bool active{false};
    bool done{false};
    double elapsed_s{0.0};
    double z_ref{0.0};
    double ground_t{-1.0};

    void reset()
    {
        active = false;
        done = false;
        elapsed_s = 0.0;
        z_ref = 0.0;
        ground_t = -1.0;
    }
};

inline Controller::Result manual_controller_block_supervised(
    const Controller::Command &cmd, bool armed, const Controller::State &s,
    double voltage, double trigger_voltage, const Controller::Axis &estimate,
    const RuntimeTuning &tuning, AutoLandState &autoland,
    double dt = ae352::constants::DT, const RuntimeProfile *profile = nullptr,
    std::array<double, PROFILE_MAX_ROTORS> *throttles_16 = nullptr)
{
    const bool use_prof = (profile != nullptr && profile->loaded);
    if (!armed) {
        autoland.reset();
        if (throttles_16) {
            throttles_16->fill(0.0);
        }
        return {};
    }
    if (!autoland.active && tuning.autoland_v > 0.0 &&
        trigger_voltage > 0.0 && trigger_voltage <= tuning.autoland_v) {
        autoland.active = true;
        autoland.done = false;
        autoland.elapsed_s = 0.0;
        autoland.z_ref = std::min(0.0, s[2]);
        autoland.ground_t = -1.0;
    }
    if (!autoland.active) {
        return manual_controller_block_tuned(cmd, armed, s, voltage, estimate, tuning, dt, profile, throttles_16);
    }
    if (autoland.done) {
        if (throttles_16) {
            throttles_16->fill(0.0);
        }
        return {};
    }

    using namespace ae352::constants;
    const double g = use_prof ? profile->g : G;
    const double mass = use_prof ? profile->mass : MASS;
    const double ixx = use_prof ? profile->ixx : IXX;
    const double iyy = use_prof ? profile->iyy : IYY;
    const double izz = use_prof ? profile->izz : IZZ;
    const double tau_act = use_prof ? profile->tau_act : TAU_ACT;
    const size_t n_rot = use_prof ? size_t(profile->n_rotors) : size_t(ae352::constants::N_ROTORS);

    Controller::Result out;
    const double u_p = tuning.k_roll[0] * (-s[3]) - tuning.k_roll[1] * s[9] - tuning.k_roll[2] * estimate[1];
    const double u_q = tuning.k_pitch[0] * (-s[4]) - tuning.k_pitch[1] * s[10] - tuning.k_pitch[2] * estimate[2];
    const double u_r = -tuning.k_yaw[1] * s[11] - tuning.k_yaw[2] * estimate[3];

    out.cos_tilt = std::cos(s[3]) * std::cos(s[4]);
    out.tilt_factor = std::max(0.5, out.cos_tilt);
    const double z_eff = std::min(0.0, s[2]);
    if (autoland.elapsed_s >= AUTOLAND_SETTLE_S) {
        autoland.z_ref = std::min(0.0, autoland.z_ref + std::max(tuning.climb_max_m_s, 0.1) * dt);
        if (autoland.ground_t < 0.0) {
            if ((z_eff >= -0.15 && s[8] >= -0.1) ||
                (autoland.z_ref >= 0.0 && z_eff >= -0.30 && std::abs(s[8]) < 0.45)) {
                autoland.ground_t = autoland.elapsed_s;
            }
        }
    }
    const double ramp_frac = (autoland.ground_t >= 0.0)
        ? std::clamp(1.0 - (autoland.elapsed_s - autoland.ground_t) / AUTOLAND_GROUND_RAMP_S, 0.0, 1.0)
        : 1.0;
    double u_z = tuning.k_alt[0] * (autoland.z_ref - z_eff) - tuning.k_alt[1] * s[8] - tuning.k_alt[2] * estimate[0];
    if (autoland.ground_t >= 0.0 || z_eff >= -0.25 || autoland.z_ref >= -0.15) {
        u_z = std::max(0.0, u_z);
    }
    out.thrust = (mass * (g - u_z) * ramp_frac) / out.tilt_factor;
    const double vertical = std::max(0.0, out.thrust);

    out.control = {u_z, u_p, u_q, u_r};
    out.effective = {g - (vertical * out.tilt_factor) / mass, u_p, u_q, u_r};
    out.decay = std::exp(-dt / std::max(tau_act, 1e-4));
    for (size_t i = 0; i < out.estimate.size(); ++i) {
        out.estimate[i] = out.decay * estimate[i] + (1.0 - out.decay) * out.effective[i];
    }
    out.wrench = {vertical, ixx * u_p, iyy * u_q, izz * u_r};
    double floor_total = 0.0;
    double max_thr = 0.0;
    if (use_prof) {
        std::array<double, PROFILE_MAX_ROTORS> thr16{}, tmin16{};
        allocate_profile_wrench(*profile, out.wrench, voltage, thr16, tmin16,
                                out.allocation.collective, out.allocation.rp_scale, out.allocation.yaw_scale);
        for (size_t i = 0; i < n_rot; ++i) {
            floor_total += tmin16[i];
        }
        if (vertical < floor_total && floor_total > 0.0) {
            const double scale_below = std::clamp(vertical / floor_total, 0.0, 1.0);
            for (size_t i = 0; i < n_rot; ++i) {
                thr16[i] *= scale_below;
            }
        }
        for (size_t i = 0; i < n_rot; ++i) {
            max_thr = std::max(max_thr, thr16[i]);
            if (i < out.allocation.throttle.size()) {
                out.allocation.throttle[i] = thr16[i];
            }
        }
        if (throttles_16) {
            *throttles_16 = thr16;
        }
    } else {
        out.allocation = Controller::allocation_matrix(out.wrench, voltage);
        for (double t : out.allocation.tmin) {
            floor_total += t;
        }
        if (vertical < floor_total && floor_total > 0.0) {
            const double scale_below = std::clamp(vertical / floor_total, 0.0, 1.0);
            for (double &thr : out.allocation.throttle) {
                thr *= scale_below;
            }
        }
        for (double thr : out.allocation.throttle) {
            max_thr = std::max(max_thr, thr);
        }
    }
    if (autoland.ground_t >= 0.0 && (ramp_frac <= 0.0 || max_thr < AUTOLAND_ESC_CUTOFF)) {
        autoland.done = true;
        if (throttles_16) {
            throttles_16->fill(0.0);
        }
        return {};
    }
    autoland.elapsed_s += dt;
    return out;
}
}
