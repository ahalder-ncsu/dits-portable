#pragma once

#include "controller_constants.hpp"

#include <algorithm>
#include <array>
#include <cmath>

namespace ae352 {
template<class Real>
struct Controller {
    // NED position and velocity, Euler roll/pitch/yaw, FRD body rates.
    using State = std::array<Real, 12>;
    // NED x/y/z, NED vx/vy, yaw in radians.
    using Command = std::array<Real, 6>;
    using Axis = std::array<Real, 4>; // vertical, roll, pitch, yaw
    using Rotors = std::array<Real, constants::N_ROTORS>;

    struct Waypoint {
        Real ax{}, ay{}, raw_roll{}, raw_pitch{}, tilt{}, roll{}, pitch{};
    };
    struct Allocation {
        Real collective{}, rp_scale{}, yaw_scale{};
        Rotors omega_limit{}, tmin{}, tmax{};
        Rotors base{}, roll_pitch{}, thrust{}, omega{}, raw_throttle{}, throttle{};
    };
    struct Result {
        Waypoint waypoint{};
        Real yaw_error{}, yaw_limited{}, cos_tilt{}, tilt_factor{}, thrust{}, decay{};
        Axis control{}, effective{}, estimate{}, wrench{};
        Allocation allocation{};
    };

    static Waypoint waypoint_controller(const Command& cmd, const State& s) {
        using namespace constants;
        Waypoint w;
        w.ax = Real(KP_POS) * (cmd[0] - s[0]) + Real(KD_POS) * (cmd[3] - s[6]);
        w.ay = Real(KP_POS) * (cmd[1] - s[1]) + Real(KD_POS) * (cmd[4] - s[7]);
        const Real c = std::cos(s[5]), sn = std::sin(s[5]);
        w.pitch = w.raw_pitch = -(w.ax * c + w.ay * sn) / Real(G);
        w.roll = w.raw_roll = (-w.ax * sn + w.ay * c) / Real(G);
        w.tilt = std::hypot(w.roll, w.pitch);
        if (w.tilt > Real(TILT_MAX)) {
            const Real scale = Real(TILT_MAX) / w.tilt;
            w.roll *= scale;
            w.pitch *= scale;
        }
        return w;
    }

    static Real add_bounded(Rotors& thrust, const Rotors& diff, const Rotors& lo, const Rotors& hi) {
        Real scale = 1;
        for (std::size_t i = 0; i < thrust.size(); ++i) {
            if (diff[i] > Real(1e-12))
                scale = std::min(scale, (hi[i] - thrust[i]) / diff[i]);
            else if (diff[i] < Real(-1e-12))
                scale = std::min(scale, (lo[i] - thrust[i]) / diff[i]);
        }
        scale = std::clamp(scale, Real(0), Real(1));
        for (std::size_t i = 0; i < thrust.size(); ++i)
            thrust[i] += scale * diff[i];
        return scale;
    }

    static Allocation allocation_matrix(const Axis& wrench, Real voltage) {
        using namespace constants;
        Allocation a;
        const Real v = std::max(voltage, Real(1e-6));
        const Real current_limit = std::min(Real(I_MAX_ESC_INPUT), Real(BATT_I_MAX) / Real(N_ROTORS));
        Real sum_tmin = 0, sum_tmax = 0;
        for (std::size_t idx = 0; idx < N_ROTORS; ++idx) {
            Real lo = 0, hi = Real(std::min(OMEGA_TIP_LIMIT, OMEGA_MAX_STATIC));
            const Real kf_i = Real(KF_HOVER[idx]);
            const Real kq_i = Real(KQ_HOVER[idx]);
            for (int step = 0; step < 12; ++step) {
                const Real w = (lo + hi) / Real(2);
                const Real i = kq_i * w * w / Real(KT);
                const Real vm = Real(KE) * w + Real(RM) * i;
                const Real ib = vm * i / (v * Real(ESC_EFF));
                if (vm <= v && i <= Real(I_MAX_MOTOR) && ib <= current_limit)
                    lo = w;
                else
                    hi = w;
            }
            a.omega_limit[idx] = lo;
            a.tmax[idx] = kf_i * lo * lo;
            if (MIXER_THROTTLE_MIN > 0) {
                const Real k = Real(RM) * kq_i / Real(KT);
                const Real ke = Real(KE), idle = Real(MIXER_THROTTLE_MIN);
                // Rationalize the positive root to avoid cancellation at low voltage.
                const Real idle_voltage = idle * v;
                const Real w = k > Real(1e-15)
                    ? Real(2) * idle_voltage / (ke + std::sqrt(ke * ke + Real(4) * k * idle_voltage))
                    : idle_voltage / ke;
                const Real w_min = std::clamp(w, Real(0), lo);
                a.tmin[idx] = kf_i * w_min * w_min;
            }
            sum_tmin += a.tmin[idx];
            sum_tmax += a.tmax[idx];
        }
        a.collective = std::clamp(wrench[0], sum_tmin, sum_tmax);
        Rotors rp{}, yaw{};
        for (std::size_t i = 0; i < rp.size(); ++i) {
            const auto& m = MIXER_PINV[i];
            a.base[i] = std::clamp(Real(m[0]) * a.collective, a.tmin[i], a.tmax[i]);
            rp[i] = Real(m[1]) * wrench[1] + Real(m[2]) * wrench[2];
            yaw[i] = Real(m[3]) * wrench[3];
        }
        a.roll_pitch = a.base;
        a.rp_scale = add_bounded(a.roll_pitch, rp, a.tmin, a.tmax);
        a.thrust = a.roll_pitch;
        a.yaw_scale = add_bounded(a.thrust, yaw, a.tmin, a.tmax);
        for (std::size_t i = 0; i < rp.size(); ++i) {
            const Real w = std::sqrt(std::max(Real(0), a.thrust[i]) / Real(KF_HOVER[i]));
            const Real torque = Real(KQ_HOVER[i]) * (w * w);
            a.omega[i] = w;
            a.raw_throttle[i] = (Real(KE) * w + Real(RM) * torque / Real(KT)) / v;
            a.throttle[i] = std::clamp(a.raw_throttle[i], Real(0), Real(1));
        }
        return a;
    }

    static Result flight_controller(const Axis& cmd, const State& s, Real voltage,
                                    const Axis& estimate = {}, Real dt = Real(constants::DT)) {
        using namespace constants;
        Result out;
        const Real pi = Real(3.14159265358979323846);
        const Real period = Real(2) * pi;
        Real yaw = std::fmod(cmd[3] - s[5] + pi, period);
        if (yaw < Real(0))
            yaw += period;
        out.yaw_error = yaw - pi;
        const Real limit = Real(YAW_RATE_MAX) * Real(K_YAW[1]) / std::max(Real(K_YAW[0]), Real(1e-6));
        out.yaw_limited = std::clamp(out.yaw_error, -limit, limit);
        const Axis errors{cmd[0] - s[2], cmd[1] - s[3], cmd[2] - s[4], out.yaw_limited};
        const Axis rates{s[8], s[9], s[10], s[11]};
        const std::array gains{K_ALT, K_ROLL, K_PITCH, K_YAW};
        for (std::size_t i = 0; i < errors.size(); ++i)
            out.control[i] = Real(gains[i][0]) * errors[i] - Real(gains[i][1]) * rates[i]
                - Real(gains[i][2]) * estimate[i];
        out.cos_tilt = std::cos(s[3]) * std::cos(s[4]);
        out.tilt_factor = std::max(Real(0.5), out.cos_tilt);
        out.thrust = Real(MASS) * (Real(G) - out.control[0]) / out.tilt_factor;
        out.effective = out.control;
        const Real vertical = std::max(Real(0), out.thrust);
        out.effective[0] = Real(G) - vertical * out.tilt_factor / Real(MASS);
        out.decay = std::exp(-dt / std::max(Real(TAU_ACT), Real(1e-4)));
        for (std::size_t i = 0; i < errors.size(); ++i)
            out.estimate[i] = out.decay * estimate[i] + (Real(1) - out.decay) * out.effective[i];
        out.wrench = {vertical, Real(IXX) * out.control[1], Real(IYY) * out.control[2],
                      Real(IZZ) * out.control[3]};
        out.allocation = allocation_matrix(out.wrench, voltage);
        return out;
    }

    // Carry Result::estimate into the next sample. Disarming resets it to zero.
    static Result manual_controller_block(const Command& cmd, bool armed, const State& s, Real voltage,
                                          const Axis& estimate = {}, Real dt = Real(constants::DT)) {
        if (!armed)
            return {};
        const auto w = waypoint_controller(cmd, s);
        auto out = flight_controller({cmd[2], w.roll, w.pitch, cmd[5]}, s, voltage, estimate, dt);
        out.waypoint = w;
        return out;
    }
};
}
