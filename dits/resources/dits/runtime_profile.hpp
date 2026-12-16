#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fcntl.h>
#include <unistd.h>

namespace ae352_tuning {

inline constexpr size_t PROFILE_MAX_ROTORS = 16;
inline constexpr size_t PROFILE_BODY_SIZE = 1332;
inline constexpr size_t PROFILE_SIZE = 1336;
inline constexpr char DEFAULT_MICROSD_PROFILE_PATH[] = "/fs/microsd/ae352/profile.bin";

struct RuntimeProfile {
    bool loaded{false};
    uint16_t n_rotors{8};
    double dt{0.01};
    double g{9.81};
    double drag_k{1.1};
    double mass{17.07};
    double ixx{1.0156871589087857};
    double iyy{1.6731741582680297};
    double izz{2.4357141111919476};
    double tilt_max{0.4363323129985824};
    double omega_max_static{935.0};
    double batt_i_max{210.0};
    double esc_eff{0.96};
    double i_max_esc_input{60.0};
    double i_max_motor{80.0};
    double ke{0.0725};
    double kt{0.0725};
    double mixer_throttle_min{0.22};
    double omega_tip_limit{1200.0};
    double rm{0.032};
    double tau_act{0.1};
    double kp_pos{1.0};
    double kd_pos{2.0};
    double yaw_rate_max{0.555};
    double pilot_climb_speed{1.4095};
    double pilot_xy_speed{3.0};
    double autoland_v_default{36.0};
    std::array<char, 65> config_ver{};
    std::array<std::array<std::array<double, 3>, 3>, 4> anchors{};
    std::array<double, PROFILE_MAX_ROTORS> kf_hover{};
    std::array<double, PROFILE_MAX_ROTORS> kq_hover{};
    std::array<double, PROFILE_MAX_ROTORS * 4> mixer_pinv{};
};

inline uint16_t read_le_u16(const uint8_t *p)
{
    return uint16_t(p[0]) | (uint16_t(p[1]) << 8);
}

inline uint32_t read_le_u32(const uint8_t *p)
{
    return uint32_t(p[0]) | (uint32_t(p[1]) << 8) | (uint32_t(p[2]) << 16) | (uint32_t(p[3]) << 24);
}

inline double read_le_f64(const uint8_t *p)
{
    uint64_t bits = 0;
    for (int i = 7; i >= 0; --i) {
        bits = (bits << 8) | p[i];
    }
    double v{};
    std::memcpy(&v, &bits, 8);
    return v;
}

inline uint32_t profile_crc32(const uint8_t *data, size_t size)
{
    uint32_t crc = 0xffffffffu;
    for (size_t i = 0; i < size; ++i) {
        crc ^= data[i];
        for (int b = 0; b < 8; ++b) {
            crc = (crc >> 1) ^ ((crc & 1u) ? 0xedb88320u : 0u);
        }
    }
    return ~crc;
}

inline bool decode_runtime_profile(const uint8_t *blob, size_t size, RuntimeProfile &out)
{
    if (!blob || size != PROFILE_SIZE) {
        return false;
    }
    if (std::memcmp(blob, "AE352P01", 8) != 0) {
        return false;
    }
    const uint32_t calc = profile_crc32(blob, PROFILE_BODY_SIZE);
    const uint32_t rx = read_le_u32(blob + PROFILE_BODY_SIZE);
    if (calc != rx) {
        return false;
    }
    const uint16_t ver = read_le_u16(blob + 8);
    const uint16_t n_rot = read_le_u16(blob + 10);
    if (ver != 1 || n_rot < 3 || n_rot > PROFILE_MAX_ROTORS) {
        return false;
    }

    RuntimeProfile tmp;
    tmp.n_rotors = n_rot;
    const size_t scalars_off = 12;
    double s[25]{};
    for (size_t i = 0; i < 25; ++i) {
        s[i] = read_le_f64(blob + scalars_off + 8 * i);
        if (!std::isfinite(s[i])) {
            return false;
        }
    }
    if (s[0] <= 0.0 || s[1] <= 0.0 || s[3] <= 0.0 || s[4] <= 0.0 || s[5] <= 0.0 || s[6] <= 0.0) {
        return false;
    }
    tmp.dt = s[0];
    tmp.g = s[1];
    tmp.drag_k = s[2];
    tmp.mass = s[3];
    tmp.ixx = s[4];
    tmp.iyy = s[5];
    tmp.izz = s[6];
    tmp.tilt_max = s[7];
    tmp.omega_max_static = s[8];
    tmp.batt_i_max = s[9];
    tmp.esc_eff = s[10];
    tmp.i_max_esc_input = s[11];
    tmp.i_max_motor = s[12];
    tmp.ke = s[13];
    tmp.kt = s[14];
    tmp.mixer_throttle_min = s[15];
    tmp.omega_tip_limit = s[16];
    tmp.rm = s[17];
    tmp.tau_act = s[18];
    tmp.kp_pos = s[19];
    tmp.kd_pos = s[20];
    tmp.yaw_rate_max = s[21];
    tmp.pilot_climb_speed = s[22];
    tmp.pilot_xy_speed = s[23];
    tmp.autoland_v_default = s[24];

    const size_t ver_off = 212;
    std::memcpy(tmp.config_ver.data(), blob + ver_off, 64);
    tmp.config_ver[64] = '\0';

    const size_t anchors_off = 276;
    size_t k = 0;
    for (size_t ax = 0; ax < 4; ++ax) {
        for (size_t row = 0; row < 3; ++row) {
            for (size_t col = 0; col < 3; ++col) {
                const double v = read_le_f64(blob + anchors_off + 8 * k++);
                if (!std::isfinite(v)) {
                    return false;
                }
                tmp.anchors[ax][row][col] = v;
            }
        }
    }

    const size_t kf_off = 564;
    const size_t kq_off = 692;
    const size_t pinv_off = 820;
    for (size_t i = 0; i < PROFILE_MAX_ROTORS; ++i) {
        tmp.kf_hover[i] = read_le_f64(blob + kf_off + 8 * i);
        tmp.kq_hover[i] = read_le_f64(blob + kq_off + 8 * i);
        if (!std::isfinite(tmp.kf_hover[i]) || !std::isfinite(tmp.kq_hover[i])) {
            return false;
        }
        if (i < n_rot && (tmp.kf_hover[i] <= 0.0 || tmp.kq_hover[i] < 0.0)) {
            return false;
        }
    }
    for (size_t i = 0; i < PROFILE_MAX_ROTORS * 4; ++i) {
        tmp.mixer_pinv[i] = read_le_f64(blob + pinv_off + 8 * i);
        if (!std::isfinite(tmp.mixer_pinv[i])) {
            return false;
        }
    }
    tmp.loaded = true;
    out = tmp;
    return true;
}

inline bool load_runtime_profile_file(const char *path, RuntimeProfile &out)
{
    if (!path) {
        return false;
    }
    const int fd = open(path, O_RDONLY);
    if (fd < 0) {
        return false;
    }
    std::array<uint8_t, PROFILE_SIZE> buf{};
    size_t got = 0;
    while (got < PROFILE_SIZE) {
        const ssize_t n = read(fd, buf.data() + got, PROFILE_SIZE - got);
        if (n <= 0) {
            break;
        }
        got += size_t(n);
    }
    close(fd);
    if (got != PROFILE_SIZE) {
        return false;
    }
    return decode_runtime_profile(buf.data(), got, out);
}

inline double add_bounded_n(std::array<double, PROFILE_MAX_ROTORS> &thrust,
                            const std::array<double, PROFILE_MAX_ROTORS> &diff,
                            const std::array<double, PROFILE_MAX_ROTORS> &lo,
                            const std::array<double, PROFILE_MAX_ROTORS> &hi,
                            size_t n_rotors)
{
    double scale = 1.0;
    for (size_t i = 0; i < n_rotors; ++i) {
        if (diff[i] > 1e-12) {
            scale = std::min(scale, (hi[i] - thrust[i]) / diff[i]);
        } else if (diff[i] < -1e-12) {
            scale = std::min(scale, (lo[i] - thrust[i]) / diff[i]);
        }
    }
    scale = std::clamp(scale, 0.0, 1.0);
    for (size_t i = 0; i < n_rotors; ++i) {
        thrust[i] += scale * diff[i];
    }
    return scale;
}

inline void allocate_profile_wrench(
    const RuntimeProfile &p,
    const std::array<double, 4> &wrench,
    double voltage,
    std::array<double, PROFILE_MAX_ROTORS> &throttles_out,
    std::array<double, PROFILE_MAX_ROTORS> &tmin_out,
    double &collective_out,
    double &rp_scale_out,
    double &yaw_scale_out)
{
    throttles_out.fill(0.0);
    tmin_out.fill(0.0);
    const size_t n = p.n_rotors;
    const double v = std::max(voltage, 1e-6);
    const double current_limit = std::min(p.i_max_esc_input, p.batt_i_max / double(n));
    std::array<double, PROFILE_MAX_ROTORS> tmax{};
    double sum_tmin = 0.0, sum_tmax = 0.0;
    for (size_t idx = 0; idx < n; ++idx) {
        double lo = 0.0;
        double hi = std::min(p.omega_tip_limit, p.omega_max_static);
        const double kf_i = p.kf_hover[idx];
        const double kq_i = p.kq_hover[idx];
        for (int step = 0; step < 12; ++step) {
            const double w = 0.5 * (lo + hi);
            const double cur = kq_i * w * w / p.kt;
            const double vm = p.ke * w + p.rm * cur;
            const double ib = vm * cur / (v * p.esc_eff);
            if (vm <= v && cur <= p.i_max_motor && ib <= current_limit) {
                lo = w;
            } else {
                hi = w;
            }
        }
        tmax[idx] = kf_i * lo * lo;
        if (p.mixer_throttle_min > 0.0) {
            const double k = p.rm * kq_i / p.kt;
            const double idle_voltage = p.mixer_throttle_min * v;
            const double w = (k > 1e-15)
                ? (2.0 * idle_voltage / (p.ke + std::sqrt(p.ke * p.ke + 4.0 * k * idle_voltage)))
                : (idle_voltage / p.ke);
            const double w_min = std::clamp(w, 0.0, lo);
            tmin_out[idx] = kf_i * w_min * w_min;
        }
        sum_tmin += tmin_out[idx];
        sum_tmax += tmax[idx];
    }
    collective_out = std::clamp(wrench[0], sum_tmin, sum_tmax);
    std::array<double, PROFILE_MAX_ROTORS> thrust{}, rp{}, yaw{};
    for (size_t i = 0; i < n; ++i) {
        const size_t row = i * 4;
        thrust[i] = std::clamp(p.mixer_pinv[row + 0] * collective_out, tmin_out[i], tmax[i]);
        rp[i] = p.mixer_pinv[row + 1] * wrench[1] + p.mixer_pinv[row + 2] * wrench[2];
        yaw[i] = p.mixer_pinv[row + 3] * wrench[3];
    }
    rp_scale_out = add_bounded_n(thrust, rp, tmin_out, tmax, n);
    yaw_scale_out = add_bounded_n(thrust, yaw, tmin_out, tmax, n);
    for (size_t i = 0; i < n; ++i) {
        const double w = std::sqrt(std::max(0.0, thrust[i]) / p.kf_hover[i]);
        const double torque = p.kq_hover[i] * (w * w);
        const double raw = (p.ke * w + p.rm * torque / p.kt) / v;
        throttles_out[i] = std::clamp(raw, 0.0, 1.0);
    }
}

} // namespace ae352_tuning
