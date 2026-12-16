#pragma once
#include "controller.hpp"
#include "controller_tuning.hpp"
#include "identity.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>

namespace ae352_wire {
using Controller = ae352::Controller<double>;
static_assert(ae352::constants::DT == 0.01, "Protocol v1 runs at 100 Hz");

constexpr size_t header_size = 32;
constexpr size_t checksum_size = 4;
constexpr uint8_t version = 1;
enum Type : uint8_t { Status = 1, Reset, Step, StepRC, RcStatus = 5, Tuning = 6, UorbTelemetry = 7, Error = 255 };
using Packet = std::array<uint8_t, 512>;

struct RcInput {
    bool valid{};
    bool arm_switch_mapped{};
    bool arm_switch_on{};
    double forward{};
    double right{};
    double climb{};
    double yaw{};
};

inline uint64_t read_integer(const uint8_t *input, size_t width)
{
    uint64_t value = 0;
    for (size_t i = 0; i < width; ++i) {
        value = (value << 8) | input[i];
    }
    return value;
}

inline void write_integer(uint8_t *output, uint64_t value, size_t width)
{
    while (width > 0) {
        output[--width] = static_cast<uint8_t>(value);
        value >>= 8;
    }
}

inline double read_double(const uint8_t *input)
{
    static_assert(sizeof(double) == 8 && std::numeric_limits<double>::is_iec559);
    const auto bits = read_integer(input, 8);
    double value;
    std::memcpy(&value, &bits, 8);
    return value;
}

inline void write_double(uint8_t *output, double value)
{
    uint64_t bits;
    std::memcpy(&bits, &value, 8);
    write_integer(output, bits, 8);
}

inline uint32_t crc32(const uint8_t *input, size_t size)
{
    uint32_t crc = 0xffffffff;
    for (size_t i = 0; i < size; ++i) {
        crc ^= input[i];
        for (int bit = 0; bit < 8; ++bit) {
            crc = (crc >> 1) ^ ((crc & 1) ? 0xedb88320 : 0);
        }
    }
    return ~crc;
}

class Session
{
public:
    explicit Session(uint64_t (*clock)()) : _clock(clock) {}

    void reset_session(uint64_t epoch)
    {
        _session = epoch && epoch != _session ? epoch : (_session == 1 ? 2 : 1);
        _tick = 0;
        _estimate = {};
        _verified = false;
        _rc_target = {};
        _rc_synced = false;
        _rc_holding = true;
        _rc_last_armed = false;
        _autoland.reset();
        _has_last_step = false;
    }

    size_t handle(const Packet &request, size_t size, Packet &response,
                  const RcInput *rc = nullptr, const ae352_tuning::RuntimeTuning *tuning = nullptr,
                  double bms_voltage = -1.0, const ae352_tuning::RuntimeProfile *profile = nullptr)
    {
        if (size < header_size + checksum_size || size > request.size()) {
            return 0;
        }
        const auto length = read_integer(request.data() + 6, 2);
        if (std::memcmp(request.data(), "AE35", 4) || size != header_size + length + checksum_size ||
            crc32(request.data(), size - checksum_size) != read_integer(request.data() + size - checksum_size, 4)) {
            return 0;
        }

        std::copy_n(request.begin(), header_size, response.begin());
        response[4] = version;
        response[5] = request[5] | 0x80;
        auto *payload = response.data() + header_size;
        const auto *input = request.data() + header_size;
        const auto session = read_integer(request.data() + 8, 8);
        const auto sequence = read_integer(request.data() + 16, 8);
        const auto tick = read_integer(request.data() + 24, 8);

        uint8_t error = 0;
        size_t output_size = 0;
        if (request[4] != version) {
            error = 1;
        } else if (request[5] == Status && session == 0 && length == 0 && tick == 0) {
            write_integer(response.data() + 8, _session, 8);
            std::memcpy(payload, AE352_CONFIG_HASH AE352_BUILD_HASH, 128);
            payload[128] = 64;
            output_size = 129;
        } else if (session != _session) {
            error = 2;
        } else if (request[5] == Reset && length == 64) {
            if (std::memcmp(input, AE352_CONFIG_HASH, 64)) {
                error = 3;
            } else {
                reset_session(sequence ^ _session);
                _tick = tick;
                _verified = true;
                write_integer(response.data() + 8, _session, 8);
            }
        } else if (request[5] == Step && length == 161) {
            const uint32_t req_crc = static_cast<uint32_t>(read_integer(request.data() + size - checksum_size, 4));
            if (_verified && _has_last_step && tick == _last_step_tick && sequence == _last_step_seq &&
                request[5] == _last_step_kind && req_crc == _last_step_req_crc) {
                std::copy_n(_last_step_response.begin(), _last_step_resp_size, response.begin());
                return _last_step_resp_size;
            }
            if (!_verified || tick != _tick || sequence != tick + 1) {
                error = 4;
            } else if (!step(input, payload, tick, tuning, bms_voltage, profile)) {
                error = 5;
            } else {
                ++_tick;
                output_size = 153;
            }
        } else if (request[5] == StepRC && length == 130 && rc != nullptr) {
            const uint32_t req_crc = static_cast<uint32_t>(read_integer(request.data() + size - checksum_size, 4));
            if (_verified && _has_last_step && tick == _last_step_tick && sequence == _last_step_seq &&
                request[5] == _last_step_kind && req_crc == _last_step_req_crc) {
                std::copy_n(_last_step_response.begin(), _last_step_resp_size, response.begin());
                return _last_step_resp_size;
            }
            if (!_verified || tick != _tick || sequence != tick + 1) {
                error = 4;
            } else if (!step_rc(input, payload, tick, *rc, tuning, bms_voltage, profile)) {
                error = 5;
            } else {
                ++_tick;
                output_size = 234;
            }
        } else if (request[5] == RcStatus && (length == 0 || length == 1) && rc != nullptr) {
            if (length == 1 && input[0] > 1) {
                error = 5;
            } else {
                output_size = read_rc_status(payload, *rc);
            }
        } else if (request[5] == Tuning && length == 0) {
            output_size = write_tuning(payload, tuning);
        } else {
            error = 6;
        }

        if (error) {
            response[5] = Error;
            payload[0] = error;
            output_size = 1;
        }
        write_integer(response.data() + 6, output_size, 2);
        const size_t end = header_size + output_size;
        write_integer(response.data() + end, crc32(response.data(), end), checksum_size);
        const size_t resp_size = end + checksum_size;
        if (!error && (request[5] == Step || request[5] == StepRC)) {
            _has_last_step = true;
            _last_step_kind = request[5];
            _last_step_seq = sequence;
            _last_step_tick = tick;
            _last_step_req_crc = static_cast<uint32_t>(read_integer(request.data() + size - checksum_size, 4));
            _last_step_resp_size = resp_size;
            std::copy_n(response.begin(), resp_size, _last_step_response.begin());
        }
        return resp_size;
    }

    size_t build_custom_reply(const Packet &request, size_t size, uint8_t expected_type,
                              const uint8_t *custom_payload, size_t custom_size, Packet &response) const
    {
        if (size < header_size + checksum_size || size > request.size()) {
            return 0;
        }
        const auto length = read_integer(request.data() + 6, 2);
        if (std::memcmp(request.data(), "AE35", 4) || size != header_size + length + checksum_size ||
            crc32(request.data(), size - checksum_size) != read_integer(request.data() + size - checksum_size, 4)) {
            return 0;
        }
        if (request[4] != version || request[5] != expected_type || length != 0 ||
            read_integer(request.data() + 8, 8) != _session ||
            header_size + custom_size + checksum_size > response.size()) {
            return 0;
        }
        std::copy_n(request.begin(), header_size, response.begin());
        response[4] = version;
        response[5] = static_cast<uint8_t>(expected_type | 0x80);
        auto *payload = response.data() + header_size;
        if (custom_size > 0 && custom_payload != nullptr) {
            std::memcpy(payload, custom_payload, custom_size);
        }
        write_integer(response.data() + 6, custom_size, 2);
        const size_t end = header_size + custom_size;
        write_integer(response.data() + end, crc32(response.data(), end), checksum_size);
        return end + checksum_size;
    }

private:
    static double deadband(double value)
    {
        constexpr double db = 0.08;
        if (std::abs(value) < db) {
            return 0.0;
        }
        const double sign = value > 0.0 ? 1.0 : -1.0;
        return std::clamp((value - sign * db) / (1.0 - db), -1.0, 1.0);
    }

    static double wrap_pi(double angle)
    {
        constexpr double pi = 3.1415926535897932384626433832795;
        constexpr double two_pi = 2.0 * pi;
        double wrapped = std::fmod(angle + pi, two_pi);
        if (wrapped < 0.0) {
            wrapped += two_pi;
        }
        return wrapped - pi;
    }

    bool execute_step(const Controller::State &state, const Controller::Command &command,
                      uint8_t armed, double voltage, uint8_t *output,
                      const ae352_tuning::RuntimeTuning *tuning = nullptr,
                      double bms_voltage = -1.0,
                      const ae352_tuning::RuntimeProfile *profile = nullptr)
    {
        const bool use_prof = (profile != nullptr && profile->loaded);
        const auto active = tuning ? *tuning : ae352_tuning::RuntimeTuning::defaults_for(profile);
        const double trigger_v = (bms_voltage > 0.0) ? bms_voltage : voltage;
        const double dt = use_prof ? profile->dt : ae352::constants::DT;
        const auto begin = _clock();
        const auto result = ae352_tuning::manual_controller_block_supervised(
            command, armed, state, voltage, trigger_v, _estimate, active, _autoland, dt,
            use_prof ? profile : nullptr);
        const auto compute_us = _clock() - begin;
        std::array<double, 18> values{result.waypoint.roll, result.waypoint.pitch};
        std::copy(result.wrench.begin(), result.wrench.end(), values.begin() + 2);
        std::copy(result.allocation.throttle.begin(), result.allocation.throttle.end(), values.begin() + 6);
        std::copy(result.estimate.begin(), result.estimate.end(), values.begin() + 14);
        for (size_t i = 0; i < values.size(); ++i) {
            if (!std::isfinite(values[i])) {
                return false;
            }
            write_double(output + 8 * i, values[i]);
        }
        write_integer(output + 144, compute_us, 8);
        output[152] =
            (result.waypoint.tilt > active.tilt_max_rad ? 1 : 0) |
            (result.yaw_error != result.yaw_limited ? 2 : 0) |
            (result.cos_tilt != result.tilt_factor && armed ? 4 : 0) |
            (result.thrust < 0 ? 8 : 0) |
            (result.allocation.collective != result.wrench[0] ? 16 : 0) |
            (result.allocation.rp_scale < 1 && armed ? 32 : 0) |
            (result.allocation.yaw_scale < 1 && armed ? 64 : 0);
        _estimate = result.estimate;
        return true;
    }

    bool step(const uint8_t *input, uint8_t *output, uint64_t tick,
              const ae352_tuning::RuntimeTuning *tuning = nullptr,
              double bms_voltage = -1.0,
              const ae352_tuning::RuntimeProfile *profile = nullptr)
    {
        std::array<double, 20> fields{};
        for (size_t i = 0; i < fields.size(); ++i) {
            fields[i] = read_double(input + 8 * i);
            if (!std::isfinite(fields[i])) {
                return false;
            }
        }
        const double voltage = fields[18];
        const auto armed = input[160];
        const double dt = (profile && profile->loaded) ? profile->dt : ae352::constants::DT;
        if (armed > 1 || voltage < 0 || (armed && voltage == 0) ||
            fields[19] != double(tick) * dt) {
            return false;
        }
        Controller::State state{};
        Controller::Command command{};
        std::copy_n(fields.begin(), state.size(), state.begin());
        std::copy_n(fields.begin() + state.size(), command.size(), command.begin());
        return execute_step(state, command, armed, voltage, output, tuning, bms_voltage, profile);
    }

    bool step_rc(const uint8_t *input, uint8_t *output, uint64_t tick, const RcInput &rc,
                 const ae352_tuning::RuntimeTuning *tuning = nullptr,
                 double bms_voltage = -1.0,
                 const ae352_tuning::RuntimeProfile *profile = nullptr)
    {
        const bool use_prof = (profile != nullptr && profile->loaded);
        const double dt = use_prof ? profile->dt : ae352::constants::DT;
        std::array<double, 16> fields{};
        for (size_t i = 0; i < fields.size(); ++i) {
            fields[i] = read_double(input + 8 * i);
            if (!std::isfinite(fields[i])) {
                return false;
            }
        }
        const auto active = tuning ? *tuning : ae352_tuning::RuntimeTuning::defaults_for(profile);
        const double pilot_xy_speed = tuning ? active.xy_max_m_s : fields[12];
        const double pilot_climb_speed = tuning ? active.climb_max_m_s : fields[13];
        const double yaw_rate_max = tuning ? active.yaw_max_rad_s : (use_prof ? profile->yaw_rate_max : ae352::constants::YAW_RATE_MAX);
        const double voltage = fields[14];
        const auto armed = input[128];
        const auto sync_target = input[129];
        if (armed > 1 || sync_target > 1 || pilot_xy_speed <= 0 || pilot_climb_speed <= 0 ||
            voltage < 0 || (armed && voltage == 0) ||
            fields[15] != double(tick) * dt) {
            return false;
        }
        Controller::State state{};
        std::copy_n(fields.begin(), state.size(), state.begin());
        if (sync_target || !_rc_synced || (armed && !_rc_last_armed)) {
            _rc_target = {state[0], state[1], state[2], state[5]};
            _rc_synced = true;
            _rc_holding = true;
        }
        _rc_last_armed = (armed != 0);

        double fwd = 0.0;
        double rgt = 0.0;
        double dwn = 0.0;
        double yaw_rate = 0.0;
        if (rc.valid) {
            fwd = deadband(rc.forward);
            rgt = deadband(rc.right);
            dwn = -deadband(rc.climb) * pilot_climb_speed;
            yaw_rate = deadband(rc.yaw) * yaw_rate_max;
        }
        const double magnitude = std::hypot(fwd, rgt);
        if (magnitude > 1.0) {
            fwd /= magnitude;
            rgt /= magnitude;
        }
        _rc_target[2] = std::min(0.0, _rc_target[2] + std::clamp(dwn, -pilot_climb_speed, pilot_climb_speed) * dt);
        _rc_target[3] += std::clamp(yaw_rate, -yaw_rate_max, yaw_rate_max) * dt;
        const double yaw = state[5];
        const double yaw_kp = std::max(active.k_yaw[0] / std::max(active.k_yaw[1], 1e-6), 1e-3);
        const double yaw_err = wrap_pi(_rc_target[3] - yaw);
        const double limit = yaw_rate_max / yaw_kp;
        _rc_target[3] = yaw + std::clamp(yaw_err, -limit, limit);
        const double cosine = std::cos(yaw);
        const double sine = std::sin(yaw);
        const double north = (fwd * cosine - rgt * sine) * pilot_xy_speed;
        const double east = (fwd * sine + rgt * cosine) * pilot_xy_speed;
        const double v_mag = std::hypot(north, east);
        if (v_mag > 1e-6) {
            _rc_holding = false;
            const double kp_pos = use_prof ? profile->kp_pos : ae352::constants::KP_POS;
            const double drag_k = use_prof ? profile->drag_k : ae352::constants::DRAG_K;
            const double mass = use_prof ? profile->mass : ae352::constants::MASS;
            const double inv_kp = 1.0 / std::max(kp_pos, 1e-6);
            const double ff_scale = (drag_k / mass) * v_mag * inv_kp;
            const double boost_scale = 1.2 * inv_kp;
            _rc_target[0] = state[0] + north * ff_scale + (north - state[6]) * boost_scale;
            _rc_target[1] = state[1] + east * ff_scale + (east - state[7]) * boost_scale;
        } else {
            if (!_rc_holding && std::hypot(state[6], state[7]) < 0.25) {
                _rc_holding = true;
                _rc_target[0] = state[0];
                _rc_target[1] = state[1];
            } else if (!_rc_holding) {
                _rc_target[0] = state[0];
                _rc_target[1] = state[1];
            }
        }
        const Controller::Command command{_rc_target[0], _rc_target[1], _rc_target[2], north, east, _rc_target[3]};

        if (!execute_step(state, command, armed, voltage, output, tuning, bms_voltage, profile)) {
            return false;
        }
        const std::array<double, 4> axes{fwd, rgt, dwn, yaw_rate};
        for (size_t i = 0; i < axes.size(); ++i) {
            write_double(output + 153 + 8 * i, axes[i]);
        }
        for (size_t i = 0; i < command.size(); ++i) {
            write_double(output + 185 + 8 * i, command[i]);
        }
        output[233] = (rc.valid ? 1 : 0) |
                      (rc.arm_switch_mapped ? 2 : 0) |
                      (rc.arm_switch_on ? 4 : 0);
        return true;
    }

    size_t write_tuning(uint8_t *output, const ae352_tuning::RuntimeTuning *tuning) const
    {
        const auto active = tuning ? *tuning : ae352_tuning::RuntimeTuning::defaults();
        const std::array<double, 9> values{
            active.alpha_roll, active.alpha_pitch, active.alpha_yaw, active.alpha_alt,
            active.xy_max_m_s, active.climb_max_m_s, active.yaw_max_rad_s, active.tilt_max_rad,
            active.autoland_v,
        };
        for (size_t i = 0; i < values.size(); ++i) {
            write_double(output + 8 * i, values[i]);
        }
        return 72;
    }

    size_t read_rc_status(uint8_t *output, const RcInput &rc) const
    {
        double fwd = rc.valid ? deadband(rc.forward) : 0.0;
        double rgt = rc.valid ? deadband(rc.right) : 0.0;
        const double climb = rc.valid ? deadband(rc.climb) : 0.0;
        const double yaw = rc.valid ? deadband(rc.yaw) : 0.0;
        const double magnitude = std::hypot(fwd, rgt);
        if (magnitude > 1.0) {
            fwd /= magnitude;
            rgt /= magnitude;
        }
        const std::array<double, 4> axes{fwd, rgt, climb, yaw};
        for (size_t i = 0; i < axes.size(); ++i) {
            write_double(output + 8 * i, axes[i]);
        }
        output[32] = (rc.valid ? 1 : 0) |
                     (rc.arm_switch_mapped ? 2 : 0) |
                     (rc.arm_switch_on ? 4 : 0);
        return 33;
    }

    uint64_t (*_clock)();
    uint64_t _session{};
    uint64_t _tick{};
    bool _verified{};
    Controller::Axis _estimate{};
    std::array<double, 4> _rc_target{};
    bool _rc_synced{};
    bool _rc_holding{true};
    bool _rc_last_armed{};
    ae352_tuning::AutoLandState _autoland{};
    bool _has_last_step{};
    uint8_t _last_step_kind{};
    uint64_t _last_step_seq{};
    uint64_t _last_step_tick{};
    uint32_t _last_step_req_crc{};
    size_t _last_step_resp_size{};
    Packet _last_step_response{};
};
}
