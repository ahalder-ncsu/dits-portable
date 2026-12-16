#pragma once
// Opt-in motor output gating for dits (pilmotors firmware only).
// Pure logic with no PX4 dependencies so it can be unit-tested natively.
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace dits_motor {

constexpr size_t kMotorSlots = 12;               // actuator_motors_s::NUM_CONTROLS
constexpr size_t kWireRotors = 8;                // throttles carried by a Step/StepRC reply
constexpr uint64_t kMaxReplyAgeUs = 50000;       // freshness limit for the last valid host reply
constexpr float kMinScale = 0.1f;
constexpr float kMaxScale = 1.0f;

enum class Reason : uint8_t {
    Ok = 0,
    Disabled,        // DITS_OUT_EN != 1
    NotArmed,        // commander is not ARMED
    Lockdown,        // actuator_armed lockdown / kill / termination / ESC calibration
    HostDisarmed,    // host armed flag false
    NoReply,         // no valid sequence-checked Step reply yet or session reset
    StaleReply,      // last valid reply older than kMaxReplyAgeUs
    BadReply,        // error reply, bad frame or non-finite throttle
    Unsupported,     // rotor count not representable (0, > wire capacity, > 12 slots)
    Count
};

struct Gate {
    bool out_enabled{};
    bool commander_armed{};
    bool lockdown{};
    bool kill{};
    bool termination{};
    bool esc_calibration{};
    bool reply_valid{};
    bool reply_bad{};
    bool host_armed{};
    uint64_t reply_age_us{};
    uint32_t rotor_count{};
};

inline const char *reason_name(Reason reason)
{
    switch (reason) {
    case Reason::Ok: return "ok";
    case Reason::Disabled: return "DITS_OUT_EN=0";
    case Reason::NotArmed: return "commander not armed";
    case Reason::Lockdown: return "lockdown/kill/termination/esc-cal";
    case Reason::HostDisarmed: return "host disarmed";
    case Reason::NoReply: return "no valid host reply";
    case Reason::StaleReply: return "stale host reply";
    case Reason::BadReply: return "bad host reply";
    case Reason::Unsupported: return "unsupported rotor count";
    default: return "?";
    }
}

inline Reason evaluate(const Gate &g)
{
    if (!g.out_enabled) { return Reason::Disabled; }
    if (g.rotor_count == 0 || g.rotor_count > kWireRotors || g.rotor_count > kMotorSlots) { return Reason::Unsupported; }
    if (g.lockdown || g.kill || g.termination || g.esc_calibration) { return Reason::Lockdown; }
    if (g.reply_bad) { return Reason::BadReply; }
    if (!g.reply_valid) { return Reason::NoReply; }
    if (g.reply_age_us > kMaxReplyAgeUs) { return Reason::StaleReply; }
    if (!g.host_armed) { return Reason::HostDisarmed; }
    if (!g.commander_armed) { return Reason::NotArmed; }
    return Reason::Ok;
}

// Fills out[0..kMotorSlots) with NaN unless every gate passes. Motor i is rotor ID i+1.
// Published value = clamp(min(throttle / s_i, 1), 0, cap) with s_i in [kMinScale, kMaxScale].
inline Reason compute(const Gate &gate, const double *throttles, const float *scale, float cap, float *out)
{
    for (size_t i = 0; i < kMotorSlots; ++i) {
        out[i] = NAN;
    }

    Reason reason = evaluate(gate);

    if (reason != Reason::Ok) {
        return reason;
    }

    const float limit = std::isfinite(cap) ? (cap < 0.f ? 0.f : (cap > 1.f ? 1.f : cap)) : 0.f;
    float values[kMotorSlots];

    for (size_t i = 0; i < gate.rotor_count; ++i) {
        if (!std::isfinite(throttles[i])) {
            return Reason::BadReply;
        }

        float s = scale[i];
        s = std::isfinite(s) ? (s < kMinScale ? kMinScale : (s > kMaxScale ? kMaxScale : s)) : kMaxScale;
        float v = static_cast<float>(throttles[i]) / s;
        v = v > 1.f ? 1.f : v;
        v = v < 0.f ? 0.f : v;
        values[i] = v > limit ? limit : v;
    }

    for (size_t i = 0; i < gate.rotor_count; ++i) {
        out[i] = values[i];
    }

    return Reason::Ok;
}

} // namespace dits_motor
