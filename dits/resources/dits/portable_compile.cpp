#include "research_protocol.hpp"
#if __has_include("ae352_runtime_profile.hpp")
#include "ae352_runtime_profile.hpp"
#endif

extern "C" uint64_t hrt_absolute_time();

namespace {
ae352_wire::Session session{hrt_absolute_time};

ae352_tuning::RuntimeProfile make_default_runtime_profile()
{
    ae352_tuning::RuntimeProfile prof{};
#ifdef AE352_HAS_COMPILED_PROFILE
    if (!ae352_tuning::decode_runtime_profile(
            ae352_tuning::COMPILED_RUNTIME_PROFILE,
            sizeof(ae352_tuning::COMPILED_RUNTIME_PROFILE),
            prof)) {
        prof = ae352_tuning::RuntimeProfile{};
    }
#endif
    return prof;
}

ae352_tuning::RuntimeProfile runtime_profile = make_default_runtime_profile();
}

extern "C" void ae352_reset(uint64_t epoch)
{
    session.reset_session(epoch);
}

extern "C" int ae352_load_compiled_runtime_profile()
{
    ae352_tuning::RuntimeProfile next = make_default_runtime_profile();
    if (!next.loaded) {
        return 0;
    }
    runtime_profile = next;
    return 1;
}

extern "C" int ae352_load_runtime_profile(const uint8_t *blob, size_t size)
{
    ae352_tuning::RuntimeProfile next;
    if (!ae352_tuning::decode_runtime_profile(blob, size, next)) {
        return 0;
    }
    runtime_profile = next;
    return 1;
}

extern "C" int ae352_load_runtime_profile_file(const char *path)
{
    ae352_tuning::RuntimeProfile next;
    if (!ae352_tuning::load_runtime_profile_file(path, next)) {
        return 0;
    }
    runtime_profile = next;
    return 1;
}

extern "C" void ae352_clear_runtime_profile()
{
    runtime_profile = ae352_tuning::RuntimeProfile{};
}

extern "C" int ae352_has_runtime_profile()
{
    return runtime_profile.loaded ? int(runtime_profile.n_rotors) : 0;
}

extern "C" size_t ae352_packet_rc_supervised(
    const uint8_t *data, size_t size,
    uint8_t rc_valid, uint8_t arm_mapped, uint8_t arm_on,
    double forward, double right, double climb, double yaw,
    double alpha_roll, double alpha_pitch, double alpha_yaw, double alpha_alt,
    double xy_max_m_s, double climb_max_m_s, double yaw_max_deg_s, double tilt_max_deg,
    double autoland_v, double bms_voltage,
    uint8_t *output)
{
    ae352_wire::Packet request{};
    ae352_wire::Packet response{};
    if (size > request.size()) {
        return 0;
    }
    std::memcpy(request.data(), data, size);
    const ae352_wire::RcInput rc{
        rc_valid != 0, arm_mapped != 0, arm_on != 0,
        forward, right, climb, yaw,
    };
    const ae352_tuning::RuntimeProfile *prof = runtime_profile.loaded ? &runtime_profile : nullptr;
    const auto tuning = ae352_tuning::RuntimeTuning::resolve(
        alpha_roll, alpha_pitch, alpha_yaw, alpha_alt,
        xy_max_m_s, climb_max_m_s, yaw_max_deg_s, tilt_max_deg, autoland_v, prof);
    const size_t length = session.handle(request, size, response, &rc, &tuning, bms_voltage, prof);
    std::memcpy(output, response.data(), length);
    return length;
}

extern "C" size_t ae352_packet_rc_tuned(
    const uint8_t *data, size_t size,
    uint8_t rc_valid, uint8_t arm_mapped, uint8_t arm_on,
    double forward, double right, double climb, double yaw,
    double alpha_roll, double alpha_pitch, double alpha_yaw, double alpha_alt,
    double xy_max_m_s, double climb_max_m_s, double yaw_max_deg_s, double tilt_max_deg,
    uint8_t *output)
{
    return ae352_packet_rc_supervised(
        data, size, rc_valid, arm_mapped, arm_on, forward, right, climb, yaw,
        alpha_roll, alpha_pitch, alpha_yaw, alpha_alt,
        xy_max_m_s, climb_max_m_s, yaw_max_deg_s, tilt_max_deg,
        ae352_tuning::DEFAULT_AUTOLAND_V, -1.0, output);
}

extern "C" size_t ae352_packet_rc(const uint8_t *data, size_t size,
                                  uint8_t rc_valid, uint8_t arm_mapped, uint8_t arm_on,
                                  double forward, double right, double climb, double yaw,
                                  uint8_t *output)
{
    ae352_wire::Packet request{};
    ae352_wire::Packet response{};
    if (size > request.size()) {
        return 0;
    }
    std::memcpy(request.data(), data, size);
    const ae352_wire::RcInput rc{
        rc_valid != 0, arm_mapped != 0, arm_on != 0,
        forward, right, climb, yaw,
    };
    const ae352_tuning::RuntimeProfile *prof = runtime_profile.loaded ? &runtime_profile : nullptr;
    const size_t length = session.handle(request, size, response, &rc, nullptr, -1.0, prof);
    std::memcpy(output, response.data(), length);
    return length;
}

extern "C" size_t ae352_packet(const uint8_t *data, size_t size, uint8_t *output)
{
    return ae352_packet_rc(data, size, 0, 0, 0, 0.0, 0.0, 0.0, 0.0, output);
}

extern "C" size_t ae352_build_uorb_reply(
    const uint8_t *data, size_t size,
    const uint8_t *payload, size_t payload_len,
    uint8_t *output)
{
    ae352_wire::Packet request{};
    ae352_wire::Packet response{};
    if (size > request.size()) {
        return 0;
    }
    std::memcpy(request.data(), data, size);
    const size_t length = session.build_custom_reply(
        request, size, ae352_wire::UorbTelemetry, payload, payload_len, response);
    if (length > 0) {
        std::memcpy(output, response.data(), length);
    }
    return length;
}
