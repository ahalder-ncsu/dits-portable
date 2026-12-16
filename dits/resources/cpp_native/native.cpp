#include "controller.hpp"
#include "controller_tuning.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>

namespace {
ae352_tuning::RuntimeProfile g_profile{};

template<class Real>
void step_compiled(const double* state, const double* cmd, int armed, double voltage,
                   double* estimate, double* outputs) {
    using C = ae352::Controller<Real>;
    typename C::State s{};
    typename C::Command target{};
    typename C::Axis history{};
    std::copy_n(state, s.size(), s.begin());
    std::copy_n(cmd, target.size(), target.begin());
    std::copy_n(estimate, history.size(), history.begin());
    const auto result = C::manual_controller_block(target, armed != 0, s, Real(voltage), history);
    std::copy(result.estimate.begin(), result.estimate.end(), estimate);
    outputs[0] = result.waypoint.roll;
    outputs[1] = result.waypoint.pitch;
    std::copy(result.wrench.begin(), result.wrench.end(), outputs + 2);
    std::copy(result.allocation.throttle.begin(), result.allocation.throttle.end(), outputs + 6);
}

void step_with_profile(const double* state, const double* cmd, int armed, double voltage,
                       double* estimate, double* outputs) {
    using C = ae352::Controller<double>;
    C::State s{};
    C::Command target{};
    C::Axis history{};
    std::copy_n(state, s.size(), s.begin());
    std::copy_n(cmd, target.size(), target.begin());
    std::copy_n(estimate, history.size(), history.begin());
    const auto tuning = ae352_tuning::RuntimeTuning::defaults_for(&g_profile);
    std::array<double, ae352_tuning::PROFILE_MAX_ROTORS> thr16{};
    const auto result = ae352_tuning::manual_controller_block_tuned(
        target, armed != 0, s, voltage, history, tuning, g_profile.dt, &g_profile, &thr16);
    std::copy(result.estimate.begin(), result.estimate.end(), estimate);
    outputs[0] = result.waypoint.roll;
    outputs[1] = result.waypoint.pitch;
    std::copy(result.wrench.begin(), result.wrench.end(), outputs + 2);
    for (size_t i = 0; i < g_profile.n_rotors; ++i) {
        outputs[6 + i] = thr16[i];
    }
}
}  // namespace

extern "C" {
const char* ae352_configuration_version() { return ae352::constants::configuration_version; }
int ae352_controller_abi() { return 1; }

int ae352_load_runtime_profile(const uint8_t* blob, size_t size) {
    ae352_tuning::RuntimeProfile next;
    if (!ae352_tuning::decode_runtime_profile(blob, size, next)) {
        return 0;
    }
    g_profile = next;
    return 1;
}

void ae352_clear_runtime_profile() {
    g_profile = ae352_tuning::RuntimeProfile{};
}

int ae352_has_runtime_profile() {
    return g_profile.loaded ? int(g_profile.n_rotors) : 0;
}

void ae352_step_float(const double* state, const double* cmd, int armed, double voltage,
                      double* estimate, double* outputs) {
    step_compiled<float>(state, cmd, armed, voltage, estimate, outputs);
}

void ae352_step_double(const double* state, const double* cmd, int armed, double voltage,
                       double* estimate, double* outputs) {
    if (g_profile.loaded) {
        step_with_profile(state, cmd, armed, voltage, estimate, outputs);
        return;
    }
    step_compiled<double>(state, cmd, armed, voltage, estimate, outputs);
}
}
