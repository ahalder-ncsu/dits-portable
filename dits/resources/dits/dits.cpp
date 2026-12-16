#include "research_protocol.hpp"
#if __has_include("ae352_runtime_profile.hpp")
#include "ae352_runtime_profile.hpp"
#endif
#include <px4_platform_common/log.h>
#include <px4_platform_common/module.h>
#include <px4_platform_common/module_params.h>
#include <uORB/Subscription.hpp>
#include <uORB/topics/parameter_update.h>
#include <chrono>
#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>
#include <mutex>
#include <cstdint>
#include <cstring>
#include <random>
#include <limits>

namespace {
using namespace ae352_wire;
constexpr uint16_t port = 14592;

uint64_t monotonic_us()
{
    return std::chrono::duration_cast<std::chrono::microseconds>(
               std::chrono::steady_clock::now().time_since_epoch()).count();
}

class DigitalTwin final : public ModuleBase, public ModuleParams
{
public:
    DigitalTwin() : ModuleParams(nullptr) { updateParams(); sync_profile(); }
    static Descriptor desc;

    static int run_trampoline(int argc, char *argv[])
    {
        return ModuleBase::run_trampoline_impl(desc, [](int ac, char *av[]) -> ModuleBase * {
            return instantiate(ac, av);
        }, argc, argv);
    }

    static int task_spawn(int, char *[])
    {
        desc.task_id = px4_task_spawn_cmd("dits", SCHED_DEFAULT,
                                          SCHED_PRIORITY_DEFAULT, 8192,
                                          (px4_main_t)&run_trampoline, nullptr);
        if (desc.task_id < 0) {
            const int error = errno;
            desc.task_id = -1;
            return -error;
        }
        return wait_until_running(desc);
    }

    static DigitalTwin *instantiate(int, char *[]) { return new DigitalTwin; }

    static int custom_command(int argc, char *argv[])
    {
        if (argc == 1 && std::strcmp(argv[0], "reset") == 0) {
            auto *instance = get_instance<DigitalTwin>(desc);
            if (instance) {
                const std::lock_guard<std::mutex> guard(instance->_session_mutex);
                instance->reset_session();
            }
            return instance ? 0 : 1;
        }
        return print_usage();
    }

    static int print_usage(const char * = nullptr)
    {
        PX4_INFO("dits {start|stop|status|reset}");
        return 1;
    }

    int print_status() override
    {
        PX4_INFO("UDP loopback port %u, protocol %u, double", unsigned(port), unsigned(version));
        PX4_INFO_RAW("Configuration SHA-256 %s\n", AE352_CONFIG_HASH);
        PX4_INFO_RAW("Controller build SHA-256 %s\n", AE352_BUILD_HASH);
        PX4_INFO("QGC Tuning: aR=%.2f aP=%.2f aY=%.2f aA=%.2f | XY=%.2fm/s Climb=%.2fm/s Yaw=%.1fd/s Tilt=%.1fd AutoLand=%.1fV ProfSrc=%d(%s)",
                 double(_param_dits_alp_roll.get()), double(_param_dits_alp_ptch.get()),
                 double(_param_dits_alp_yaw.get()), double(_param_dits_alp_alt.get()),
                 double(_param_dits_xy_max.get()), double(_param_dits_climb_max.get()),
                 double(_param_dits_yaw_max.get()), double(_param_dits_tilt_max.get()),
                 double(_param_dits_autoland_v.get()), int(_param_dits_prof_src.get()),
                 _profile.loaded ? "MicroSD" : "Compiled");
        return 0;
    }

    void run() override
    {
        const int fd = socket(AF_INET, SOCK_DGRAM, 0);
        if (fd < 0) {
            PX4_ERR("socket: %d", errno);
            return;
        }
        sockaddr_in address{};
        address.sin_family = AF_INET;
        address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        address.sin_port = htons(port);
        const timeval timeout{0, 20000};
        if (setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout)) < 0 ||
            bind(fd, reinterpret_cast<sockaddr *>(&address), sizeof(address)) < 0) {
            PX4_ERR("UDP setup: %d", errno);
            close(fd);
            return;
        }
        {
            const std::lock_guard<std::mutex> guard(_session_mutex);
            reset_session();
        }
        while (!should_exit()) {
            if (_parameter_update_sub.updated()) {
                parameter_update_s param_update;
                _parameter_update_sub.copy(&param_update);
                updateParams();
                sync_profile();
            }
            Packet request{};
            socklen_t address_size = sizeof(address);
            const ssize_t size = recvfrom(fd, request.data(), request.size(), MSG_TRUNC,
                                          reinterpret_cast<sockaddr *>(&address), &address_size);
            if (!should_exit() && size >= ssize_t(header_size + checksum_size) &&
                size <= ssize_t(request.size())) {
                const std::lock_guard<std::mutex> guard(_session_mutex);
                const ae352_tuning::RuntimeProfile *prof = _profile.loaded ? &_profile : nullptr;
                const auto tuning = current_tuning();
                Packet response{};
                const size_t length = _protocol.handle(request, size, response, nullptr, &tuning, -1.0, prof);
                if (length > 0) {
                    sendto(fd, response.data(), length, 0,
                           reinterpret_cast<sockaddr *>(&address), address_size);
                }
            }
        }
        close(fd);
    }

private:
    void reset_session()
    {
        _protocol.reset_session((uint64_t(_random()) << 32) | _random());
    }

    static bool load_compiled_profile(ae352_tuning::RuntimeProfile &out)
    {
#ifdef AE352_HAS_COMPILED_PROFILE
        return ae352_tuning::decode_runtime_profile(
            ae352_tuning::COMPILED_RUNTIME_PROFILE,
            sizeof(ae352_tuning::COMPILED_RUNTIME_PROFILE),
            out);
#else
        (void)out;
        return false;
#endif
    }

    void sync_profile()
    {
        if (_param_dits_prof_src.get() == 1) {
            if (!ae352_tuning::load_runtime_profile_file(ae352_tuning::DEFAULT_MICROSD_PROFILE_PATH, _profile) &&
                !load_compiled_profile(_profile)) {
                _profile = ae352_tuning::RuntimeProfile{};
            }
        } else if (!load_compiled_profile(_profile)) {
            _profile = ae352_tuning::RuntimeProfile{};
        }
    }

    ae352_tuning::RuntimeTuning current_tuning() const
    {
        const ae352_tuning::RuntimeProfile *prof = _profile.loaded ? &_profile : nullptr;
        return ae352_tuning::RuntimeTuning::resolve(
            double(_param_dits_alp_roll.get()),
            double(_param_dits_alp_ptch.get()),
            double(_param_dits_alp_yaw.get()),
            double(_param_dits_alp_alt.get()),
            double(_param_dits_xy_max.get()),
            double(_param_dits_climb_max.get()),
            double(_param_dits_yaw_max.get()),
            double(_param_dits_tilt_max.get()),
            double(_param_dits_autoland_v.get()),
            prof);
    }

    ae352_tuning::RuntimeProfile _profile{};
    std::mutex _session_mutex;
    std::mt19937 _random{std::random_device{}()};
    Session _protocol{monotonic_us};
    uORB::Subscription _parameter_update_sub{ORB_ID(parameter_update)};
    DEFINE_PARAMETERS(
        (ParamFloat<px4::params::DITS_ALP_ROLL>) _param_dits_alp_roll,
        (ParamFloat<px4::params::DITS_ALP_PTCH>) _param_dits_alp_ptch,
        (ParamFloat<px4::params::DITS_ALP_YAW>)  _param_dits_alp_yaw,
        (ParamFloat<px4::params::DITS_ALP_ALT>)  _param_dits_alp_alt,
        (ParamFloat<px4::params::DITS_XY_MAX>)   _param_dits_xy_max,
        (ParamFloat<px4::params::DITS_CLIMB_MAX>) _param_dits_climb_max,
        (ParamFloat<px4::params::DITS_YAW_MAX>)    _param_dits_yaw_max,
        (ParamFloat<px4::params::DITS_TILT_MAX>)   _param_dits_tilt_max,
        (ParamFloat<px4::params::DITS_AUTOLAND_V>) _param_dits_autoland_v,
        (ParamInt<px4::params::DITS_BMS_SRC>)      _param_dits_bms_src,
        (ParamInt<px4::params::DITS_PROF_SRC>)     _param_dits_prof_src
    )
};

ModuleBase::Descriptor DigitalTwin::desc{
    DigitalTwin::task_spawn, DigitalTwin::custom_command, DigitalTwin::print_usage,
};
}

extern "C" __EXPORT int dits_main(int argc, char *argv[])
{
    return ModuleBase::main(DigitalTwin::desc, argc, argv);
}
