#include "identity.hpp"

#include <drivers/drv_hrt.h>
#include <parameters/param.h>
#include <px4_platform_common/px4_config.h>
#include <px4_platform_common/module.h>
#include <px4_platform_common/module_params.h>
#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/topics/battery_status.h>
#include <uORB/topics/dits_battery.h>
#include <uORB/topics/dits_control_log.h>
#include <uORB/topics/input_rc.h>
#include <uORB/topics/manual_control_setpoint.h>
#include <uORB/topics/manual_control_switches.h>
#include <uORB/topics/parameter_update.h>
#ifdef CONFIG_DITS_MOTOR_OUTPUT
#include "dits_motor_output.hpp"
#include <uORB/topics/actuator_armed.h>
#include <uORB/topics/actuator_motors.h>
#include <uORB/topics/vehicle_command.h>
#include <uORB/topics/vehicle_status.h>
#endif
#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

extern "C" void ae352_reset(uint64_t epoch);
extern "C" int ae352_load_runtime_profile_file(const char *path);
extern "C" int ae352_load_compiled_runtime_profile();
extern "C" void ae352_clear_runtime_profile();
extern "C" int ae352_has_runtime_profile();
extern "C" int mc_pos_control_main(int argc, char *argv[]);
extern "C" int mc_att_control_main(int argc, char *argv[]);
extern "C" int mc_rate_control_main(int argc, char *argv[]);
extern "C" int control_allocator_main(int argc, char *argv[]);
#ifdef CONFIG_DRIVERS_ENNOID_BMS
extern "C" int ennoid_bms_main(int argc, char *argv[]);
#endif
extern "C" size_t ae352_packet_rc_supervised(
    const uint8_t *data, size_t size,
    uint8_t rc_valid, uint8_t arm_mapped, uint8_t arm_on,
    double forward, double right, double climb, double yaw,
    double alpha_roll, double alpha_pitch, double alpha_yaw, double alpha_alt,
    double xy_max_m_s, double climb_max_m_s, double yaw_max_deg_s, double tilt_max_deg,
    double autoland_v, double bms_voltage,
    uint8_t *output);
extern "C" size_t ae352_build_uorb_reply(
    const uint8_t *data, size_t size,
    const uint8_t *payload, size_t payload_len,
    uint8_t *output);

namespace {
constexpr char device[] = "/dev/ttyS4"; // FMUv6X TELEM2
constexpr uint8_t delimiter = 0x7e;
constexpr uint8_t escape = 0x7d;
constexpr size_t capacity = 512;

double read_be_f64(const uint8_t *p)
{
    uint64_t bits = 0;
    for (size_t i = 0; i < 8; ++i) {
        bits = (bits << 8) | p[i];
    }
    double v{};
    std::memcpy(&v, &bits, sizeof(v));
    return v;
}

uint32_t read_be_u32(const uint8_t *p)
{
    uint64_t v = 0;
    for (size_t i = 0; i < 8; ++i) {
        v = (v << 8) | p[i];
    }
    return static_cast<uint32_t>(v & 0xffffffffULL);
}

void write_be_u64(uint8_t *p, uint64_t v)
{
    for (size_t i = 8; i > 0; --i) {
        p[i - 1] = static_cast<uint8_t>(v & 0xffU);
        v >>= 8;
    }
}

void write_be_u32(uint8_t *p, uint32_t v)
{
    for (size_t i = 4; i > 0; --i) {
        p[i - 1] = static_cast<uint8_t>(v & 0xffU);
        v >>= 8;
    }
}

void write_be_f32(uint8_t *p, float v)
{
    uint32_t bits = 0;
    std::memcpy(&bits, &v, sizeof(bits));
    write_be_u32(p, bits);
}

class DigitalTwin final : public ModuleBase, public ModuleParams
{
public:
    DigitalTwin() : ModuleParams(nullptr)
#ifdef CONFIG_DITS_MOTOR_OUTPUT
        , _motor_params(this)
#endif
    {
        updateParams();
        sync_profile();
    }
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
                                          SCHED_PRIORITY_DEFAULT + 20, 16384,
                                          (px4_main_t)&run_trampoline, nullptr);
        if (desc.task_id < 0) {
            desc.task_id = -1;
            return -errno;
        }
        return wait_until_running(desc);
    }

    static DigitalTwin *instantiate(int, char *[]) { return new DigitalTwin; }
    static int custom_command(int argc, char *argv[])
    {
        if (argc >= 1 && std::strcmp(argv[0], "help") == 0) {
            return print_usage();
        }
        if (argc >= 1 && std::strcmp(argv[0], "bms") == 0) {
#ifdef CONFIG_DRIVERS_ENNOID_BMS
            char arg0[] = "ennoid_bms";
            char arg1[] = "status";
            char *av[] = {arg0, arg1, nullptr};
            return ennoid_bms_main(2, av);
#else
            PX4_ERR("Ennoid BMS driver is not part of this firmware (pil)");
            return 1;
#endif
        }
        return print_usage();
    }

    static int print_usage(const char * = nullptr)
    {
        PX4_INFO("dits commands:");
        PX4_INFO("  start / stop / status / help   - PIL controller on TELEM2 (/dev/ttyS4, 921600 baud)");
#ifdef CONFIG_DRIVERS_ENNOID_BMS
        PX4_INFO("  bms                            - Optional Ennoid BMS status on TELEM1 (/dev/ttyS6, 115200 baud)");
        PX4_INFO("  SD ULog (.ulg): logs battery_status, dits_battery, dits_control_log");
#else
        PX4_INFO("  SD ULog (.ulg): logs battery_status, dits_control_log");
#endif
#ifdef CONFIG_DITS_MOTOR_OUTPUT
        PX4_INFO("  Motor output (pilmotors): DITS_OUT_EN=1 default, armed by DITS host / FrSky Ch8, DITS_OUT_MAX cap");
#endif
        return 1;
    }

    int print_status() override
    {
        PX4_INFO("%s TELEM2, 921600 baud, protocol 1, double", device);
        PX4_INFO_RAW("Configuration SHA-256 %s\n", AE352_CONFIG_HASH);
        PX4_INFO_RAW("Controller build SHA-256 %s\n", AE352_BUILD_HASH);
        uORB::SubscriptionData<manual_control_setpoint_s> rc_sub{ORB_ID(manual_control_setpoint)};
        const manual_control_setpoint_s rc = rc_sub.get();
        const bool rc_ok = rc.valid &&
            rc.data_source == manual_control_setpoint_s::SOURCE_RC &&
            (hrt_absolute_time() - rc.timestamp) < 1000000ULL;
        PX4_INFO("FrSky RC setpoint: %s (R=%.2f P=%.2f Y=%.2f T=%.2f)",
                 rc_ok ? "ready" : "waiting/uncalibrated",
                 double(rc.roll), double(rc.pitch), double(rc.yaw), double(rc.throttle));
        uORB::SubscriptionData<input_rc_s> irc_sub{ORB_ID(input_rc)};
        const input_rc_s irc = irc_sub.get();
        const bool ch8_ok = !irc.rc_failsafe && !irc.rc_lost && irc.channel_count >= 8 &&
            (hrt_absolute_time() - irc.timestamp) < 1000000ULL;
        PX4_INFO("Ch8 spring arm switch: %s (pwm=%u, latch=%s)",
                 ch8_ok ? "ready" : "waiting",
                 ch8_ok ? unsigned(irc.values[7]) : 0U,
                 _ch8_arm_latched ? "ARMED" : "DISARMED");
        PX4_INFO("QGC Tuning: aR=%.2f aP=%.2f aY=%.2f aA=%.2f | XY=%.2fm/s Climb=%.2fm/s Yaw=%.1fd/s Tilt=%.1fd AutoLand=%.1fV BMS_SRC=%d PROF_SRC=%d(%dR)",
                 double(_param_dits_alp_roll.get()), double(_param_dits_alp_ptch.get()),
                 double(_param_dits_alp_yaw.get()), double(_param_dits_alp_alt.get()),
                 double(_param_dits_xy_max.get()), double(_param_dits_climb_max.get()),
                 double(_param_dits_yaw_max.get()), double(_param_dits_tilt_max.get()),
                 double(_param_dits_autoland_v.get()), int(_param_dits_bms_src.get()),
                 int(_param_dits_prof_src.get()), ae352_has_runtime_profile());
#ifdef CONFIG_DRIVERS_ENNOID_BMS
        uORB::SubscriptionData<dits_battery_s> dbatt_sub{ORB_ID(dits_battery)};
        const dits_battery_s dbatt = dbatt_sub.get();
        const bool bms_ok = dbatt.connected && (hrt_absolute_time() - dbatt.timestamp) < 1500000ULL;
        PX4_INFO("Ennoid BMS (TELEM1): %s (V=%.2fV I=%.2fA SoC=%.0f%%)",
                 bms_ok ? "connected" : "offline",
                 double(dbatt.voltage_v), double(dbatt.current_a), double(dbatt.soc_pct));
#endif
        uORB::SubscriptionData<battery_status_s> batt_sub{ORB_ID(battery_status)};
        const battery_status_s batt = batt_sub.get();
        const bool pwr_ok = batt.connected && (hrt_absolute_time() - batt.timestamp) < 1500000ULL;
        PX4_INFO("Power Module (battery_status): %s (V=%.2fV I=%.2fA SoC=%.0f%%)",
                 pwr_ok ? "connected" : "offline",
                 double(batt.voltage_v), double(batt.current_a), double(batt.remaining * 100.0f));
        const param_t arm_gesture = param_find("MAN_ARM_GESTURE");
        int32_t arm_gesture_val = -1;
        if (arm_gesture != PARAM_INVALID) {
            param_get(arm_gesture, &arm_gesture_val);
        }
        PX4_INFO("PIL safety: MAN_ARM_GESTURE=%d (MC pos/att/rate & control_allocator stopped on boot/start)",
                 int(arm_gesture_val));
#ifdef CONFIG_DITS_MOTOR_OUTPUT
        print_motor_status();
#endif
        return 0;
    }

    static void enforce_pil_safety()
    {
        const param_t arm_gesture = param_find("MAN_ARM_GESTURE");
        if (arm_gesture != PARAM_INVALID) {
            int32_t arm_gesture_val = 1;
            param_get(arm_gesture, &arm_gesture_val);
            if (arm_gesture_val != 0) {
                int32_t zero = 0;
                param_set(arm_gesture, &zero);
            }
        }
        auto stop_module = [](int (*entry)(int, char **), const char *name) {
            char arg0[32]{};
            char arg1[] = "stop";
            snprintf(arg0, sizeof(arg0), "%s", name);
            char *argv[] = {arg0, arg1, nullptr};
            entry(2, argv);
        };
        stop_module(mc_pos_control_main, "mc_pos_control");
        stop_module(mc_att_control_main, "mc_att_control");
        stop_module(mc_rate_control_main, "mc_rate_control");
        stop_module(control_allocator_main, "control_allocator");
    }

    void run() override
    {
#ifdef CONFIG_DITS_MOTOR_OUTPUT
        // Every exit path (stop, open/termios failure, link error) leaves the motor topic at NaN.
        struct MotorRelease {
            DigitalTwin &self;
            ~MotorRelease() { self.release_motors(); }
        } motor_release{*this};
#endif
        enforce_pil_safety();
        const int fd = open(device, O_RDWR | O_NOCTTY | O_NONBLOCK);
        if (fd < 0) {
            PX4_ERR("open %s: %d", device, errno);
            return;
        }
        termios options{};
        if (tcgetattr(fd, &options) < 0) {
            PX4_ERR("tcgetattr: %d", errno);
            close(fd);
            return;
        }
        options.c_iflag = 0;
        options.c_oflag = 0;
        options.c_lflag = 0;
        options.c_cflag &= ~(CSIZE | PARENB | CSTOPB | CRTSCTS);
        options.c_cflag |= CS8 | CLOCAL | CREAD;
        options.c_cc[VMIN] = 0;
        options.c_cc[VTIME] = 0;
        if (cfsetspeed(&options, B921600) < 0 || tcsetattr(fd, TCSANOW, &options) < 0) {
            PX4_ERR("TELEM2 termios setup: %d", errno);
            close(fd);
            return;
        }

        ae352_reset(hrt_absolute_time());
        pollfd input{fd, POLLIN, 0};
        while (!should_exit()) {
            const int ready = poll(&input, 1, 20);
            if ((ready < 0 && errno != EINTR) || (input.revents & (POLLERR | POLLHUP | POLLNVAL))) {
                break;
            }
            update_inputs(hrt_absolute_time());
            if (ready > 0 && (input.revents & POLLIN)) {
                uint8_t bytes[256];
                bool io_err = false;
                while (true) {
                    const ssize_t count = read(fd, bytes, sizeof(bytes));
                    if (count < 0) {
                        if (errno != EAGAIN && errno != EINTR) {
                            io_err = true;
                        }
                        break;
                    }
                    if (count == 0) {
                        break;
                    }
                    for (ssize_t i = 0; i < count; ++i) {
                        consume(fd, bytes[i]);
                    }
                }
                if (io_err) {
                    break;
                }
            }
#ifdef CONFIG_DITS_MOTOR_OUTPUT
            motor_tick(hrt_absolute_time());
#endif
        }
        close(fd);
    }

private:
    void update_inputs(hrt_abstime now)
    {
        if (_parameter_update_sub.updated()) {
            parameter_update_s param_update;
            _parameter_update_sub.copy(&param_update);
            updateParams();
            sync_profile();
        }
        _rc_sub.update(&_rc);
        _sw_sub.update(&_sw);
        _input_rc_sub.update(&_input_rc);
        _battery_sub.update(&_battery);
        _dits_battery_sub.update(&_dits_battery);
        _ctrl_log_sub.update(&_ctrl_log);
#ifdef CONFIG_DITS_MOTOR_OUTPUT
        _motors_sub.update(&_motors_latest);
#endif

        const bool input_ok = !_input_rc.rc_failsafe && !_input_rc.rc_lost &&
            _input_rc.channel_count >= 8 && (now - _input_rc.timestamp) < 1000000ULL;
        const bool ch8_high = input_ok && _input_rc.values[7] > 1650 && _input_rc.values[7] < 2500;
        const bool ch8_low = !input_ok || _input_rc.values[7] < 1500;

        if (ch8_high) {
            if (!_ch8_holding) {
                _ch8_holding = true;
                _ch8_press_us = now;
                _ch8_triggered = false;
                _ch8_mismatch_since = 0;
            } else if (!_ch8_triggered && (now - _ch8_press_us) >= 1000000ULL) {
                _ch8_triggered = true;
                _ch8_arm_latched = !_ch8_arm_latched;
                _ch8_mismatch_since = 0;
            }
        } else if (ch8_low) {
            _ch8_holding = false;
            _ch8_triggered = false;
        }

        if (!_ch8_holding && _has_host_armed && _last_host_pkt_us != 0 && (now - _last_host_pkt_us) < 200000ULL) {
            if (_host_armed != _ch8_arm_latched) {
                if (_ch8_mismatch_since == 0) {
                    _ch8_mismatch_since = now;
                } else if ((now - _ch8_mismatch_since) >= 400000ULL) {
                    _ch8_arm_latched = _host_armed;
                    _ch8_mismatch_since = 0;
                }
            } else {
                _ch8_mismatch_since = 0;
            }
        } else {
            _ch8_mismatch_since = 0;
        }
    }

    void consume(int fd, uint8_t byte)
    {
        if (byte == delimiter) {
            if (_collecting && !_escaped && _size) {
                const hrt_abstime now = hrt_absolute_time();
                update_inputs(now);
                if (_size == 36 && _request[5] == 7) {
                    uint8_t uorb_payload[161]{};
                    uint8_t reply[capacity];
                    pack_uorb_snapshot(now, uorb_payload);
                    const size_t uorb_size = ae352_build_uorb_reply(
                        _request, _size, uorb_payload, sizeof(uorb_payload), reply);
                    if (uorb_size > 0) {
                        send_frame(fd, reply, uorb_size);
                    }
                    _size = 0;
                    _escaped = false;
                    _collecting = true;
                    return;
                }
                const bool rc_ok = _rc.valid &&
                    _rc.data_source == manual_control_setpoint_s::SOURCE_RC &&
                    (now - _rc.timestamp) < 1000000ULL &&
                    std::isfinite(_rc.roll) && std::isfinite(_rc.pitch) &&
                    std::isfinite(_rc.yaw) && std::isfinite(_rc.throttle);
                const bool ch8_available = !_input_rc.rc_failsafe && !_input_rc.rc_lost &&
                    _input_rc.channel_count >= 8 && (now - _input_rc.timestamp) < 1000000ULL;
                const uint8_t arm_mapped = ch8_available
                    ? 1
                    : ((_sw.arm_switch != manual_control_switches_s::SWITCH_POS_NONE) ? 1 : 0);
                const uint8_t arm_on = ch8_available
                    ? (_ch8_arm_latched ? 1 : 0)
                    : ((_sw.arm_switch == manual_control_switches_s::SWITCH_POS_ON) ? 1 : 0);
                const int bms_src = int(_param_dits_bms_src.get());
                const bool ennoid_ok = _dits_battery.connected &&
                    (now - _dits_battery.timestamp) < 1500000ULL && _dits_battery.voltage_v > 5.0f;
                const bool pwr_mod_ok = _battery.connected &&
                    (now - _battery.timestamp) < 1500000ULL && _battery.voltage_v > 5.0f;
                const double bms_voltage =
                    (bms_src == 1 && ennoid_ok) ? double(_dits_battery.voltage_v) :
                    ((bms_src == 2 && pwr_mod_ok) ? double(_battery.voltage_v) : -1.0);
                uint8_t reply[capacity];
                const size_t size = ae352_packet_rc_supervised(
                    _request, _size, rc_ok ? 1 : 0, arm_mapped, arm_on,
                    rc_ok ? double(_rc.pitch) : 0.0,
                    rc_ok ? double(_rc.roll) : 0.0,
                    rc_ok ? double(_rc.throttle) : 0.0,
                    rc_ok ? double(_rc.yaw) : 0.0,
                    double(_param_dits_alp_roll.get()),
                    double(_param_dits_alp_ptch.get()),
                    double(_param_dits_alp_yaw.get()),
                    double(_param_dits_alp_alt.get()),
                    double(_param_dits_xy_max.get()),
                    double(_param_dits_climb_max.get()),
                    double(_param_dits_yaw_max.get()),
                    double(_param_dits_tilt_max.get()),
                    double(_param_dits_autoland_v.get()),
                    bms_voltage,
                    reply);
                if (size) {
                    if (size >= 36 && reply[5] != 255) {
                        const uint8_t kind = reply[5] & 0x7f;
                        if (kind == 4 && _size == 32 + 130 + 4) {
                            const bool step_armed = (_request[32 + 128] != 0);
                            if ((!_has_host_armed || step_armed != _prev_host_armed) && !_ch8_holding) {
                                _ch8_arm_latched = step_armed;
                                _ch8_mismatch_since = 0;
                            }
                            _prev_host_armed = step_armed;
                            _has_host_armed = true;
                            _host_armed = step_armed;
                            _last_host_pkt_us = now;
                            publish_control_log(now, false, _host_armed, reply, bms_voltage);
                        } else if (kind == 3 && _size == 32 + 161 + 4) {
                            const bool step_armed = (_request[32 + 160] != 0);
                            _prev_host_armed = step_armed;
                            _has_host_armed = true;
                            _host_armed = step_armed;
                            _last_host_pkt_us = now;
                            publish_control_log(now, true, step_armed, reply, bms_voltage);
                        } else if (kind == 5 && _size == 32 + 1 + 4) {
                            _has_host_armed = true;
                            _host_armed = (_request[32] != 0);
                            _last_host_pkt_us = now;
                        } else if (kind == 2 && _size == 32 + 64 + 4) {
                            _has_host_armed = false;
                            _host_armed = false;
                            _prev_host_armed = false;
                            _ch8_arm_latched = false;
                            _ch8_mismatch_since = 0;
                            _last_host_pkt_us = 0;
                        }
                    }
#ifdef CONFIG_DITS_MOTOR_OUTPUT
                    note_motor_reply(now, reply, size);
#endif
                    send_frame(fd, reply, size);
                }
#ifdef CONFIG_DITS_MOTOR_OUTPUT
                else {
                    note_bad_frame();
                }
#endif
            }
            _size = 0;
            _escaped = false;
            _collecting = true;
            return;
        }
        if (!_collecting) {
            return;
        }
        if (_escaped) {
            byte ^= 0x20;
            _escaped = false;
            if (byte != delimiter && byte != escape) {
                _collecting = false;
                return;
            }
        } else if (byte == escape) {
            _escaped = true;
            return;
        }
        if (_size == capacity) {
            _collecting = false;
            return;
        }
        _request[_size++] = byte;
    }

    void send_frame(int fd, const uint8_t *reply, size_t size)
    {
        uint8_t frame[2 * capacity + 2];
        size_t length = 0;
        frame[length++] = delimiter;
        for (size_t i = 0; i < size; ++i) {
            const uint8_t byte = reply[i];
            if (byte == delimiter || byte == escape) {
                frame[length++] = escape;
                frame[length++] = byte ^ 0x20;
            } else {
                frame[length++] = byte;
            }
        }
        frame[length++] = delimiter;

        const auto deadline = hrt_absolute_time() + 20000;
        size_t sent = 0;
        while (sent < length && !should_exit() && hrt_absolute_time() < deadline) {
            pollfd output{fd, POLLOUT, 0};
            if (poll(&output, 1, 2) > 0 && (output.revents & POLLOUT)) {
                const ssize_t count = write(fd, frame + sent, length - sent);
                if (count > 0) {
                    sent += count;
                } else if (count < 0 && errno != EAGAIN && errno != EINTR) {
                    return;
                }
            }
        }
    }

    void publish_control_log(hrt_abstime now, bool is_step_cmd, bool armed_req, const uint8_t *reply, double bms_voltage)
    {
        dits_control_log_s log{};
        log.timestamp = now;
        log.seq_id = read_be_u32(_request + 16);
        log.armed = armed_req;
        const uint8_t *in = _request + 32;
        for (int i = 0; i < 3; ++i) {
            log.pos_ned[i] = float(read_be_f64(in + i * 8));
            log.att_rad[i] = float(read_be_f64(in + (3 + i) * 8));
            log.vel_ned[i] = float(read_be_f64(in + (6 + i) * 8));
            log.rates_rad_s[i] = float(read_be_f64(in + (9 + i) * 8));
        }
        double v_pkt = 0.0;
        if (is_step_cmd) {
            for (int i = 0; i < 6; ++i) {
                log.cmd[i] = float(read_be_f64(in + (12 + i) * 8));
            }
            v_pkt = read_be_f64(in + 18 * 8);
        } else {
            const uint8_t *out_rc = reply + 32;
            for (int i = 0; i < 6; ++i) {
                log.cmd[i] = float(read_be_f64(out_rc + 185 + i * 8));
            }
            v_pkt = read_be_f64(in + 14 * 8);
        }
        const uint8_t *out = reply + 32;
        for (int i = 0; i < 8; ++i) {
            log.throttles[i] = float(read_be_f64(out + (6 + i) * 8));
        }
        log.rc_axes[0] = float(_rc.pitch);
        log.rc_axes[1] = float(_rc.roll);
        log.rc_axes[2] = float(_rc.throttle);
        log.rc_axes[3] = float(_rc.yaw);
        log.v_batt_used = float(bms_voltage > 0.0 ? bms_voltage : v_pkt);
        const double autoland_v = double(_param_dits_autoland_v.get());
        log.autoland_active = armed_req && (autoland_v > 0.0) && (double(log.v_batt_used) <= autoland_v);
        _ctrl_log_pub.publish(log);
    }

    void pack_uorb_snapshot(hrt_abstime now, uint8_t *out)
    {
        const bool ctrl_valid = (_ctrl_log.timestamp != 0) && (now - _ctrl_log.timestamp) < 2000000ULL;
        const bool ennoid_ok = _dits_battery.connected && (now - _dits_battery.timestamp) < 1500000ULL;
        const bool pwr_mod_ok = _battery.connected && (now - _battery.timestamp) < 1500000ULL;
        const bool bms_ok = ennoid_ok || pwr_mod_ok;
        const float real_v = ennoid_ok ? _dits_battery.voltage_v : (pwr_mod_ok ? _battery.voltage_v : float(NAN));
        const float real_a = ennoid_ok ? _dits_battery.current_a : (pwr_mod_ok ? _battery.current_a : float(NAN));
        bool px4_armed = false;
        bool motors_active = false;
#ifdef CONFIG_DITS_MOTOR_OUTPUT
        _vehicle_status_sub.update(&_vehicle_status);
        _actuator_armed_sub.update(&_actuator_armed);
        px4_armed = (_vehicle_status.arming_state == vehicle_status_s::ARMING_STATE_ARMED) && _actuator_armed.armed;
        motors_active = _motors_active;
#endif
        const uint8_t flags =
            (ctrl_valid ? 1U : 0U) |
            (_ctrl_log.armed ? 2U : 0U) |
            (_ctrl_log.autoland_active ? 4U : 0U) |
            (px4_armed ? 8U : 0U) |
            (motors_active ? 16U : 0U) |
            (bms_ok ? 32U : 0U);
        write_be_u64(out, _ctrl_log.timestamp);
        write_be_u32(out + 8, _ctrl_log.seq_id);
        out[12] = flags;
        size_t idx = 0;
        auto push = [&](float v) {
            write_be_f32(out + 13 + idx * 4, v);
            ++idx;
        };
        for (int i = 0; i < 3; ++i) { push(_ctrl_log.pos_ned[i]); }
        for (int i = 0; i < 3; ++i) { push(_ctrl_log.vel_ned[i]); }
        for (int i = 0; i < 3; ++i) { push(_ctrl_log.att_rad[i]); }
        for (int i = 0; i < 3; ++i) { push(_ctrl_log.rates_rad_s[i]); }
        for (int i = 0; i < 6; ++i) { push(_ctrl_log.cmd[i]); }
        for (int i = 0; i < 8; ++i) { push(_ctrl_log.throttles[i]); }
#ifdef CONFIG_DITS_MOTOR_OUTPUT
        for (int i = 0; i < 8; ++i) { push(_motors_latest.control[i]); }
#else
        for (int i = 0; i < 8; ++i) { push(NAN); }
#endif
        push(_ctrl_log.v_batt_used);
        push(bms_ok ? real_v : float(NAN));
        push(bms_ok ? real_a : float(NAN));
    }

    void sync_profile()
    {
        if (_param_dits_prof_src.get() == 1) {
            if (!ae352_load_runtime_profile_file("/fs/microsd/ae352/profile.bin") &&
                !ae352_load_compiled_runtime_profile()) {
                ae352_clear_runtime_profile();
            }
        } else if (!ae352_load_compiled_runtime_profile()) {
            ae352_clear_runtime_profile();
        }
    }

#ifdef CONFIG_DITS_MOTOR_OUTPUT
    // Per-motor ESC scales and output cap; kept in a child so the shared parameter block is unchanged.
    class MotorParams final : public ModuleParams
    {
    public:
        explicit MotorParams(ModuleParams *parent) : ModuleParams(parent) {}

        bool enabled() const { return _out_en.get() == 1; }
        float cap() const { return _out_max.get(); }
        void scales(float out[dits_motor::kMotorSlots]) const
        {
            out[0] = _scl1.get();   out[1] = _scl2.get();   out[2] = _scl3.get();   out[3] = _scl4.get();
            out[4] = _scl5.get();   out[5] = _scl6.get();   out[6] = _scl7.get();   out[7] = _scl8.get();
            out[8] = _scl9.get();   out[9] = _scl10.get();  out[10] = _scl11.get(); out[11] = _scl12.get();
        }

    private:
        DEFINE_PARAMETERS(
            (ParamInt<px4::params::DITS_OUT_EN>)      _out_en,
            (ParamFloat<px4::params::DITS_OUT_MAX>)   _out_max,
            (ParamFloat<px4::params::DITS_ESC_SCL1>)  _scl1,
            (ParamFloat<px4::params::DITS_ESC_SCL2>)  _scl2,
            (ParamFloat<px4::params::DITS_ESC_SCL3>)  _scl3,
            (ParamFloat<px4::params::DITS_ESC_SCL4>)  _scl4,
            (ParamFloat<px4::params::DITS_ESC_SCL5>)  _scl5,
            (ParamFloat<px4::params::DITS_ESC_SCL6>)  _scl6,
            (ParamFloat<px4::params::DITS_ESC_SCL7>)  _scl7,
            (ParamFloat<px4::params::DITS_ESC_SCL8>)  _scl8,
            (ParamFloat<px4::params::DITS_ESC_SCL9>)  _scl9,
            (ParamFloat<px4::params::DITS_ESC_SCL10>) _scl10,
            (ParamFloat<px4::params::DITS_ESC_SCL11>) _scl11,
            (ParamFloat<px4::params::DITS_ESC_SCL12>) _scl12
        )
    };

    bool ch8_available(hrt_abstime now) const
    {
        return !_input_rc.rc_failsafe && !_input_rc.rc_lost &&
               _input_rc.channel_count >= 8 && (now - _input_rc.timestamp) < 1000000ULL;
    }

    bool effective_host_armed(hrt_abstime now) const
    {
        if (!_reply_host_armed) {
            return false;
        }
        if (_last_reply_kind == 4 && ch8_available(now)) {
            return _ch8_arm_latched;
        }
        return true;
    }

    void send_commander_arm_disarm(hrt_abstime now, bool arm)
    {
        vehicle_command_s cmd{};
        cmd.timestamp = now;
        cmd.command = vehicle_command_s::VEHICLE_CMD_COMPONENT_ARM_DISARM;
        cmd.param1 = arm ? float(vehicle_command_s::ARMING_ACTION_ARM)
                         : float(vehicle_command_s::ARMING_ACTION_DISARM);
        cmd.param2 = 21196.0f; // Force arm/disarm: bypass PX4 preflight/in-flight checks on bench
        const uint8_t sys_id = _vehicle_status.system_id ? _vehicle_status.system_id : 1;
        const uint16_t comp_id = _vehicle_status.component_id ? _vehicle_status.component_id : 1;
        cmd.target_system = sys_id;
        cmd.target_component = comp_id;
        cmd.source_system = sys_id;
        cmd.source_component = comp_id;
        cmd.from_external = false;
        _vehicle_cmd_pub.publish(cmd);
        _last_arm_cmd_us = now;
        _last_arm_cmd_sent = arm;
        _has_arm_cmd_sent = true;
    }

    // A valid, sequence-checked Step/StepRC reply is the only event that can make a motor value finite.
    void note_motor_reply(hrt_abstime now, const uint8_t *reply, size_t size)
    {
        if (size < 36) {
            return;
        }
        if (reply[5] == 255) {
            _reply_valid = false;
            _reply_bad = true;
            motor_tick(now);
            return;
        }
        const uint8_t kind = reply[5] & 0x7f;
        if (kind == 2) {
            _last_reply_kind = 2;
            _reply_valid = false;
            _reply_bad = false;
            _reply_host_armed = false;
            motor_tick(now);
        } else if ((kind == 3 && _size == 32 + 161 + 4) || (kind == 4 && _size == 32 + 130 + 4)) {
            const uint8_t *out = reply + 32;
            for (size_t i = 0; i < dits_motor::kWireRotors; ++i) {
                _reply_throttles[i] = read_be_f64(out + (6 + i) * 8);
            }
            _last_reply_kind = kind;
            _reply_host_armed = (kind == 3) ? (_request[32 + 160] != 0) : (_request[32 + 128] != 0);
            _reply_us = now;
            _reply_valid = true;
            _reply_bad = false;
            motor_tick(now, true);
        } else if (kind == 5 && _size == 32 + 1 + 4) {
            _last_reply_kind = 5;
            if (_request[32] == 0) {
                _reply_host_armed = false;
                motor_tick(now);
            }
        }
    }

    void note_bad_frame()
    {
        _reply_valid = false;
        _reply_bad = true;
        motor_tick(hrt_absolute_time());
    }

    dits_motor::Gate build_gate(hrt_abstime now) const
    {
        dits_motor::Gate gate{};
        gate.out_enabled = _motor_params.enabled();
        gate.commander_armed = (_vehicle_status.arming_state == vehicle_status_s::ARMING_STATE_ARMED) &&
                               _actuator_armed.armed;
        gate.lockdown = _actuator_armed.lockdown;
        gate.kill = _actuator_armed.kill;
        gate.termination = _actuator_armed.termination;
        gate.esc_calibration = _actuator_armed.in_esc_calibration_mode;
        gate.reply_valid = _reply_valid;
        gate.reply_bad = _reply_bad;
        gate.host_armed = effective_host_armed(now);
        gate.reply_age_us = (_reply_valid && now >= _reply_us) ? (now - _reply_us) : 0;
        const int profile_rotors = ae352_has_runtime_profile();
        gate.rotor_count = profile_rotors > 0 ? uint32_t(profile_rotors) : uint32_t(dits_motor::kWireRotors);
        return gate;
    }

    void motor_tick(hrt_abstime now, bool new_reply = false)
    {
        _vehicle_status_sub.update(&_vehicle_status);
        _actuator_armed_sub.update(&_actuator_armed);

        const dits_motor::Gate gate = build_gate(now);
        const bool want_arm =
            gate.out_enabled &&
            (gate.rotor_count > 0 && gate.rotor_count <= dits_motor::kWireRotors && gate.rotor_count <= dits_motor::kMotorSlots) &&
            !gate.lockdown && !gate.kill && !gate.termination && !gate.esc_calibration &&
            !gate.reply_bad && gate.reply_valid && (gate.reply_age_us <= dits_motor::kMaxReplyAgeUs) &&
            gate.host_armed;

        if (want_arm) {
            if (_want_arm_since_us == 0) {
                _want_arm_since_us = now;
            }
        } else {
            _want_arm_since_us = 0;
        }

        if (want_arm != gate.commander_armed) {
            if (!_has_arm_cmd_sent || want_arm != _last_arm_cmd_sent || (now - _last_arm_cmd_us) >= 250000ULL) {
                send_commander_arm_disarm(now, want_arm);
            }
        }

        float scales[dits_motor::kMotorSlots];
        _motor_params.scales(scales);
        actuator_motors_s motors{};
        const dits_motor::Reason reason = dits_motor::compute(gate, _reply_throttles, scales, _motor_params.cap(), motors.control);
        const bool finite = (reason == dits_motor::Reason::Ok);

        if (reason != _last_reason) {
            ++_reason_counts[size_t(reason)];
        }

        const bool armed_and_enabled = gate.out_enabled && gate.commander_armed;
        const bool arm_handoff_stalled =
            want_arm && !gate.commander_armed && _want_arm_since_us != 0 && (now - _want_arm_since_us) >= 500000ULL;

        if ((armed_and_enabled || arm_handoff_stalled) && !finite && reason != dits_motor::Reason::HostDisarmed &&
            (now - _last_warn_us) >= 2000000ULL) {
            _last_warn_us = now;
            PX4_WARN("DITS motor output held at NaN/disarmed: %s", dits_motor::reason_name(reason));
        }

        _last_reason = reason;

        // Disabled firmware state stays silent: nothing is published until a finite value has been sent.
        const bool heartbeat = armed_and_enabled && (now - _last_publish_us) >= 200000ULL;

        // Finite values go out once per valid reply; NaN goes out on every transition and as a heartbeat while armed.
        if ((finite && new_reply) || (!finite && (_motors_active || heartbeat))) {
            motors.timestamp = now;
            motors.timestamp_sample = finite ? _reply_us : now;
            motors.reversible_flags = 0;
            _motors_pub.publish(motors);
            _last_publish_us = now;

            if (finite) {
                ++_published_finite;

            } else {
                ++_published_nan;
            }

            _motors_active = finite;
        }
    }

    void release_motors()
    {
        _reply_valid = false;
        _reply_host_armed = false;
        _want_arm_since_us = 0;

        if (_motors_active) {
            actuator_motors_s motors{};

            for (float &value : motors.control) {
                value = NAN;
            }

            motors.timestamp = hrt_absolute_time();
            motors.timestamp_sample = motors.timestamp;
            _motors_pub.publish(motors);
            ++_published_nan;
            _motors_active = false;
        }

        _vehicle_status_sub.update(&_vehicle_status);
        _actuator_armed_sub.update(&_actuator_armed);
        if ((_vehicle_status.arming_state == vehicle_status_s::ARMING_STATE_ARMED) || _actuator_armed.armed) {
            send_commander_arm_disarm(hrt_absolute_time(), false);
        }
    }

    void print_motor_status()
    {
        const hrt_abstime now = hrt_absolute_time();
        _vehicle_status_sub.update(&_vehicle_status);
        _actuator_armed_sub.update(&_actuator_armed);
        const dits_motor::Gate gate = build_gate(now);
        const dits_motor::Reason cur_reason = dits_motor::evaluate(gate);
        float scales[dits_motor::kMotorSlots];
        _motor_params.scales(scales);
        PX4_INFO("Motor output (pilmotors): DITS_OUT_EN=%d DITS_OUT_MAX=%.2f state=%s cur_reason=%s last_reason=%s",
                 _motor_params.enabled() ? 1 : 0, double(_motor_params.cap()),
                 _motors_active ? "PUBLISHING" : "NaN/disarmed",
                 dits_motor::reason_name(cur_reason), dits_motor::reason_name(_last_reason));
        PX4_INFO("  Arm sync: host_pkt=%s (has=%d kind=%u) reply_arm=%d ch8_latch=%s eff_arm=%s cmd_sent=%s",
                 _host_armed ? "ARMED" : "DISARMED", _has_host_armed ? 1 : 0, unsigned(_last_reply_kind),
                 _reply_host_armed ? 1 : 0, _ch8_arm_latched ? "ARMED" : "DISARMED",
                 gate.host_armed ? "ARMED" : "DISARMED",
                 _has_arm_cmd_sent ? (_last_arm_cmd_sent ? "ARM" : "DISARM") : "none");
        PX4_INFO("  Commander: arming_state=%u armed=%d safety_off=%d lockdown=%d kill=%d term=%d esc_cal=%d",
                 unsigned(_vehicle_status.arming_state), _actuator_armed.armed ? 1 : 0,
                 _vehicle_status.safety_off ? 1 : 0, _actuator_armed.lockdown ? 1 : 0,
                 _actuator_armed.kill ? 1 : 0, _actuator_armed.termination ? 1 : 0,
                 _actuator_armed.in_esc_calibration_mode ? 1 : 0);
        PX4_INFO("  Reply: valid=%d bad=%d age_ms=%.1f rotors=%u",
                 _reply_valid ? 1 : 0, _reply_bad ? 1 : 0,
                 double(gate.reply_age_us) / 1000.0, unsigned(gate.rotor_count));
        PX4_INFO("  ESC scale: %.3f %.3f %.3f %.3f %.3f %.3f %.3f %.3f %.3f %.3f %.3f %.3f",
                 double(scales[0]), double(scales[1]), double(scales[2]), double(scales[3]),
                 double(scales[4]), double(scales[5]), double(scales[6]), double(scales[7]),
                 double(scales[8]), double(scales[9]), double(scales[10]), double(scales[11]));
        PX4_INFO("  published finite=%u nan=%u", unsigned(_published_finite), unsigned(_published_nan));

        for (size_t i = 0; i < size_t(dits_motor::Reason::Count); ++i) {
            PX4_INFO("  gate entries %-34s %u", dits_motor::reason_name(dits_motor::Reason(i)), unsigned(_reason_counts[i]));
        }
    }

    MotorParams _motor_params;
    uORB::Subscription _vehicle_status_sub{ORB_ID(vehicle_status)};
    uORB::Subscription _actuator_armed_sub{ORB_ID(actuator_armed)};
    uORB::Subscription _motors_sub{ORB_ID(actuator_motors)};
    uORB::Publication<actuator_motors_s> _motors_pub{ORB_ID(actuator_motors)};
    uORB::Publication<vehicle_command_s> _vehicle_cmd_pub{ORB_ID(vehicle_command)};
    vehicle_status_s _vehicle_status{};
    actuator_armed_s _actuator_armed{};
    actuator_motors_s _motors_latest{};
    double _reply_throttles[dits_motor::kWireRotors]{};
    hrt_abstime _reply_us{};
    hrt_abstime _last_warn_us{};
    hrt_abstime _last_publish_us{};
    hrt_abstime _last_arm_cmd_us{};
    hrt_abstime _want_arm_since_us{};
    uint32_t _reason_counts[size_t(dits_motor::Reason::Count)]{};
    uint32_t _published_finite{};
    uint32_t _published_nan{};
    dits_motor::Reason _last_reason{dits_motor::Reason::HostDisarmed};
    uint8_t _last_reply_kind{};
    bool _reply_valid{};
    bool _reply_bad{};
    bool _reply_host_armed{};
    bool _motors_active{};
    bool _has_arm_cmd_sent{};
    bool _last_arm_cmd_sent{};
#endif

    uORB::Subscription _parameter_update_sub{ORB_ID(parameter_update)};
    uORB::Subscription _rc_sub{ORB_ID(manual_control_setpoint)};
    uORB::Subscription _sw_sub{ORB_ID(manual_control_switches)};
    uORB::Subscription _input_rc_sub{ORB_ID(input_rc)};
    uORB::Subscription _battery_sub{ORB_ID(battery_status)};
    uORB::Subscription _dits_battery_sub{ORB_ID(dits_battery)};
    uORB::Subscription _ctrl_log_sub{ORB_ID(dits_control_log)};
    uORB::Publication<dits_control_log_s> _ctrl_log_pub{ORB_ID(dits_control_log)};
    DEFINE_PARAMETERS(
        (ParamFloat<px4::params::DITS_ALP_ROLL>)   _param_dits_alp_roll,
        (ParamFloat<px4::params::DITS_ALP_PTCH>)   _param_dits_alp_ptch,
        (ParamFloat<px4::params::DITS_ALP_YAW>)    _param_dits_alp_yaw,
        (ParamFloat<px4::params::DITS_ALP_ALT>)    _param_dits_alp_alt,
        (ParamFloat<px4::params::DITS_XY_MAX>)     _param_dits_xy_max,
        (ParamFloat<px4::params::DITS_CLIMB_MAX>)  _param_dits_climb_max,
        (ParamFloat<px4::params::DITS_YAW_MAX>)    _param_dits_yaw_max,
        (ParamFloat<px4::params::DITS_TILT_MAX>)   _param_dits_tilt_max,
        (ParamFloat<px4::params::DITS_AUTOLAND_V>) _param_dits_autoland_v,
        (ParamInt<px4::params::DITS_BMS_SRC>)      _param_dits_bms_src,
        (ParamInt<px4::params::DITS_PROF_SRC>)     _param_dits_prof_src
    )
    manual_control_setpoint_s _rc{};
    manual_control_switches_s _sw{};
    input_rc_s _input_rc{};
    battery_status_s _battery{};
    dits_battery_s _dits_battery{};
    dits_control_log_s _ctrl_log{};
    volatile bool _ch8_arm_latched{false};
    hrt_abstime _ch8_press_us{};
    hrt_abstime _ch8_mismatch_since{};
    hrt_abstime _last_host_pkt_us{};
    bool _ch8_holding{};
    bool _ch8_triggered{};
    bool _has_host_armed{};
    bool _host_armed{};
    bool _prev_host_armed{};
    uint8_t _request[capacity]{};
    size_t _size{};
    bool _escaped{};
    bool _collecting{};
};

ModuleBase::Descriptor DigitalTwin::desc{
    DigitalTwin::task_spawn, DigitalTwin::custom_command, DigitalTwin::print_usage,
};
}

extern "C" __EXPORT int dits_main(int argc, char *argv[])
{
    return ModuleBase::main(DigitalTwin::desc, argc, argv);
}
