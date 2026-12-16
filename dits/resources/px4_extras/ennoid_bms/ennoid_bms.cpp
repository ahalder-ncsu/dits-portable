#include <drivers/drv_hrt.h>
#include <parameters/param.h>
#include <px4_platform_common/log.h>
#include <px4_platform_common/module.h>
#include <uORB/Publication.hpp>
#include <uORB/PublicationMulti.hpp>
#include <uORB/topics/dits_battery.h>
#include <uORB/topics/battery_status.h>

#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

namespace {
constexpr char bms_device[] = "/dev/ttyS6"; // FMUv6X TELEM1
constexpr uint8_t req_cmd[6] = {2, 1, 157, 82, 20, 3}; // COMM_EBMS_GET_VALUES + CRC16 + stop
constexpr size_t frame_len = 79;
constexpr size_t payload_len = 74;
constexpr hrt_abstime req_period_us = 50000ULL;      // 20 Hz polling
constexpr hrt_abstime byte_timeout_us = 50000ULL;    // 50 ms frame reset
constexpr hrt_abstime stale_timeout_us = 1000000ULL; // 1.0 s stale disconnect
constexpr float safety_cutoff_v = 2.7f * 12.0f;      // 32.4 V

int32_t read_i32_be(const uint8_t *p)
{
    const uint32_t raw = (uint32_t(p[0]) << 24) | (uint32_t(p[1]) << 16) |
                         (uint32_t(p[2]) << 8) | uint32_t(p[3]);
    int32_t value{};
    std::memcpy(&value, &raw, sizeof(value));
    return value;
}

int16_t read_i16_be(const uint8_t *p)
{
    const uint16_t raw = uint16_t((uint16_t(p[0]) << 8) | uint16_t(p[1]));
    int16_t value{};
    std::memcpy(&value, &raw, sizeof(value));
    return value;
}

uint16_t crc16_ccitt(const uint8_t *buf, size_t n)
{
    uint16_t c = 0;
    for (size_t i = 0; i < n; ++i) {
        c ^= uint16_t(buf[i]) << 8;
        for (int k = 0; k < 8; ++k) {
            c = (c & 0x8000U) ? uint16_t((c << 1) ^ 0x1021U) : uint16_t(c << 1);
        }
    }
    return c;
}

class EnnoidBms final : public ModuleBase
{
public:
    static Descriptor desc;

    static int run_trampoline(int argc, char *argv[])
    {
        return ModuleBase::run_trampoline_impl(desc, [](int ac, char *av[]) -> ModuleBase * {
            return instantiate(ac, av);
        }, argc, argv);
    }

    static int task_spawn(int, char *[])
    {
        desc.task_id = px4_task_spawn_cmd("ennoid_bms", SCHED_DEFAULT,
                                          SCHED_PRIORITY_DEFAULT, 4096,
                                          (px4_main_t)&run_trampoline, nullptr);
        if (desc.task_id < 0) {
            desc.task_id = -1;
            return -errno;
        }
        return wait_until_running(desc);
    }

    static EnnoidBms *instantiate(int, char *[]) { return new EnnoidBms; }
    static int custom_command(int, char *[]) { return print_usage(); }

    static int print_usage(const char * = nullptr)
    {
        PX4_INFO("ennoid_bms {start|stop|status}; polls Ennoid BMS on TELEM1 (/dev/ttyS6, 115200 baud)");
        return 1;
    }

    int print_status() override
    {
        PX4_INFO("%s TELEM1, 115200 baud, ok=%u bad=%u connected=%s",
                 bms_device, unsigned(_ok_count), unsigned(_bad_count),
                 _connected ? "yes" : "no");
        PX4_INFO("Pack V=%.2fV I=%.2fA SoC=%.0f%% Cell[%.3f..%.3fV avg=%.3fV d=%.3fV] T=%.1fC",
                 double(_last_v), double(_last_i), double(_last_soc * 100.0f),
                 double(_last_cell_lo), double(_last_cell_hi), double(_last_cell_avg),
                 double(_last_mismatch), double(_last_temp_c));
        return 0;
    }

    void run() override
    {
        const int fd = open(bms_device, O_RDWR | O_NOCTTY | O_NONBLOCK);
        if (fd < 0) {
            PX4_ERR("open %s: %d", bms_device, errno);
            return;
        }
        termios options{};
        if (tcgetattr(fd, &options) < 0) {
            PX4_ERR("tcgetattr %s: %d", bms_device, errno);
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
        if (cfsetspeed(&options, B115200) < 0 || tcsetattr(fd, TCSANOW, &options) < 0) {
            PX4_ERR("TELEM1 termios setup: %d", errno);
            close(fd);
            return;
        }

        _autoland_param = param_find("DITS_AUTOLAND_V");

        pollfd input{fd, POLLIN, 0};
        while (!should_exit()) {
            const hrt_abstime now = hrt_absolute_time();
            if (_last_req_us == 0 || (now - _last_req_us) >= req_period_us) {
                _last_req_us = now;
                (void)write(fd, req_cmd, sizeof(req_cmd));
            }

            const int ready = poll(&input, 1, 20);
            if ((ready < 0 && errno != EINTR) || (input.revents & (POLLERR | POLLHUP | POLLNVAL))) {
                break;
            }
            const hrt_abstime rx_now = hrt_absolute_time();
            if (ready > 0 && (input.revents & POLLIN)) {
                uint8_t bytes[128];
                const ssize_t count = read(fd, bytes, sizeof(bytes));
                if (count < 0 && errno != EAGAIN && errno != EINTR) {
                    break;
                }
                for (ssize_t i = 0; i < count; ++i) {
                    feed(bytes[i], rx_now);
                }
            }

            if (_idx > 0 && (rx_now - _last_byte_us) > byte_timeout_us) {
                _idx = 0;
            }
            if (_connected && (rx_now - _last_frame_us) > stale_timeout_us) {
                _connected = false;
                battery_status_s stale{};
                stale.timestamp = rx_now;
                stale.connected = false;
                stale.source = battery_status_s::SOURCE_EXTERNAL;
                stale.priority = 1;
                stale.id = 2;
                stale.cell_count = 12;
                stale.warning = battery_status_s::WARNING_FAILED;
                _battery_status_pub.publish(stale);

                dits_battery_s batt_ext{};
                batt_ext.timestamp = rx_now;
                batt_ext.connected = false;
                batt_ext.ok_count = _ok_count;
                batt_ext.bad_count = _bad_count;
                _dits_battery_pub.publish(batt_ext);
            }
        }
        close(fd);
    }

private:
    void feed(uint8_t b, hrt_abstime now)
    {
        _last_byte_us = now;
        if (_idx == 0) {
            if (b == 2) {
                _frame[0] = b;
                _idx = 1;
            }
            return;
        }
        if (_idx == 1) {
            if (b == payload_len) {
                _frame[1] = b;
                _idx = 2;
            } else if (b == 2) {
                _frame[0] = b;
                _idx = 1;
            } else {
                _idx = 0;
            }
            return;
        }
        if (_idx == 2) {
            if (b == 157) {
                _frame[2] = b;
                _idx = 3;
            } else if (b == 2) {
                _frame[0] = b;
                _idx = 1;
            } else {
                _idx = 0;
            }
            return;
        }
        _frame[_idx++] = b;
        if (_idx == frame_len) {
            handle_frame(now);
            _idx = 0;
        }
    }

    void handle_frame(hrt_abstime now)
    {
        const uint16_t crc_rx = uint16_t((uint16_t(_frame[76]) << 8) | uint16_t(_frame[77]));
        if (_frame[78] != 3 || crc16_ccitt(_frame + 2, payload_len) != crc_rx) {
            ++_bad_count;
            return;
        }
        ++_ok_count;

        const float voltage_v = float(read_i32_be(_frame + 3)) / 1000.0f;
        const float current_a = float(read_i32_be(_frame + 7)) / 1000.0f;
        const float raw_soc = float(_frame[11]) / 100.0f;
        const float soc = raw_soc < 0.0f ? 0.0f : (raw_soc > 1.0f ? 1.0f : raw_soc);
        const float v_cell_hi = float(read_i32_be(_frame + 12)) / 1000.0f;
        const float v_cell_avg = float(read_i32_be(_frame + 16)) / 1000.0f;
        const float v_cell_lo = float(read_i32_be(_frame + 20)) / 1000.0f;
        const float mismatch_v = float(read_i32_be(_frame + 24)) / 1000.0f;
        const float t_batt_max = float(read_i16_be(_frame + 34)) / 10.0f;
        const float t_bms_max = float(read_i16_be(_frame + 40)) / 10.0f;

        _last_v = voltage_v;
        _last_i = current_a;
        _last_soc = soc;
        _last_cell_hi = v_cell_hi;
        _last_cell_avg = v_cell_avg;
        _last_cell_lo = v_cell_lo;
        _last_mismatch = mismatch_v;
        _last_temp_c = fmaxf(t_batt_max, t_bms_max);
        _last_frame_us = now;
        _connected = (voltage_v > 5.0f);

        float autoland_v = 36.0f;
        if (_autoland_param != PARAM_INVALID) {
            param_get(_autoland_param, &autoland_v);
        }

        battery_status_s msg{};
        msg.timestamp = now;
        msg.connected = _connected;
        msg.voltage_v = voltage_v;
        msg.current_a = current_a;
        msg.current_average_a = current_a;
        msg.discharged_mah = -1.0f;
        msg.remaining = soc;
        msg.scale = 1.0f;
        msg.time_remaining_s = NAN;
        msg.temperature = t_batt_max;
        msg.cell_count = 12;
        msg.source = battery_status_s::SOURCE_EXTERNAL;
        msg.priority = 1;
        msg.id = 2;
        msg.max_cell_voltage_delta = mismatch_v;
        msg.nominal_voltage = 43.2f;

        if (!_connected) {
            msg.warning = battery_status_s::WARNING_NONE;
        } else if (voltage_v <= safety_cutoff_v) {
            msg.warning = battery_status_s::WARNING_EMERGENCY;
        } else if (autoland_v > 0.0f && voltage_v <= autoland_v) {
            msg.warning = battery_status_s::WARNING_CRITICAL;
        } else {
            msg.warning = battery_status_s::WARNING_NONE;
        }

        if (_connected) {
            _battery_status_pub.publish(msg);
        }

        dits_battery_s ext{};
        ext.timestamp = now;
        ext.connected = _connected;
        ext.voltage_v = voltage_v;
        ext.current_a = current_a;
        ext.power_w = voltage_v * fabsf(current_a);
        ext.soc_pct = soc * 100.0f;
        ext.v_cell_high = v_cell_hi;
        ext.v_cell_avg = v_cell_avg;
        ext.v_cell_low = v_cell_lo;
        ext.mismatch_v = mismatch_v;
        ext.temp_batt_max_c = t_batt_max;
        ext.temp_bms_max_c = t_bms_max;
        ext.ok_count = _ok_count;
        ext.bad_count = _bad_count;
        _dits_battery_pub.publish(ext);
    }

    uORB::PublicationMulti<battery_status_s> _battery_status_pub{ORB_ID(battery_status)};
    uORB::Publication<dits_battery_s> _dits_battery_pub{ORB_ID(dits_battery)};
    param_t _autoland_param{PARAM_INVALID};

    uint8_t _frame[frame_len]{};
    size_t _idx{0};
    hrt_abstime _last_req_us{0};
    hrt_abstime _last_byte_us{0};
    hrt_abstime _last_frame_us{0};
    uint32_t _ok_count{0};
    uint32_t _bad_count{0};
    bool _connected{false};

    float _last_v{0.0f};
    float _last_i{0.0f};
    float _last_soc{0.0f};
    float _last_cell_hi{0.0f};
    float _last_cell_avg{0.0f};
    float _last_cell_lo{0.0f};
    float _last_mismatch{0.0f};
    float _last_temp_c{0.0f};
};

ModuleBase::Descriptor EnnoidBms::desc{
    EnnoidBms::task_spawn, EnnoidBms::custom_command, EnnoidBms::print_usage,
};
}

extern "C" __EXPORT int ennoid_bms_main(int argc, char *argv[])
{
    return ModuleBase::main(EnnoidBms::desc, argc, argv);
}
