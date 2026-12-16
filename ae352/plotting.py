"""Reference design reports and static plots."""

import numpy as np
from .aircraft import (
    CP_HOVER,
    CT_HOVER,
    IXX,
    IYY,
    IZZ,
    MASS,
    MAX_LIMIT_NAME,
    OMEGA_HOVER,
    OMEGA_MAX_STATIC,
    RPM_HOVER,
    RPM_MAX_STATIC,
    THROTTLE_HOVER,
)
from .aircraft_inputs import (
    ARM_LENGTHS,
    BATT_CAP,
    BATT_EFF,
    BATT_NS,
    BATT_USABLE_CAP,
    CTRL_DELAY_S,
    DISK_AREA,
    DISK_MARGIN_MIN,
    DOD_END,
    DOD_START,
    DRP_MAX_DB,
    ESC_EFF,
    ESC_THROTTLE_CUTOFF,
    G,
    KT,
    MIXER_THROTTLE_MIN,
    N_ROTORS,
    OCV_POLY,
    PILOT_XY_SPEED,
    POS_STEP_REF_M,
    RHO,
    ROTOR_R,
    THR_ENV_MAX,
    THR_ENV_MIN,
    TILT_ENV_FRAC,
    TILT_MAX,
    VIB_FREQ_HZ,
    V_PACK_MAX,
    V_PACK_MIN,
    V_PACK_NOM,
)
from .rotor import (
    bemt_coefficients,
    propeller_loads,
)


def print_conduit_report(opt):
    tau_m = opt["plant"]["tau_m"]
    print("\n" + "=" * 112)
    print(f"STAGE 1: CONDUIT-STYLE ACTUATOR-AUGMENTED LQ SYNTHESIS  |  tau_m = {tau_m*1000:.1f} ms  |  Delay Td = {CTRL_DELAY_S*1000:.1f} ms")
    print("=" * 112)
    print(f"{'Axis':<6} {'Tier/a':<12} {'K_att/pos':>9} {'K_rate':>8} {'K_lag':>7} | {'DM(a)':>6} {'DGM(dB)':>7} {'DPM(°)':>6} {'DRB':>5} {'DRP':>5} {'BW':>5} {'tau_p':>6} {'z_eff':>5} {'|T|25Hz':>8}")
    print("-" * 112)
    for ax in ("roll", "pitch", "yaw", "alt"):
        info = opt["axes"][ax]
        for label, m in [("Soft", info["anchors"]["soft"]), ("Nom", info["anchors"]["nominal"]),
                     ("Crisp", info["anchors"]["crisp"]), (f"ACTIVE({info['alpha']:.2f})", info["active"])]:
            K = m["K"]
            tag = ">>" if label.startswith("ACTIVE") else "  "
            print(
                    f"{tag}{ax.upper():<4} {label:<12} {K[0]:9.3f} {K[1]:8.3f} {K[2]:7.3f} | "
                    f"{m['alpha_dm']:6.2f} {m['dgm_db']:7.2f} {m['dpm_deg']:6.1f} "
                    f"{m['drb']:5.2f} {m['drp_db']:5.2f} {m['w_bw']:5.2f} {m['tau_p']:6.3f} "
                    f"{m['zeta_eff']:5.2f} {m['T_vib_db']:7.1f}"
            )
        print("-" * 112)


def print_envelope_report(env):
    l_kd, l_kp, l_vc, l_yw = env["logs"]["kd"], env["logs"]["kp"], env["logs"]["climb"], env["logs"]["yaw"]
    print("\n" + "=" * 112)
    print(f"STAGE 2: NONLINEAR STEP-TEST ENVELOPE  (V_ocv={V_PACK_NOM:.1f}V | ESC Cutoff={ESC_THROTTLE_CUTOFF*100:.0f}% | Design Thr=[{THR_ENV_MIN:.2f},{THR_ENV_MAX:.2f}] | Tilt<={TILT_ENV_FRAC*np.degrees(TILT_MAX):.1f}°)")
    print("=" * 112)
    print(f"  KD_POS            = {env['KD_POS']:6.3f} s^-1     | Accel/Stop 0<->{PILOT_XY_SPEED:.1f} m/s: peak tilt {np.max(l_kd['tilt_act']):5.1f}°, thr [{np.min(l_kd['thr_lo']):.2f}, {np.max(l_kd['thr_hi']):.2f}], I_max {np.max(l_kd['i_batt']):5.1f} A")
    print(f"  KP_POS            = {env['KP_POS']:6.3f} s^-2     | {POS_STEP_REF_M:.1f} m step (zeta_pos={env['zeta_pos']:.2f}): peak tilt {np.max(l_kp['tilt_act']):5.1f}°, thr [{np.min(l_kp['thr_lo']):.2f}, {np.max(l_kp['thr_hi']):.2f}], max x {np.max(l_kp['x']):.2f} m")
    print(f"  PILOT_CLIMB_SPEED = {env['PILOT_CLIMB_SPEED']:6.3f} m/s      | Climb WHILE cruising {PILOT_XY_SPEED:.1f} m/s: peak thr [{np.min(l_vc['thr_lo']):.2f}, {np.max(l_vc['thr_hi']):.2f}], I_max {np.max(l_vc['i_batt']):5.1f} A")
    print(f"  YAW_RATE_MAX      = {np.degrees(env['YAW_RATE_MAX']):6.2f} deg/s    | Piloted yaw ramp + stop: thr [{np.min(l_yw['thr_lo']):.2f}, {np.max(l_yw['thr_hi']):.2f}], I_max {np.max(l_yw['i_batt']):5.1f} A")
    print("=" * 112)


def plot_conduit_results(opt):
    import matplotlib.pyplot as plt

    w = opt["w_grid"]
    colors = {"roll": "#1f77b4", "pitch": "#ff7f0e", "yaw": "#2ca02c", "alt": "#9467bd"}
    fig, axes = plt.subplots(2, 2, figsize=(15.5, 7.8))
    fig.suptitle("Stage 1: CONDUIT-Style Inner-Loop LQ Optimization | Convergence, Robustness & Pareto Frontier", fontsize=12)
    ax1 = axes[0, 0]
    for ax_name in ("roll", "pitch", "yaw", "alt"):
        tr = opt["axes"][ax_name]["anchors"]["nominal"]["trace"]
        ev = np.array(tr["eval"])
        comp = np.array(tr["hard"]) * 10.0 + np.array(tr["soft"]) * 2.0 + np.array(tr["J"])
        rb = np.minimum.accumulate(comp)
        ax1.plot(ev, rb, lw=1.8, color=colors[ax_name], label=f"{ax_name.upper()} (Nom)")
        p3 = np.where(np.array(tr["phase"]) == 3)[0]
        if len(p3) > 0:
            ax1.scatter([ev[p3[0]]], [rb[p3[0]]], color=colors[ax_name], s=35, zorder=5)
    ax1.set_yscale("log")
    ax1.set_title("3-Phase Convergence (Dot = Enter Phase 3 Cost Min)")
    ax1.set_xlabel("CARE + Freq-Domain Evaluations")
    ax1.set_ylabel("Composite Violation + Cost J (log)")
    ax1.grid(alpha=0.3, which="both")
    ax1.legend(fontsize=8)
    ax2 = axes[0, 1]
    for ax_name in ("roll", "pitch", "yaw", "alt"):
        m = opt["axes"][ax_name]["active"]
        ax2.semilogx(w, m["S_db"], lw=1.9, color=colors[ax_name], label=f"{ax_name.upper()} (DRB={m['drb']:.2f}, DRP={m['drp_db']:.1f} dB)")
    ax2.axhline(-3.0, color="#555", ls=":", lw=1.2, label="-3 dB (DRB)")
    ax2.axhline(DRP_MAX_DB, color="#d62728", ls="--", lw=1.3, label=f"DRP Limit (+{DRP_MAX_DB:.1f} dB)")
    ax2.set_ylim(-35, 10)
    ax2.set_title("Gust Rejection: Output Sensitivity |S(jω)|")
    ax2.set_xlabel("Frequency ω (rad/s)"); ax2.set_ylabel("|S(jω)| (dB)")
    ax2.grid(alpha=0.3, which="both")
    ax2.legend(fontsize=7.8, loc="lower right")
    ax3 = axes[1, 0]
    w_vib = 2.0 * np.pi * VIB_FREQ_HZ
    for ax_name in ("roll", "pitch", "yaw", "alt"):
        m = opt["axes"][ax_name]["active"]
        ax3.semilogx(w, m["T_db"], lw=1.9, color=colors[ax_name], label=f"{ax_name.upper()} ({m['T_vib_db']:.1f} dB @ {VIB_FREQ_HZ:.0f}Hz)")
    ax3.axvspan(w_vib, w[-1], color="#ff5252", alpha=0.10)
    ax3.plot([w_vib, w[-1]], [-15.0, -15.0], color="#d62728", ls="--", lw=1.4, label=f"Vib Floor (> {VIB_FREQ_HZ:.0f} Hz, -15 dB)")
    ax3.set_ylim(-55, 6)
    ax3.set_title("Motor Vibration Immunity: Complementary Sensitivity |T(jω)|")
    ax3.set_xlabel("Frequency ω (rad/s)"); ax3.set_ylabel("|T(jω)| (dB)")
    ax3.grid(alpha=0.3, which="both")
    ax3.legend(fontsize=8, loc="lower left")
    ax4 = axes[1, 1]
    for ax_name in ("roll", "pitch", "yaw", "alt"):
        p, m_act = opt["axes"][ax_name]["pareto"], opt["axes"][ax_name]["active"]
        ax4.plot(p["drb"], p["dm"], "o-", ms=3, lw=1.8, color=colors[ax_name], label=f"{ax_name.upper()} (α ∈ [0,1])")
        ax4.scatter([m_act["drb"]], [m_act["alpha_dm"]], color=colors[ax_name], edgecolor="k", marker="*", s=140, zorder=6)
    ax4.axhline(DISK_MARGIN_MIN, color="#d62728", ls="--", lw=1.3, label=f"Disk Margin Floor ({DISK_MARGIN_MIN:.2f})")
    ax4.set_title("Field-Knob α Pareto Frontier (★ = Active α)"); ax4.set_xlabel("DRB (rad/s)"); ax4.set_ylabel("Disk Margin α_DM")
    ax4.grid(alpha=0.3)
    ax4.legend(fontsize=8)
    fig.tight_layout()
    return fig


def plot_envelope_steps(env):
    import matplotlib.pyplot as plt

    l_kd, l_kp, l_vc, l_yw = env["logs"]["kd"], env["logs"]["kp"], env["logs"]["climb"], env["logs"]["yaw"]
    fig, axes = plt.subplots(2, 2, figsize=(15.5, 7.2))
    fig.suptitle(f"Stage 2: Nonlinear Axis-Wise Step Verification (ESC Cutoff = {ESC_THROTTLE_CUTOFF*100:.0f}%, Design Band [{THR_ENV_MIN:.2f}, {THR_ENV_MAX:.2f}])", fontsize=12)
    ax = axes[0, 0]
    ax_r = ax.twinx()
    ax.plot(l_kd["t"], l_kd["vx"], lw=2.0, color="#1f77b4", label="Vx (m/s)")
    ax_r.plot(l_kd["t"], l_kd["tilt_act"], lw=1.6, color="#ff7f0e", ls="--", label="Tilt (deg)")
    ax_r.axhline(np.degrees(TILT_MAX), color="#d62728", ls=":", lw=1.3, label=f"Tilt Max ({np.degrees(TILT_MAX):.0f}°)")
    ax.set_title(f"Horizontal Accel/Stop -> KD_POS = {env['KD_POS']:.3f} s⁻¹")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Vx (m/s)", color="#1f77b4")
    ax_r.set_ylabel("Tilt (deg)", color="#ff7f0e")
    ax.grid(alpha=0.3)
    ax.legend(loc="upper left", fontsize=8)
    ax_r.legend(loc="upper right", fontsize=8)
    ax = axes[0, 1]
    ax_r = ax.twinx()
    ax.plot(l_kp["t"], l_kp["x"], lw=2.0, color="#1f77b4", label="x_N (m)")
    ax.axhline(POS_STEP_REF_M, color="#555", ls=":", lw=1.1, label=f"Target ({POS_STEP_REF_M:.1f} m)")
    ax_r.fill_between(l_kp["t"], l_kp["thr_lo"], l_kp["thr_hi"], color="#ff7f0e", alpha=0.22, label="Motor Thr Band")
    ax_r.axhline(THR_ENV_MAX, color="#d62728", ls=":", lw=1.2)
    ax_r.axhline(ESC_THROTTLE_CUTOFF, color="#b71c1c", ls="-", lw=1.2, label=f"ESC Cutoff ({ESC_THROTTLE_CUTOFF:.2f})")
    ax_r.set_ylim(0.0, 1.05)
    ax.set_title(f"Waypoint Step -> KP_POS = {env['KP_POS']:.3f} s⁻² (ζ_pos={env['zeta_pos']:.2f})")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Position (m)", color="#1f77b4")
    ax_r.set_ylabel("Throttle [0-1]", color="#d62728")
    ax.grid(alpha=0.3)
    ax.legend(loc="lower right", fontsize=8)
    ax_r.legend(loc="upper right", fontsize=8)
    ax = axes[1, 0]
    ax_r = ax.twinx()
    ax.plot(l_vc["t"], l_vc["v_climb"], lw=2.0, color="#9467bd", label="Climb Speed (m/s)")
    ax.axhline(env["PILOT_CLIMB_SPEED"], color="#9467bd", ls=":", lw=1.2)
    ax_r.fill_between(l_vc["t"], l_vc["thr_lo"], l_vc["thr_hi"], color="#ff7f0e", alpha=0.22, label="Motor Thr Band")
    ax_r.axhline(THR_ENV_MAX, color="#d62728", ls="--", lw=1.2, label=f"Design [{THR_ENV_MIN:.2f},{THR_ENV_MAX:.2f}]")
    ax_r.axhline(THR_ENV_MIN, color="#d62728", ls="--", lw=1.2)
    ax_r.axhline(ESC_THROTTLE_CUTOFF, color="#b71c1c", ls="-", lw=1.2, label=f"ESC Cutoff ({ESC_THROTTLE_CUTOFF:.2f})")
    ax_r.set_ylim(0.0, 1.05)
    ax.set_title(f"Cruise ({PILOT_XY_SPEED:.1f} m/s) + Climb -> PILOT_CLIMB_SPEED = {env['PILOT_CLIMB_SPEED']:.2f} m/s")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Climb Speed (m/s)", color="#9467bd")
    ax_r.set_ylabel("Throttle [0-1]", color="#d62728")
    ax.grid(alpha=0.3)
    ax.legend(loc="upper left", fontsize=8)
    ax_r.legend(loc="lower right", fontsize=7.5)
    ax = axes[1, 1]
    ax_r = ax.twinx()
    ax.plot(l_yw["t"], l_yw["r_deg"], lw=2.0, color="#2ca02c", label="Yaw Rate (deg/s)")
    ax.axhline(np.degrees(env["YAW_RATE_MAX"]), color="#2ca02c", ls=":", lw=1.2)
    ax_r.fill_between(l_yw["t"], l_yw["thr_lo"], l_yw["thr_hi"], color="#ff7f0e", alpha=0.22, label="Motor Thr Band")
    ax_r.axhline(THR_ENV_MAX, color="#d62728", ls="--", lw=1.2, label=f"Design [{THR_ENV_MIN:.2f},{THR_ENV_MAX:.2f}]")
    ax_r.axhline(THR_ENV_MIN, color="#d62728", ls="--", lw=1.2)
    ax_r.axhline(ESC_THROTTLE_CUTOFF, color="#b71c1c", ls="-", lw=1.2, label=f"ESC Cutoff ({ESC_THROTTLE_CUTOFF:.2f})")
    ax_r.set_ylim(0.0, 1.05)
    ax.set_title(f"Piloted Yaw Ramp -> YAW_RATE_MAX = {np.degrees(env['YAW_RATE_MAX']):.1f} deg/s")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Yaw Rate (deg/s)", color="#2ca02c")
    ax_r.set_ylabel("Throttle [0-1]", color="#d62728")
    ax.grid(alpha=0.3)
    ax.legend(loc="upper left", fontsize=8)
    ax_r.legend(loc="lower right", fontsize=7.5)
    fig.tight_layout()
    return fig


def design_report():
    T_hover_rotor = MASS * G / N_ROTORS
    ct0, cp0 = bemt_coefficients(np.zeros(N_ROTORS), np.zeros(N_ROTORS))
    F_max_rotors, _ = propeller_loads(ct0, cp0, np.full(N_ROTORS, OMEGA_MAX_STATIC))
    T_max = float(np.mean(F_max_rotors))
    Q_h = CP_HOVER * RHO * DISK_AREA * (OMEGA_HOVER * ROTOR_R) ** 2 * ROTOR_R
    I_hover = float(np.sum(THROTTLE_HOVER * (Q_h / KT) / ESC_EFF))
    endurance_min = BATT_USABLE_CAP / max(1e-6, I_hover) * BATT_EFF * 60.0
    l_min, l_max = float(ARM_LENGTHS.min()) * 100.0, float(ARM_LENGTHS.max()) * 100.0
    boom_str = f"{l_min:.2f} cm" if np.isclose(l_min, l_max, atol=1e-2) else f"{l_min:.2f}-{l_max:.2f} cm"
    ct_mean, cp_mean = float(np.mean(CT_HOVER)), float(np.mean(CP_HOVER))
    print(f"Hover: Ct = {ct_mean:.5f}  Cp = {cp_mean:.5f}  |  {RPM_HOVER:.0f} RPM, throttle {THROTTLE_HOVER*100:.1f} %, {T_hover_rotor:.2f} N/rotor, I_batt {I_hover:.1f} A -> endurance {endurance_min:.1f} min")
    print(f"{N_ROTORS}-rotor drone (FRD/NED) | mass {MASS*1000:.1f} g | boom L {boom_str} | Ixx {IXX:.4f} Iyy {IYY:.4f} Izz {IZZ:.4f} kg m^2")
    print(f"Max static thrust/rotor {T_max:.2f} N -> T/W = {float(np.sum(F_max_rotors)) / (MASS * G):.2f} (limited by {MAX_LIMIT_NAME}, max {RPM_MAX_STATIC:.0f} RPM) | ESC lower cutoff {ESC_THROTTLE_CUTOFF*100:.0f}% (mixer guard {MIXER_THROTTLE_MIN*100:.0f}%)")


def plot_motor_sweep():
    import matplotlib.pyplot as plt

    ct0, cp0 = bemt_coefficients(np.zeros(N_ROTORS), np.zeros(N_ROTORS))
    ct_val, cp_val = float(np.mean(ct0)), float(np.mean(cp0))
    omega_sim = np.linspace(0.0, OMEGA_MAX_STATIC, 35)
    rpm_sim = omega_sim * 60.0 / (2.0 * np.pi)
    q_dyn = RHO * DISK_AREA * (omega_sim * ROTOR_R) ** 2
    T_sim = ct_val * q_dyn
    Q_sim = cp_val * q_dyn * ROTOR_R
    w2 = omega_sim**2
    denom = float(np.dot(w2, w2))
    a_fit = float(np.dot(w2, T_sim) / denom) if denom > 0 else 0.0
    b_fit = float(np.dot(w2, Q_sim) / denom) if denom > 0 else 0.0
    T_hover = MASS * G / N_ROTORS
    Q_hover = float(np.mean(cp0 * RHO * DISK_AREA * (OMEGA_HOVER * ROTOR_R) ** 2 * ROTOR_R))
    fig, (ax1, ax2, ax3) = plt.subplots(1, 3, figsize=(15.5, 4.1))
    fig.suptitle("Preflight propulsion characterization | theoretical static rotor curves and battery OCV", fontsize=11)
    ax1.plot(rpm_sim, T_sim, "o-", color="#1f77b4", markersize=3.5, label="Simulated motor sweep")
    ax1.axvline(RPM_MAX_STATIC, color="#ff7f0e", linestyle=":", linewidth=1.6, label=f"Max ({MAX_LIMIT_NAME})")
    ax1.scatter([RPM_HOVER], [T_hover], color="#d62728", s=80, marker="*", zorder=5, label=f"Hover ({RPM_HOVER:.0f} RPM, {T_hover:.1f} N)")
    ax1.set_title(f"Thrust vs. RPM   |   a = {a_fit:.3e} N/(rad/s)²")
    ax1.set_xlabel("Rotor Speed (RPM)")
    ax1.set_ylabel("Thrust per Rotor (N)")
    ax1.grid(alpha=0.3)
    ax1.legend(fontsize=8)
    ax2.plot(rpm_sim, Q_sim, "o-", color="#2ca02c", markersize=3.5, label="Simulated motor sweep")
    ax2.axvline(RPM_MAX_STATIC, color="#ff7f0e", linestyle=":", linewidth=1.6, label=f"Max ({MAX_LIMIT_NAME})")
    ax2.scatter([RPM_HOVER], [Q_hover], color="#d62728", s=80, marker="*", zorder=5, label=f"Hover ({RPM_HOVER:.0f} RPM, {Q_hover:.2f} N·m)")
    ax2.set_title(f"Torque vs. RPM   |   b = {b_fit:.3e} N·m/(rad/s)²")
    ax2.set_xlabel("Rotor Speed (RPM)"); ax2.set_ylabel("Torque per Rotor (N·m)"); ax2.grid(alpha=0.3); ax2.legend(fontsize=8)
    d = np.linspace(0., 1., 500)
    ax3.plot(d * BATT_CAP, BATT_NS * np.polyval(OCV_POLY, 1. - d), color="#334e68", label="Pack OCV")
    ax3.axvspan(DOD_START * BATT_CAP, DOD_END * BATT_CAP, alpha=.20, color="#2ca02c", label=f"OCV window: {BATT_USABLE_CAP:.2f} Ah")
    ax3.axhline(V_PACK_MAX, ls="--", color="#777", lw=1)
    ax3.axhline(V_PACK_MIN, ls="--", color="#777", lw=1)
    ax3.set(xlabel="Discharged capacity (Ah)", ylabel="Pack OCV (V)", title="Battery OCV and usable voltage window")
    ax3.grid(alpha=.3)
    ax3.legend(fontsize=8)
    fig.tight_layout()
    return fig


def plot_mission(rows):
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(3, 1, sharex=True, figsize=(9, 8))
    prefix = "mission_" if "mission_t" in rows else ""
    t = rows[prefix + "t"]
    axes[0].plot(t, rows[prefix + "state"][:, :3])
    axes[0].legend(["North", "East", "Down"])
    axes[0].set_ylabel("Position (m)")
    axes[1].plot(t, rows[prefix + "rpm"])
    axes[1].set_ylabel("Rotor speed (RPM)")
    axes[2].plot(t, rows[prefix + "v_batt"])
    axes[2].set_ylabel("Battery voltage (V)")
    axes[2].set_xlabel("Simulation time (s)")
    fig.tight_layout()
    return fig


def flight_figures(recordings):
    """Yield the nine flight figures for a mapping of run labels to recorded arrays."""
    import matplotlib.pyplot as plt

    xyz = ("North (m)", "East (m)", "Down (m)")
    attitude = ("Roll (deg)", "Pitch (deg)", "Yaw (deg)")
    battery = ("v_batt", "i_batt", "battery_power_w", "soc", "battery_energy_wh")
    timing = ("exec_time_s", "communication_time_s", "round_trip_s")
    groups = (
        ("Position command and response", xyz),
        ("Attitude command and response", attitude),
        ("Velocity and angular rates", ("NED velocity (m/s)", "FRD body rates (deg/s)")),
        ("Predicted rotor speeds", ("Rotor speed (RPM)",)),
        ("Rotor throttles", tuple(f"Rotor {i + 1}" for i in range(N_ROTORS))),
        ("Battery", ("Voltage (V)", "Current (A)", "Power (W)", "SOC (%)", "Energy (Wh)")),
        ("Commanded wrench", ("Thrust (N)", "Roll (N·m)", "Pitch (N·m)", "Yaw (N·m)")),
        ("Flight trajectory", ()),
        ("Controller timing", ("Computation (ms)", "Communication (ms)", "Backend call (ms)")),
    )

    for index, (title, labels) in enumerate(groups):
        if index == 7:
            fig = plt.figure(figsize=(9, 6), layout="constrained")
            ax = fig.add_subplot(projection="3d")
            for name, rows in recordings.items():
                path = np.vstack((rows["pre_state"][0], rows["state"]))[:, :3]
                ax.plot(path[:, 0], path[:, 1], -path[:, 2], label=name)
            ax.set(xlabel=xyz[0], ylabel=xyz[1], zlabel="Altitude (m)")
            ax.legend()
        else:
            cols = 2 if index == 4 else 1
            fig, grid = plt.subplots(len(labels) // cols, cols, squeeze=False, sharex=True,
                                     figsize=(12, max(5, len(labels) * 2.15 / cols)),
                                     layout="constrained")
            axes = grid.ravel()
            for run, (name, rows) in enumerate(recordings.items()):
                color = f"C{run % 10}"
                pre, post = rows["controller_t"], rows["t"]
                state_time = np.r_[pre[0], post]
                state = np.vstack((rows["pre_state"][0], rows["state"]))
                for axis, (ax, label) in enumerate(zip(axes, labels)):
                    if index in (0, 1):
                        if index == 0:
                            command, response = rows["cmd"][:, axis], state[:, axis]
                        else:
                            angles = np.column_stack((rows["roll_pitch_cmd"], rows["yaw_cmd_rad"]))
                            command, response = np.degrees(angles[:, axis]), np.degrees(state[:, 3 + axis])
                        ax.plot(state_time, response, color=color, label=f"{name} response")
                        ax.step(np.r_[pre, post[-1]], np.r_[command, command[-1]], where="post",
                                color=color, linestyle="--", label=f"{name} command")
                    elif index in (2, 3):
                        values = (state[:, 6:9], np.degrees(state[:, 9:12]))[axis] if index == 2 else rows["rpm"]
                        channels = ("North", "East", "Down") if axis == 0 else ("p", "q", "r")
                        if index == 3:
                            channels = [f"Rotor {i + 1}" for i in range(N_ROTORS)]
                        for channel, (channel_name, values_i) in enumerate(zip(channels, values.T)):
                            ax.plot(state_time if index == 2 else post, values_i,
                                    color=f"C{channel % 10}", linestyle=("-", "--", ":", "-.")[run % 4],
                                    label=f"{name} {channel_name}")
                    elif index == 4:
                        ax.plot(pre, rows["throttle_cmd"][:, axis], color=color, linestyle="--",
                                label=f"{name} commanded")
                        ax.plot(post, rows["throttle"][:, axis], color=color, label=f"{name} effective")
                    else:
                        if index == 5:
                            time, values = post, rows[battery[axis]]
                        elif index == 6:
                            time, values = pre, rows["wrench_cmd"][:, axis]
                        else:
                            time, values = pre, rows[timing[axis]] * 1000
                        if np.all(np.isnan(values)):
                            ax.plot([], [], color=color, label=f"{name} unavailable")
                        else:
                            ax.plot(time, values, color=color, label=name)
                    ax.set_ylabel(label)
                    ax.grid(alpha=0.25)
            for ax in axes:
                ax.legend(fontsize="small", ncols=min(2 if cols == 2 else 3, max(1, len(ax.lines))))
            for ax in axes[-cols:]:
                ax.set_xlabel("Simulation time (s)")
        fig.suptitle(title)
        yield fig
