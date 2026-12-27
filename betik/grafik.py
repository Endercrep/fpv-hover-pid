"""16:9 PNG ozet grafikleri ve FuncAnimation GIF ureticisi."""
from __future__ import annotations

from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.animation import FuncAnimation, PillowWriter

from kontrol import (
    build_nominal_profile,
    gains_from_design,
    load_config,
    load_thrust_curve,
    max_total_thrust_n,
    simulate_pid,
)

KOK = Path(__file__).resolve().parent.parent
GORSEL_DIR = KOK / "gorsel"


BG = "#1B2430"
GRID = "#2E3B4D"
INK = "#F5F7FA"
MUTED = "#A3B1C6"
ACCENT = "#F2A541"
ACCENT_ALT = "#4FD1C5"
WARN = "#E06C75"


def _setup_style() -> None:
    plt.rcParams.update({
        "font.family": "DejaVu Sans",
        "text.color": INK,
        "axes.labelcolor": INK,
        "xtick.color": MUTED,
        "ytick.color": MUTED,
        "axes.edgecolor": GRID,
        "axes.facecolor": BG,
        "figure.facecolor": BG,
        "savefig.facecolor": BG,
    })


def _clean_ax(ax) -> None:
    ax.grid(True, color=GRID, linewidth=0.75, alpha=0.85)
    ax.spines["top"].set_visible(False)
    ax.spines["right"].set_visible(False)
    ax.spines["left"].set_color(GRID)
    ax.spines["bottom"].set_color(GRID)


def plot_step_and_landing(cfg: dict, f_max: float) -> None:
    m_nom = float(cfg["drone"]["auw_nominal_kg"])
    omega_n = float(cfg["controller"]["omega_n_rad_s"])
    use_ff = bool(cfg["profile"].get("use_ramp_velocity_ff", True))
    t, z_ref, v_ref = build_nominal_profile(cfg)

    palette = {0.5: ACCENT_ALT, 1.0: ACCENT, 1.5: "#C792EA"}
    sims = {}
    for zeta in cfg["controller"]["zeta_cases"]:
        z = float(zeta)
        gains = gains_from_design(m_nom, omega_n, z, ki=0.0)
        sims[z] = simulate_pid(
            cfg, gains, t, z_ref, v_ref,
            true_mass_kg=m_nom, est_mass_kg=m_nom, f_max_n=f_max,
            use_anti_windup=True, use_ramp_v_ff=use_ff,
        )

    fig, axes = plt.subplots(2, 2, figsize=(16, 9), dpi=200)
    fig.subplots_adjust(left=0.07, right=0.96, top=0.84, bottom=0.11, wspace=0.20, hspace=0.30)
    ax_z, ax_v, ax_f, ax_e = axes.flat

    for ax in (ax_z, ax_v, ax_f, ax_e):
        _clean_ax(ax)

    ax_z.plot(t, z_ref, color=INK, ls="--", lw=1.5, alpha=0.8, label="Hedef z_ref")
    for z, df in sims.items():
        col = palette.get(z, ACCENT)
        ax_z.plot(df["t_s"], df["z_m"], color=col, lw=2.2, label=f"zeta={z:.1f}")
        ax_v.plot(df["t_s"], df["v_m_s"], color=col, lw=2.0, label=f"zeta={z:.1f}")
        ax_f.plot(df["t_s"], df["f_app_n"], color=col, lw=2.0, label=f"zeta={z:.1f}")
        ax_e.plot(df["t_s"], df["err_m"], color=col, lw=1.9, label=f"zeta={z:.1f}")

    ax_f.axhline(m_nom * float(cfg["physics"]["g_m_s2"]), color=MUTED, ls=":", lw=1.2, label="Hover mg")
    ax_f.axhline(f_max, color=WARN, ls="--", lw=1.1, alpha=0.8, label="F_max (datasheet)")

    ax_z.set_title("Irtifa Yaniti (z)", fontsize=12, fontweight="bold")
    ax_z.set_ylabel("Irtifa (m)")
    ax_z.legend(loc="upper right", fontsize=8.5, frameon=True, facecolor=BG, edgecolor=GRID)

    ax_v.set_title("Dikey Hiz (v)", fontsize=12, fontweight="bold")
    ax_v.set_ylabel("Hiz (m/s)")

    ax_f.set_title("Uygulanan Toplam Itki (F)", fontsize=12, fontweight="bold")
    ax_f.set_xlabel("Zaman (s)")
    ax_f.set_ylabel("Kuvvet (N)")
    ax_f.set_ylim(-2.0, max(f_max * 0.45, 28.0))
    ax_f.legend(loc="upper right", fontsize=8.2, frameon=True, facecolor=BG, edgecolor=GRID)

    ax_e.set_title("Irtifa Hatasi (z_ref - z)", fontsize=12, fontweight="bold")
    ax_e.set_xlabel("Zaman (s)")
    ax_e.set_ylabel("Hata (m)")

    fig.suptitle(
        f"1B Dikey Hover ve Rampa Inis — omega_n={omega_n:.1f} rad/s, m={m_nom:.2f} kg",
        fontsize=15.5, fontweight="bold", y=0.94,
    )
    fig.text(
        0.5, 0.895,
        "Ki=0, Cd=0, tau_m=0 | Kaynak sinirlari: Endercrep/fpv-flight-calc (T-Motor V2207 V3 + T5143S-3)",
        ha="center", color=MUTED, fontsize=10,
    )

    out_path = GORSEL_DIR / "adim_ve_inis_yaniti.png"
    fig.savefig(out_path, dpi=200)
    plt.close(fig)
    print(f"yazildi: {out_path}")


def plot_mass_mismatch_and_windup(cfg: dict, f_max: float) -> None:
    omega_n = float(cfg["controller"]["omega_n_rad_s"])
    use_ff = bool(cfg["profile"].get("use_ramp_velocity_ff", True))
    t, z_ref, v_ref = build_nominal_profile(cfg)

    mm = cfg["scenarios"]["mass_mismatch"]
    m_true = float(mm["true_mass_kg"])
    m_est = float(mm["est_mass_kg"])
    ki_nom = float(mm["ki_with_integral"])

    g_pd = gains_from_design(m_est, omega_n, 1.0, ki=0.0)
    g_pid_aw = gains_from_design(m_est, omega_n, 1.0, ki=ki_nom)

    df_pd = simulate_pid(cfg, g_pd, t, z_ref, v_ref, true_mass_kg=m_true, est_mass_kg=m_est, f_max_n=f_max, use_anti_windup=True, use_ramp_v_ff=use_ff)
    df_pid_aw = simulate_pid(cfg, g_pid_aw, t, z_ref, v_ref, true_mass_kg=m_true, est_mass_kg=m_est, f_max_n=f_max, use_anti_windup=True, use_ramp_v_ff=use_ff)

    # Doygunluk + anti-windup senaryosu
    wd = cfg["scenarios"]["windup_demo"]
    dt = float(cfg["simulation"]["dt_s"])
    t_wd = np.arange(0.0, float(wd["t_end_s"]) + 1e-12, dt)
    z_ref_wd = np.full_like(t_wd, float(wd["target_alt_m"]))
    g_wd = gains_from_design(float(wd["est_mass_kg"]), float(wd["omega_n_rad_s"]), float(wd["zeta"]), ki=float(wd["ki"]))

    df_aw_on = simulate_pid(
        cfg, g_wd, t_wd, z_ref_wd, None,
        true_mass_kg=float(wd["true_mass_kg"]), est_mass_kg=float(wd["est_mass_kg"]),
        f_max_n=f_max, use_anti_windup=True, use_ramp_v_ff=False,
    )
    df_aw_off = simulate_pid(
        cfg, g_wd, t_wd, z_ref_wd, None,
        true_mass_kg=float(wd["true_mass_kg"]), est_mass_kg=float(wd["est_mass_kg"]),
        f_max_n=f_max, use_anti_windup=False, use_ramp_v_ff=False,
    )

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(16, 9), dpi=200)
    fig.subplots_adjust(left=0.07, right=0.96, top=0.83, bottom=0.13, wspace=0.22)
    _clean_ax(ax1)
    _clean_ax(ax2)

    ax1.plot(t, z_ref, color=INK, ls="--", lw=1.4, alpha=0.8, label="Hedef z_ref")
    ax1.plot(df_pd["t_s"], df_pd["z_m"], color=WARN, lw=2.2, label="P+D (Ki=0, kalici hata)")
    ax1.plot(df_pid_aw["t_s"], df_pid_aw["z_m"], color=ACCENT, lw=2.4, label=f"PID + anti-windup (Ki={ki_nom})")
    ax1.set_title(f"Kutle Sapmasi ({m_true:.2f} kg gercek vs {m_est:.2f} kg tahmin)", fontsize=12.5, fontweight="bold")
    ax1.set_xlabel("Zaman (s)")
    ax1.set_ylabel("Irtifa (m)")
    ax1.legend(loc="upper right", fontsize=9, frameon=True, facecolor=BG, edgecolor=GRID)

    ax2.plot(df_aw_off["t_s"], df_aw_off["z_m"], color=WARN, lw=2.2, ls="--", label="PID (anti-windup KAPALI)")
    ax2.plot(df_aw_on["t_s"], df_aw_on["z_m"], color=ACCENT_ALT, lw=2.4, label="PID (anti-windup ACIK - clamping)")
    ax2.axhline(float(wd["target_alt_m"]), color=INK, ls=":", lw=1.2, label="Hedef (10 m)")
    ax2.set_title("Doygunlukta Anti-Windup Etkisi", fontsize=12.5, fontweight="bold")
    ax2.set_xlabel("Zaman (s)")
    ax2.set_ylabel("Irtifa (m)")
    ax2.legend(loc="lower right", fontsize=9, frameon=True, facecolor=BG, edgecolor=GRID)

    fig.suptitle("Kutle Belirsizligi ve Integrator Doygunluk Analizi", fontsize=15.5, fontweight="bold", y=0.94)
    out_path = GORSEL_DIR / "ki_antiwindup_kiyas.png"
    fig.savefig(out_path, dpi=200)
    plt.close(fig)
    print(f"yazildi: {out_path}")


def make_hover_landing_gif(cfg: dict, f_max: float) -> None:
    m_nom = float(cfg["drone"]["auw_nominal_kg"])
    omega_n = float(cfg["controller"]["omega_n_rad_s"])
    use_ff = bool(cfg["profile"].get("use_ramp_velocity_ff", True))
    t, z_ref, v_ref = build_nominal_profile(cfg)

    gains = gains_from_design(m_nom, omega_n, 1.0, ki=0.0)
    df = simulate_pid(
        cfg, gains, t, z_ref, v_ref,
        true_mass_kg=m_nom, est_mass_kg=m_nom, f_max_n=f_max,
        use_anti_windup=True, use_ramp_v_ff=use_ff,
    )

    # 16 s @ ~20 fps -> yaklasik 160 kare
    stride = max(1, len(df) // 160)
    idx_list = list(range(0, len(df), stride))
    if idx_list[-1] != len(df) - 1:
        idx_list.append(len(df) - 1)

    fig, (ax_drone, ax_trace) = plt.subplots(1, 2, figsize=(12, 6.75), dpi=100, gridspec_kw={"width_ratios": [1, 2.2]})
    fig.subplots_adjust(left=0.08, right=0.96, top=0.86, bottom=0.14, wspace=0.25)

    _clean_ax(ax_drone)
    _clean_ax(ax_trace)

    z_max = float(max(df["z_m"].max(), z_ref.max())) * 1.15
    ax_drone.set_xlim(-1.0, 1.0)
    ax_drone.set_ylim(-0.3, z_max)
    ax_drone.set_xticks([])
    ax_drone.set_ylabel("Irtifa z (m)")
    ax_drone.set_title("Dron & Itki", fontsize=11.5, fontweight="bold")
    ax_drone.axhline(0.0, color=MUTED, lw=2.0)

    drone_line, = ax_drone.plot([-0.45, 0.45], [0.0, 0.0], color=ACCENT, lw=4.0, solid_capstyle="round")
    thrust_bar = ax_drone.bar([0.0], [0.0], width=0.22, bottom=0.0, color=ACCENT_ALT, alpha=0.65)
    info_txt = ax_drone.text(0.0, z_max * 0.92, "", color=INK, ha="center", va="top", fontsize=9.5)

    ax_trace.set_xlim(0.0, float(t[-1]))
    ax_trace.set_ylim(-0.3, z_max)
    ax_trace.set_xlabel("Zaman (s)")
    ax_trace.set_title("Hedef vs. Gerceklesen Irtifa (zeta=1.0)", fontsize=11.5, fontweight="bold")
    ax_trace.plot(t, z_ref, color=MUTED, ls="--", lw=1.4, label="Hedef z_ref")
    trace_line, = ax_trace.plot([], [], color=ACCENT, lw=2.3, label="Gerceklesen z")
    marker, = ax_trace.plot([], [], "o", color=ACCENT_ALT, ms=7)
    ax_trace.legend(loc="upper right", fontsize=9, frameon=True, facecolor=BG, edgecolor=GRID)

    fig.suptitle("1B Dikey Hover ve Inis PID Simulasyonu", fontsize=14, fontweight="bold", y=0.95)

    def update(frame_pos: int):
        k = idx_list[frame_pos]
        zk = float(df["z_m"].iloc[k])
        vk = float(df["v_m_s"].iloc[k])
        fk = float(df["f_app_n"].iloc[k])
        tk = float(df["t_s"].iloc[k])

        drone_line.set_ydata([zk, zk])
        bar_h = min(z_max * 0.4, (fk / max(f_max, 1e-6)) * z_max * 2.2)
        thrust_bar[0].set_y(zk)
        thrust_bar[0].set_height(bar_h)
        info_txt.set_text(f"t={tk:.2f} s\nz={zk:.2f} m | v={vk:+.2f} m/s\nF={fk:.1f} N")

        trace_line.set_data(df["t_s"].iloc[: k + 1], df["z_m"].iloc[: k + 1])
        marker.set_data([tk], [zk])
        return drone_line, thrust_bar[0], info_txt, trace_line, marker

    anim = FuncAnimation(fig, update, frames=len(idx_list), blit=False)
    out_path = GORSEL_DIR / "hover_inis_animasyon.gif"
    anim.save(out_path, writer=PillowWriter(fps=20), dpi=100, savefig_kwargs={"facecolor": BG})
    plt.close(fig)
    print(f"yazildi: {out_path}")


def main() -> None:
    _setup_style()
    GORSEL_DIR.mkdir(parents=True, exist_ok=True)
    cfg = load_config()
    df_curve = load_thrust_curve()
    f_max = max_total_thrust_n(cfg, df_curve)

    plot_step_and_landing(cfg, f_max)
    plot_mass_mismatch_and_windup(cfg, f_max)
    make_hover_landing_gif(cfg, f_max)


if __name__ == "__main__":
    main()
