"""Analitik dogrulama, fiziksel sinir kontrolleri ve senaryo ozeti."""
from __future__ import annotations

import numpy as np

from kontrol import (
    analytical_step_response,
    build_nominal_profile,
    compute_metrics,
    gains_from_design,
    load_config,
    load_thrust_curve,
    max_total_thrust_n,
    simulate_pid,
    throttle_from_thrust_n,
)


def main() -> None:
    cfg = load_config()
    df_curve = load_thrust_curve()
    f_max = max_total_thrust_n(cfg, df_curve)
    m_nom = float(cfg["drone"]["auw_nominal_kg"])
    g = float(cfg["physics"]["g_m_s2"])
    omega_n = float(cfg["controller"]["omega_n_rad_s"])
    z_hover = float(cfg["profile"]["hover_alt_m"])
    t_hover_end = float(cfg["profile"]["hover_end_s"])

    print("=== 1. ANALITIK DOGRULAMA (Ki=0, Doygunluksuz Basamak) ===")
    t_step = np.arange(0.0, t_hover_end + 1e-12, float(cfg["simulation"]["dt_s"]))
    z_ref_step = np.full_like(t_step, z_hover)
    v_ref_step = np.zeros_like(t_step)

    for zeta in cfg["controller"]["zeta_cases"]:
        gains = gains_from_design(m_nom, omega_n, float(zeta), ki=0.0)
        sim = simulate_pid(
            cfg, gains, t_step, z_ref_step, v_ref_step,
            true_mass_kg=m_nom, est_mass_kg=m_nom, f_max_n=f_max,
            use_anti_windup=True, use_ramp_v_ff=False,
        )
        ana = analytical_step_response(t_step, z_hover, omega_n, float(zeta))
        max_err = float(np.max(np.abs(sim["z_m"].to_numpy() - ana)))
        tol_m = 0.02 if float(cfg["simulation"]["dt_s"]) >= 0.005 else 1e-3
        assert max_err < tol_m, f"Analitik hata beklenenden buyuk (zeta={zeta}): {max_err}"
        print(f"zeta={zeta:.1f} | Kp={gains.kp:.2f} | Kd={gains.kd:.2f} | max_RK4_vs_analitik={max_err:.3e} m")

    print("\n=== 2. NOMINAL HOVER + RAMPA INIS SENARYOSU ===")
    t, z_ref, v_ref = build_nominal_profile(cfg)
    use_ff = bool(cfg["profile"].get("use_ramp_velocity_ff", True))
    rows = []
    for zeta in cfg["controller"]["zeta_cases"]:
        gains = gains_from_design(m_nom, omega_n, float(zeta), ki=0.0)
        sim = simulate_pid(
            cfg, gains, t, z_ref, v_ref,
            true_mass_kg=m_nom, est_mass_kg=m_nom, f_max_n=f_max,
            use_anti_windup=True, use_ramp_v_ff=use_ff,
        )
        # Fiziksel sinir denetimleri
        assert np.all(sim["z_m"].to_numpy() >= -1e-12), "Negatif irtifa tespit edildi"
        assert np.all((sim["f_app_n"].to_numpy() >= -1e-12) & (sim["f_app_n"].to_numpy() <= f_max + 1e-9)), "Itki siniri asildi"

        met = compute_metrics(sim, z_hover, t_hover_end)
        hover_th, is_extrap = throttle_from_thrust_n(m_nom * g, cfg, df_curve)
        rows.append((zeta, met["overshoot_pct"], met["settling_time_s"], met["touchdown_speed_m_s"], met["sat_ratio"], hover_th, is_extrap))

    for zeta, ov, ts, v_td, sat, th, extrap in rows:
        print(
            f"zeta={zeta:.1f} | asma=%{ov:5.2f} | yerlesme={ts:4.2f} s | "
            f"inis_hizi={v_td:4.2f} m/s | doygunluk=%{sat*100:4.1f} | hover_gaz=%{th:4.1f} (extrap={extrap})"
        )

    print("\n=== 3. KUTLE SAPMASI (0.85 kg gercek vs 0.65 kg tahmin) ===")
    mm = cfg["scenarios"]["mass_mismatch"]
    gains_pd = gains_from_design(float(mm["est_mass_kg"]), omega_n, 1.0, ki=0.0)
    gains_pid = gains_from_design(float(mm["est_mass_kg"]), omega_n, 1.0, ki=float(mm["ki_with_integral"]))

    sim_pd = simulate_pid(cfg, gains_pd, t, z_ref, v_ref, true_mass_kg=float(mm["true_mass_kg"]), est_mass_kg=float(mm["est_mass_kg"]), f_max_n=f_max)
    sim_pid = simulate_pid(cfg, gains_pid, t, z_ref, v_ref, true_mass_kg=float(mm["true_mass_kg"]), est_mass_kg=float(mm["est_mass_kg"]), f_max_n=f_max)

    m_pd = compute_metrics(sim_pd, z_hover, t_hover_end)
    m_pid = compute_metrics(sim_pid, z_hover, t_hover_end)
    print(f"P+D (Ki=0)  | hover_sonu_hata={m_pd['hover_end_err_m']:+.3f} m | inis_hizi={m_pd['touchdown_speed_m_s']:.2f} m/s")
    print(f"PID (Ki=1.0) | hover_sonu_hata={m_pid['hover_end_err_m']:+.3f} m | inis_hizi={m_pid['touchdown_speed_m_s']:.2f} m/s")

    print("\nTum analitik ve fiziksel denetim kontrolleri basarili.")


if __name__ == "__main__":
    main()
