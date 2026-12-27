"""1B dikey hover ve inis PID simulatoru (RK4 + anti-windup)."""
from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path
from typing import Callable

import numpy as np
import pandas as pd

KOK = Path(__file__).resolve().parent.parent
VERI_DIR = KOK / "veri"


@dataclass
class PIDGains:
    kp: float
    ki: float
    kd: float
    omega_n: float
    zeta: float


def gains_from_design(mass_kg: float, omega_n: float, zeta: float, ki: float = 0.0) -> PIDGains:
    """Ikinci mertebe analitik eslestirmeden Kp ve Kd uretir."""
    kp = mass_kg * (omega_n ** 2)
    kd = 2.0 * zeta * mass_kg * omega_n
    return PIDGains(kp=kp, ki=ki, kd=kd, omega_n=omega_n, zeta=zeta)


def load_config(config_path: Path | None = None) -> dict:
    path = config_path or (VERI_DIR / "config.json")
    with path.open("r", encoding="utf-8") as f:
        return json.load(f)


def load_thrust_curve(csv_path: Path | None = None) -> pd.DataFrame:
    """fpv-flight-calc'tan alinan tezgah itki egrisini okur."""
    path = csv_path or (VERI_DIR / "motor_thrust_curve.csv")
    df = pd.read_csv(path)
    required = {"throttle_pct", "thrust_g"}
    missing = required - set(df.columns)
    if missing:
        raise ValueError(f"Eksik CSV sutunlari: {sorted(missing)}")
    return df.sort_values("throttle_pct").reset_index(drop=True)


def max_total_thrust_n(cfg: dict, df_curve: pd.DataFrame | None = None) -> float:
    g = float(cfg["physics"]["g_m_s2"])
    n_m = int(cfg["drone"]["motor_count"])
    if df_curve is not None and not df_curve.empty:
        max_g = float(df_curve["thrust_g"].max()) * n_m
    else:
        max_g = float(cfg["motor_limits"]["max_thrust_per_motor_g"]) * n_m
    return (max_g * 1e-3) * g


def throttle_from_thrust_n(thrust_total_n: float, cfg: dict, df_curve: pd.DataFrame) -> tuple[float, bool]:
    """Toplam itkiyi (N) gaz yuzdesine cevirir; %20 alti ekstrapolasyon bayragi doner."""
    g = float(cfg["physics"]["g_m_s2"])
    n_m = int(cfg["drone"]["motor_count"])
    per_motor_g = max(thrust_total_n, 0.0) / g * 1e3 / n_m

    th_arr = df_curve["throttle_pct"].to_numpy(dtype=float)
    t_arr = df_curve["thrust_g"].to_numpy(dtype=float)

    min_measured_g = float(t_arr[0])
    is_extrap = per_motor_g < min_measured_g
    if is_extrap:
        # Sifir itki - sifir gaz dogrusal taban (yalnizca gosterge amacl)
        th_pct = float(th_arr[0] * (per_motor_g / min_measured_g))
    else:
        th_pct = float(np.interp(per_motor_g, t_arr, th_arr))
    return th_pct, is_extrap


def build_nominal_profile(cfg: dict) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """0 -> hover_alt basamagi, rampa inis ve zemin tutusu profili uretir."""
    dt = float(cfg["simulation"]["dt_s"])
    t_end = float(cfg["profile"]["t_end_s"])
    z_hover = float(cfg["profile"]["hover_alt_m"])
    t_hover_end = float(cfg["profile"]["hover_end_s"])
    v_desc = float(cfg["profile"]["descent_speed_m_s"])

    n_steps = int(round(t_end / dt)) + 1
    t = np.linspace(0.0, t_end, n_steps)
    z_ref = np.zeros_like(t)
    v_ref = np.zeros_like(t)

    descent_duration = z_hover / v_desc
    t_desc_end = t_hover_end + descent_duration

    for i, ti in enumerate(t):
        if ti <= t_hover_end:
            z_ref[i] = z_hover
            v_ref[i] = 0.0
        elif ti < t_desc_end:
            z_ref[i] = max(0.0, z_hover - v_desc * (ti - t_hover_end))
            v_ref[i] = -v_desc
        else:
            z_ref[i] = 0.0
            v_ref[i] = 0.0

    return t, z_ref, v_ref


def simulate_pid(
    cfg: dict,
    gains: PIDGains,
    t: np.ndarray,
    z_ref: np.ndarray,
    v_ref: np.ndarray | None = None,
    true_mass_kg: float | None = None,
    est_mass_kg: float | None = None,
    f_max_n: float | None = None,
    use_anti_windup: bool = True,
    use_ramp_v_ff: bool = True,
) -> pd.DataFrame:
    """Sabit adimli RK4 ile 1B dikey PID simulasyonu calistirir."""
    g = float(cfg["physics"]["g_m_s2"])
    m_true = float(cfg["drone"]["auw_nominal_kg"]) if true_mass_kg is None else float(true_mass_kg)
    m_est = m_true if est_mass_kg is None else float(est_mass_kg)
    f_cap = max_total_thrust_n(cfg) if f_max_n is None else float(f_max_n)

    if v_ref is None:
        v_ref = np.zeros_like(t)

    n = len(t)
    z_hist = np.zeros(n)
    v_hist = np.zeros(n)
    f_cmd_hist = np.zeros(n)
    f_app_hist = np.zeros(n)
    err_hist = np.zeros(n)
    int_hist = np.zeros(n)
    sat_hist = np.zeros(n, dtype=int)  # 0: normal, +1: ust doygunluk, -1: alt doygunluk

    z = 0.0
    v = 0.0
    integral = 0.0
    touchdown_speed = 0.0
    touched_down = False

    def deriv(state_z: float, state_v: float, force_n: float) -> tuple[float, float]:
        # Zemindeyken ve asagi itki varken normal tepki net kuvveti dengeler
        if state_z <= 0.0 and force_n <= m_true * g and state_v <= 0.0:
            return 0.0, 0.0
        return state_v, (force_n / m_true) - g

    for i in range(n):
        err = float(z_ref[i] - z)
        v_ff = float(v_ref[i]) if use_ramp_v_ff else 0.0
        f_cmd = m_est * g + gains.kp * err + gains.ki * integral + gains.kd * (v_ff - v)

        if f_cmd > f_cap:
            f_app = f_cap
            sat_flag = 1
        elif f_cmd < 0.0:
            f_app = 0.0
            sat_flag = -1
        else:
            f_app = f_cmd
            sat_flag = 0

        z_hist[i] = z
        v_hist[i] = v
        f_cmd_hist[i] = f_cmd
        f_app_hist[i] = f_app
        err_hist[i] = err
        int_hist[i] = integral
        sat_hist[i] = sat_flag

        if i == n - 1:
            break

        dt = float(t[i + 1] - t[i])

        # Kontrolcu tarafinda integral guncellemesi
        if gains.ki != 0.0:
            if use_anti_windup:
                block_upper = (sat_flag == 1) and (err > 0.0)
                block_lower = (sat_flag == -1) and (err < 0.0)
                if not (block_upper or block_lower):
                    integral += err * dt
            else:
                integral += err * dt

        # RK4 durum adimi
        k1_z, k1_v = deriv(z, v, f_app)
        k2_z, k2_v = deriv(z + 0.5 * dt * k1_z, v + 0.5 * dt * k1_v, f_app)
        k3_z, k3_v = deriv(z + 0.5 * dt * k2_z, v + 0.5 * dt * k2_v, f_app)
        k4_z, k4_v = deriv(z + dt * k3_z, v + dt * k3_v, f_app)

        z_next = z + (dt / 6.0) * (k1_z + 2.0 * k2_z + 2.0 * k3_z + k4_z)
        v_next = v + (dt / 6.0) * (k1_v + 2.0 * k2_v + 2.0 * k3_v + k4_v)

        if z_next <= 0.0 and v_next < 0.0:
            if not touched_down and t[i + 1] > float(cfg["profile"]["hover_end_s"]):
                touchdown_speed = abs(v_next)
                touched_down = True
            z_next = 0.0
            v_next = 0.0
        elif z_next < 0.0:
            z_next = 0.0
            if v_next < 0.0:
                v_next = 0.0

        z, v = z_next, v_next

    out = pd.DataFrame({
        "t_s": t,
        "z_ref_m": z_ref,
        "z_m": z_hist,
        "v_m_s": v_hist,
        "err_m": err_hist,
        "integral_m_s": int_hist,
        "f_cmd_n": f_cmd_hist,
        "f_app_n": f_app_hist,
        "sat_flag": sat_hist,
    })
    out.attrs["touchdown_speed_m_s"] = touchdown_speed
    return out

def analytical_step_response(t: np.ndarray, z_ref: float, omega_n: float, zeta: float) -> np.ndarray:
    """Doygunluksuz ikinci mertebe sistemin (Ki=0, m_est=m) kapali form cozumunu dondurur."""
    if zeta < 1.0 - 1e-12:
        wd = omega_n * np.sqrt(1.0 - zeta ** 2)
        env = np.exp(-zeta * omega_n * t)
        return z_ref * (1.0 - env * (np.cos(wd * t) + (zeta / np.sqrt(1.0 - zeta ** 2)) * np.sin(wd * t)))
    if abs(zeta - 1.0) <= 1e-12:
        return z_ref * (1.0 - (1.0 + omega_n * t) * np.exp(-omega_n * t))
    s = np.sqrt(zeta ** 2 - 1.0)
    s1 = -omega_n * (zeta - s)
    s2 = -omega_n * (zeta + s)
    return z_ref * (1.0 + (s2 * np.exp(s1 * t) - s1 * np.exp(s2 * t)) / (s1 - s2))


def compute_metrics(df: pd.DataFrame, hover_alt_m: float, hover_end_s: float) -> dict:
    mask_hover = df["t_s"] <= hover_end_s
    z_hover_seg = df.loc[mask_hover, "z_m"].to_numpy()
    t_hover_seg = df.loc[mask_hover, "t_s"].to_numpy()

    z_peak = float(np.max(z_hover_seg))
    overshoot_pct = max(0.0, (z_peak - hover_alt_m) / hover_alt_m * 100.0)

    # %2 yerlesme suresi (son kez +/- %2 bandina girdigi ann)
    band = 0.02 * hover_alt_m
    outside = np.where(np.abs(z_hover_seg - hover_alt_m) > band)[0]
    if len(outside) == 0:
        settling_s = 0.0
    elif outside[-1] + 1 < len(t_hover_seg):
        settling_s = float(t_hover_seg[outside[-1] + 1])
    else:
        settling_s = float("nan")

    sat_ratio = float(np.mean(df["sat_flag"].to_numpy() != 0))
    final_err_m = float(df.loc[mask_hover, "err_m"].iloc[-1])

    return {
        "z_peak_m": z_peak,
        "overshoot_pct": overshoot_pct,
        "settling_time_s": settling_s,
        "sat_ratio": sat_ratio,
        "hover_end_err_m": final_err_m,
        "touchdown_speed_m_s": float(df.attrs.get("touchdown_speed_m_s", 0.0)),
    }
