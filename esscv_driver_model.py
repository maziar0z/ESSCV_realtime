"""ESSCV driver model for the road test: IDM inversion (MPC acceleration -> target speed shown to the driver)
and online calibration of the IDM to the driver.

Display (same rules as the simulation's MPCIDM maincontrol_plotter.py, no leader):
  IDM:  acc = a * [1 - (v/v0)^4 - (s*/s)^2],  s* = s0 + v*T
  * s (gap) is "no leader" (MAX_GAP*1.2) except on red/yellow before the stop bar, where it is the
    distance to the stop bar; within 80 m of the stop bar s* = MINGAP + 1.
  * target v0 = v * (1 - acc_mpc/a - (s*/s)^2)^(-1/4); if that has no solution or the car is at standstill,
    target = v + acc_mpc*dt (simulation's fallback).
  * a is always the driver's calibrated a. The simulation's rule that raised a to ACCEL_RATE when the gap is
    large (s*/s < 0.2) is dropped (2026-12-02): with no leader it applied far from every red and overrode the
    calibrated a on 23 % of the IDM ticks of 2026-11-19.
  * target above the speed limit -> show the current speed (the simulation's "Driver_acc = 0" rule).
  * after the stop bar -> show the speed limit (the simulation accelerates back to free flow at 2 m/s^2).

Calibration (road test has no leader, so the simulation's spacing fit does not apply): fit a so that the
IDM, driven by the target speed that was *shown* and integrated over each 1 s tick, reproduces the driver's
measured speed at the next tick. Integrating matters: at 1 Hz a responsive driver closes much of the gap to
the shown speed within the tick, so fitting the IDM's instantaneous acceleration to the tick-average
acceleration underestimates a. Bounded least squares on consecutive ticks (<= 1.5 s apart) within 500 m of
the stop bar with v > 1 m/s, using only ticks whose shown target came from the IDM inversion, with fresh
SPaT, a target that asked for a real change, and a new OBU message at both ends of the tick.
Only a is calibrated. T and s0 stay fixed: with no leader they only act through the stop-bar gap on a red,
and on the road (2026-11-19) the fit error changed by < 2 % over the whole T range, so T drifted to a bound
on noise. The live update (update_params) moves a gradually: only when there are new ticks, half way to the
fit, at most CAL_STEP_MAX per update; the driver's a is kept across restarts by warning_block_ESSCV.py.

Display rules added after the 2026-11-19 road test:
  * the shown speed never drops more than MAX_DROP below the current speed unless a stop is required (with a
    weak follower's low a, a gentle MPC slow-down inverts to a big speed drop);
  * on a green the car can make, when slow or stopped, the display shows at least a gentle 'go' speed (the
    MPC can be content to stay stopped when the green lasts beyond its 10 s horizon).
"""
import numpy as np
import pandas as pd
from scipy.optimize import minimize_scalar

DELTA = 4
MAX_GAP = 80.0
MINGAP = 2.5
ACCEL_RATE = 2.0        # simulation accel_rate (Veh_Parameter().max_acc)
DISPLAY_DT = 0.5        # simulation dt used in the fallback target
NEAR_SIGNAL = 80.0      # m: within this distance of the stop bar s* = MINGAP + 1
CON_RANGE = 500.0       # V2I range (m)
RESTART_SPEED = 5.0     # m/s (~11 mph): below this, an accelerating MPC plan sets a floor on the target
RESTART_AHEAD = 3.0     # s: the floor is the MPC's planned speed this far ahead

# initial IDM parameters (simulation IDM_Param: a=1.61, s0=4, T=2.5 capped at 1.5 in the simulation)
INIT_PARAMS = {"a": 1.61, "T": 1.5, "s0": 4.0}
BOUNDS = {"a": (0.3, 4.5)}   # only a is calibrated; T and s0 are fixed (not identifiable without a leader)
CAL_SUBSTEPS = 10       # integration substeps per tick in the calibration
CAL_ACC_LIMITS = (-4.5, 3.0)
MIN_TARGET_CHANGE = 2.0 / 2.23694   # m/s: calibrate only on ticks whose target differed from the speed by >= 2 mph
PRIOR_TICKS = 20        # the prior toward the run's starting a weighs as much as this many ticks ...
PRIOR_SCALE = 0.005     # ... each with this squared speed error ((m/s)^2) per 100 % deviation of a (light: data dominates)
CAL_BLEND = 0.5         # live update: move this fraction of the way to the fit ...
CAL_STEP_MAX = 0.2      # ... but at most +-20 % per update

# display
MAX_DROP = 10.0 / 2.23694   # m/s: shown speed at most 10 mph below the current speed unless a stop is required
GO_ACC = 1.0                # m/s^2: green-start floor = speed + GO_ACC * RESTART_AHEAD (3 m/s ~ 7 mph from a stop)
IDM_SOURCES = ("idm", "idm_cap")   # display sources whose value came from the IDM inversion


def gap_to_use(pos_ego, red_now):
    """Gap s for the IDM: no leader, except the stop bar on red/yellow (before the bar, within range)."""
    spacing = MAX_GAP * 1.2
    if red_now and 0 < pos_ego <= CON_RANGE:
        spacing = min(spacing, max(pos_ego, 1.0))
    return spacing


def target_speed(acc_mpc, spd, pos_ego, red_now, freev, params):
    """Speed (m/s) to show the driver so that an IDM driver produces acc_mpc."""
    if pos_ego < 0:   # passed the stop bar: back to free-flow speed
        return freev
    a, T, s0 = params["a"], params["T"], params["s0"]
    spacing = gap_to_use(pos_ego, red_now)
    s_star = s0 + max(0.0, spd * T)
    if abs(pos_ego) <= NEAR_SIGNAL:
        s_star = MINGAP + 1
    bracket = 1 - acc_mpc / a - (s_star / spacing) ** 2
    if bracket >= 0 and spd > 0.1:
        v0 = bracket ** (-1 / DELTA) * spd
    else:   # no v0 gives acc_mpc (or standstill): fallback
        v0 = spd + acc_mpc * DISPLAY_DT
    if v0 > freev:   # above the speed limit: hold the current speed
        v0 = spd
    return max(0.0, v0)


def passer(pos_ego, spd_ego, red_now):
    """RLRWS passer rule: close to the stop bar, slow, and red -> tell the driver to stop."""
    return 0 <= pos_ego <= 60 and spd_ego <= 4 and red_now


def display_target(acc_mpc, spd, pos_ego, red_now, freev, params, advice_ok, stop_speed=None, restart_speed=None,
                   green_go=False):
    """Target speed (m/s) for the display, including the no-advice and stop-at-red cases.
    advice_ok: approaching a signal within range with fresh SPaT from the right intersection. Otherwise
    there is nothing to advise and the display shows a neutral 'no advice' (target None), never a speed
    limit (it can belong to an approach already passed) and never a red/gold circle.
    stop_speed: the MPC's planned speed ~1 s ahead when it must stop for a red (else None); the display
    never shows more than that, because the IDM inversion alone cannot ask for a stop (no leader).
    restart_speed: the MPC's planned speed ~3 s ahead. When the car is slow and the MPC wants to accelerate,
    the display shows at least that, because the inversion (target proportional to the current speed) can
    only suggest a few mph more than the current speed when starting from (near) standstill.
    green_go: the light is green, the car can make it and no stop is required. When slow, the display then
    shows at least speed + GO_ACC * RESTART_AHEAD even if the MPC plans to stay (it can, when the green lasts
    beyond its horizon: on 2026-11-19 it showed '0' for 5 s on a fresh green).
    Returns (target, source); source says which rule set the value ("none", "passer", "stop", "restart",
    "idm", or "idm_cap" when the IDM value was limited to MAX_DROP below the current speed). Only IDM_SOURCES
    rows are used for calibration: the others are not IDM-inversion outputs."""
    if pos_ego < 0 or not advice_ok:
        return None, "none"
    if passer(pos_ego, spd, red_now):
        return 0.0, "passer"
    target = target_speed(acc_mpc, spd, pos_ego, red_now, freev, params)
    if stop_speed is not None:   # must stop: never more than the stopping speed, no restart floor, no drop cap
        return (stop_speed, "stop") if stop_speed < target else (target, "idm")
    if spd < RESTART_SPEED:
        floor = restart_speed if (restart_speed is not None and acc_mpc > 0) else None
        if green_go:
            floor = max(floor or 0.0, spd + GO_ACC * RESTART_AHEAD)
        if floor is not None and floor > target:
            return min(floor, freev), "restart"
    if target < spd - MAX_DROP:
        return spd - MAX_DROP, "idm_cap"
    return target, "idm"


def idm_acc(params, spd, v0_shown, pos_ego, red_now):
    a, T, s0 = params
    spacing = np.array([gap_to_use(p, r) for p, r in zip(pos_ego, red_now)])
    s_star = np.where(np.abs(pos_ego) <= NEAR_SIGNAL, MINGAP + 1, s0 + np.maximum(0, spd * T))
    v0 = np.maximum(v0_shown, 0.1)
    return a * (1 - (spd / v0) ** DELTA - (s_star / spacing) ** 2)


def load_calibration_rows(csv_path):
    """Ticks usable for calibration from record_data:
    (speed, shown target, distance to bar, red, speed at the next tick, tick length)."""
    df = pd.read_csv(csv_path)
    need = {"timestamp", "spd_ego", "pos_ego", "target_speed_mps", "red_now"}
    if df.empty or not need.issubset(df.columns):
        return None
    idm_shown = df["display_source"].isin(IDM_SOURCES) if "display_source" in df else pd.Series(True, index=df.index)
    # only ticks the driver had a reason to follow: fresh SPaT from the right intersection, and a target that
    # asked for a real change (on the road, ticks with stale/uninformative advice taught it 'unresponsive')
    fresh = df["spat_fresh"].astype(str).str.lower().eq("true") if "spat_fresh" in df else pd.Series(True, index=df.index)
    asks_change = (df["target_speed_mps"] - df["spd_ego"]).abs() >= MIN_TARGET_CHANGE
    idm_shown = idm_shown & fresh & asks_change
    try:
        t = pd.to_datetime(df["timestamp"], format="mixed", errors="coerce")
    except (TypeError, ValueError):
        t = pd.to_datetime(df["timestamp"], errors="coerce")
    dt = t.diff().dt.total_seconds()
    valid = (dt > 0) & (dt <= 1.5)   # consecutive ticks only (calibration rows are not contiguous otherwise)
    # a new OBU message at both ends of the tick: the OBU feed sometimes repeats the whole message (position and
    # speed) for a few s and then catches up (2026-11-19: 12-24 % of moving ticks), which looks like
    # 'no response, then a jump'
    repeated = (df["spd_ego"].diff() == 0) & (df["pos_ego"].diff() == 0)
    valid = valid & ~repeated & ~repeated.shift(1, fill_value=False)
    # the driver responds over (t-1, t] to what was shown at t-1, starting from the state at t-1
    prev = df.shift(1)
    m = (valid & (prev["pos_ego"] >= 0) & (prev["pos_ego"] <= CON_RANGE) & (prev["spd_ego"] > 1)
         & prev["target_speed_mps"].notna() & idm_shown.shift(1, fill_value=False)).values
    if m.sum() == 0:
        return None
    return (prev["spd_ego"].values[m].astype(float), prev["target_speed_mps"].values[m].astype(float),
            prev["pos_ego"].values[m].astype(float), prev["red_now"].values[m].astype(bool),
            df["spd_ego"].values[m].astype(float), dt.values[m].astype(float))


def integrate_ticks(params, spd, v0_shown, pos, red, dt, n=CAL_SUBSTEPS):
    """Speed at the end of each tick for an IDM driver who starts at (spd, pos) and is shown v0_shown."""
    v, p = spd.copy(), pos.copy()
    for _ in range(n):
        acc = np.clip(idm_acc(params, v, v0_shown, p, red), *CAL_ACC_LIMITS)
        v = np.maximum(0.0, v + acc * dt / n)
        p = p - v * dt / n
    return v


def calibrate(rows, params, a_prior=None):
    """Bounded least-squares fit of a to the measured speed at the next tick, integrating the IDM over each
    tick; T and s0 are kept as in params. A prior pulls a toward a_prior (the driver's a at the start of the
    run; INIT_PARAMS a if None) with the weight of PRIOR_TICKS ticks, so few or noisy ticks can't drag it to a
    bound; with many informative ticks the data dominates.
    Returns (params with the fitted a, J = mean squared speed error, (m/s)^2, without the prior term)."""
    spd, v0_shown, pos, red, v_next, dt = rows
    T, s0 = params["T"], params["s0"]
    a0 = INIT_PARAMS["a"] if a_prior is None else a_prior
    w = PRIOR_TICKS / len(spd)
    fit = lambda a: float(np.mean((integrate_ticks([a, T, s0], spd, v0_shown, pos, red, dt) - v_next) ** 2))
    J = lambda a: fit(a) + w * PRIOR_SCALE * ((a - a0) / a0) ** 2
    res = minimize_scalar(J, bounds=BOUNDS["a"], method="bounded", options={"xatol": 1e-3})
    return {"a": float(res.x), "T": T, "s0": s0}, fit(res.x)


def update_params(params, fitted):
    """Live update of a: CAL_BLEND of the way from the current a to the fitted one, at most CAL_STEP_MAX
    (relative) per update, within BOUNDS. T and s0 are unchanged."""
    a = params["a"]
    step = CAL_BLEND * (fitted["a"] - a)
    step = float(np.clip(step, -CAL_STEP_MAX * a, CAL_STEP_MAX * a))
    return {**params, "a": float(np.clip(a + step, *BOUNDS["a"]))}
