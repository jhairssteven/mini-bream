#!/usr/bin/env python3
"""Unit checks for surge brake softener + surge-priority allocator (Test A)."""
from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

PKG = Path(__file__).resolve().parent
sys.path.insert(0, str(PKG))

from ground_speed_mpc import GroundSpeedMPC, GroundSpeedMpcConfig  # noqa: E402
from inner_control import (  # noqa: E402
    Allocator,
    SurgePI,
    ThrusterMap,
    platform_thrust_commands,
    speed_from_surge_force,
    surge_force_from_speed,
    x_max_for_moment,
    yaw_rate_room,
)


def test_surge_overspeed_brake_clamped() -> None:
    """At Ud>0 and large overspeed, X must stay >= brake_x_min (no slam reverse)."""
    legacy = SurgePI(
        kp=9.12,
        ki=0.63,
        k_ff=3.92,
        dx_max=70.0,
        ff_overspeed_fade_mps=0.12,
        brake_x_min=-26.0,
        brake_kp_scale=1.0,
        u_lpf_tau_s=0.05,
    )
    patched = SurgePI(
        kp=9.12,
        ki=0.63,
        k_ff=3.92,
        dx_max=25.0,
        ff_overspeed_fade_mps=0.40,
        brake_x_min=-10.0,
        brake_kp_scale=0.4,
        u_lpf_tau_s=0.05,
    )
    ud, u_fast, dt = 0.35, 0.70, 0.1
    # Warm filters / allow slew to settle toward steady command
    x_leg = x_pat = 0.0
    for _ in range(40):
        x_leg = legacy.step(ud, u_fast, dt)
        x_pat = patched.step(ud, u_fast, dt)
    assert x_pat >= -10.0 - 1e-6, f"patched X={x_pat} below brake floor"
    assert x_leg < x_pat - 0.5, f"legacy should brake harder than patched ({x_leg} vs {x_pat})"
    print(f"OK overspeed brake: legacy X={x_leg:.2f}  patched X={x_pat:.2f}")


def test_allocator_keeps_moment_and_cuts_surge() -> None:
    """A small moment keeps both motors forward. A large one cuts surge and may reverse."""
    alloc = Allocator()
    tl, tr = alloc.allocate(8.0, 2.0)
    assert tl > 0.0 and tr > 0.0, f"small moment reversed a motor: {tl}, {tr}"
    tl_y, tr_y = alloc.allocate(80.0, 50.0)
    assert min(tl_y, tr_y) < 0.0, f"large moment stayed same-sign: {tl_y}, {tr_y}"
    assert max(abs(tl_y), abs(tr_y)) <= 100.0 + 1e-6
    x_cap = x_max_for_moment(50.0, 100.0, 0.59)
    u_cap = speed_from_surge_force(x_cap, 25.0, 40.0)
    assert u_cap < speed_from_surge_force(x_max_for_moment(2.0, 100.0, 0.59))
    print(f"OK diamond alloc: small {tl:.1f}/{tr:.1f}  yaw {tl_y:.1f}/{tr_y:.1f}  u_cap={u_cap:.2f}")


def test_mpc_plan_stays_inside_diamond() -> None:
    """High speed and a heading error must share the thruster diamond."""
    mpc = GroundSpeedMPC(
        GroundSpeedMpcConfig(
            horizon=8, dt=0.4, u_min=0.05, u_max=1.8, r_max=0.9,
            max_iter=30, w_u=20.0, w_r=0.05, w_path=80.0,
        )
    )
    ref = [(float(i) * 0.8, 0.0) for i in range(30)]
    sol = mpc.solve(0.0, 1.0, 1.2, ref, u_nom=1.6)
    assert sol.success
    tight = False
    for u, r in zip(sol.u_seq, sol.r_seq):
        room = yaw_rate_room(
            float(u), r_max=0.9, t_max=100.0, sep_m=0.59, lin=25.0, quad=40.0, yaw_damp=80.0
        )
        assert abs(float(r)) <= room + 1e-3, f"r={r} exceeds room {room} at U={u}"
        assert float(surge_force_from_speed(u)) <= 200.0 + 1e-3
        if abs(float(r)) > 0.5 * room and room < 0.9 - 1e-3:
            tight = True
    assert tight, "diamond never limited yaw rate below r_max"
    print(f"OK mpc diamond: U={sol.u_seq.min():.2f}..{sol.u_seq.max():.2f}  rmax={np.max(np.abs(sol.r_seq)):.2f}")


def test_first_solve_seeds_from_path() -> None:
    """No previous solution: the guess follows a turn in the reference.

    max_iter=0 leaves the solver on that guess, so the published path is the seed.
    """
    cfg = GroundSpeedMpcConfig(
        horizon=8, dt=1.0, u_min=0.05, u_max=1.8, r_max=0.9,
        max_iter=0, u_nom=1.0,
    )
    ref = [(float(i), 0.0) for i in range(5)] + [(4.0, float(j)) for j in range(1, 12)]
    cold = GroundSpeedMPC(cfg)
    sol = cold.solve(0.0, 0.0, 0.0, ref, u_nom=1.0)
    assert sol.path_xy[-1, 1] > 1.0, f"seed stayed straight, end={sol.path_xy[-1]}"
    assert float(np.max(sol.r_seq)) > 0.2, f"seed yaw rate never turned: {sol.r_seq}"
    assert float(np.max(sol.r_seq[:3])) < 0.05, f"turned before the corner: {sol.r_seq}"
    print(f"OK path seed: end_y={sol.path_xy[-1, 1]:.2f}  rmax={float(np.max(sol.r_seq)):.2f}")


def test_reseed_when_plan_leaves_the_solution() -> None:
    """A stored straight run is replaced when the reference turns away from it."""
    cfg = GroundSpeedMpcConfig(
        horizon=8, dt=1.0, u_min=0.05, u_max=1.8, r_max=0.9,
        max_iter=0, u_nom=1.0, reseed_margin_m=0.5,
    )
    ref = [(0.0, float(i)) for i in range(16)]
    mpc = GroundSpeedMPC(cfg)
    mpc._u_prev = np.full(8, 1.0)
    mpc._r_prev = np.zeros(8)
    sol = mpc.solve(0.0, 0.0, 0.0, ref, u_nom=1.0)
    assert sol.path_xy[-1, 1] > 1.0, f"kept the straight solution, end={sol.path_xy[-1]}"
    assert float(np.max(sol.r_seq)) > 0.2, f"reseed yaw rate never turned: {sol.r_seq}"
    print(f"OK reseed: end_y={sol.path_xy[-1, 1]:.2f}  rmax={float(np.max(sol.r_seq)):.2f}")


def test_keeps_warm_start_when_plan_matches() -> None:
    """A stored solution already on the reference is kept, including its speed."""
    cfg = GroundSpeedMpcConfig(
        horizon=8, dt=1.0, u_min=0.05, u_max=1.8, r_max=0.9,
        max_iter=0, u_nom=1.0, reseed_margin_m=0.5,
    )
    ref = [(float(i), 0.0) for i in range(20)]
    mpc = GroundSpeedMPC(cfg)
    mpc._u_prev = np.full(8, 0.8)
    mpc._r_prev = np.zeros(8)
    sol = mpc.solve(0.0, 0.0, 0.0, ref, u_nom=1.0)
    assert np.allclose(sol.u_seq, 0.8), f"speed was replaced by the seed: {sol.u_seq}"
    assert float(np.max(np.abs(sol.r_seq))) < 1e-6
    print(f"OK keep warm start: U={float(sol.u_seq[0]):.2f}")


def test_forward_tracking_still_pushes() -> None:
    """When slow, patched loop still commands forward X."""
    pi = SurgePI(kp=40.0, ki=8.0, k_ff=35.0, dx_max=200.0, brake_x_min=-10.0)
    x = 0.0
    for _ in range(30):
        x = pi.step(0.35, 0.10, 0.1)
    assert x > 5.0, f"expected forward thrust, got {x}"
    print(f"OK underspeed accel: X={x:.2f}")


def test_platform_publishes_normalized_command() -> None:
    """Commands are fmap.inverse in [-1, 1]. Logged forces stay in newtons."""
    fmap = ThrusterMap(t_max=100.0, n_db=0.02, c1=100.0, c2=0.0)
    n_l, n_r, fl, fr = platform_thrust_commands(0.5, 0.5, fmap)
    assert abs(n_l - 0.02) < 1e-9 and abs(n_r - 0.02) < 1e-9  # n_db bump
    assert abs(fl - 0.5) < 1e-9 and abs(fr - 0.5) < 1e-9
    n_full, _, _, _ = platform_thrust_commands(100.0, 100.0, fmap)
    assert abs(n_full - 1.0) < 1e-9
    print(f"OK platform cmds: n={n_l:.3f} force={fl:.2f} N  full n={n_full:.1f}")


def test_plant_limits_allow_near_2mps() -> None:
    """X_max=200 N and T_max=100 N are consistent with U_ss≈1.95 m/s hydro."""
    x_max, t_max, b = 200.0, 100.0, 0.59
    assert abs(x_max - 2.0 * t_max) < 1e-9
    # Steady drag X = 25U + 40U^2 at U=1.94 → ~200 N
    u = 1.94
    x_drag = 25.0 * u + 40.0 * u * u
    assert 195.0 <= x_drag <= 205.0, f"unexpected drag X={x_drag}"
    n_diamond = b * t_max
    assert 55.0 <= n_diamond <= 60.0
    print(f"OK plant diamond: X_max={x_max:.0f}  T_max={t_max:.0f}  N_diam≈{n_diamond:.1f}")


def main() -> int:
    test_surge_overspeed_brake_clamped()
    test_allocator_keeps_moment_and_cuts_surge()
    test_mpc_plan_stays_inside_diamond()
    test_first_solve_seeds_from_path()
    test_reseed_when_plan_leaves_the_solution()
    test_keeps_warm_start_when_plan_matches()
    test_forward_tracking_still_pushes()
    test_platform_publishes_normalized_command()
    test_plant_limits_allow_near_2mps()
    print("Test A PASSED")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
