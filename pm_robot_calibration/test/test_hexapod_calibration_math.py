"""Synthetic recovery tests for the hexapod (Smarpod) pivot calibration math.

A known ground truth (B__T__P, J__t__P) is used to simulate the laser
measurements of the calibration sphere for the real pose plan, then the
pipeline (fixed-radius sphere fit per set + pivot solver) must recover it.
"""
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), '..')))

from pm_robot_calibration.py_modules.hexapod_calibration.data_classes import (  # noqa: E402
    CALIBRATION_SPHERE_RADIUS_MM,
    Point,
    SphereMeasurement,
    SphereMeasurements,
    SphereSet,
    rotation_matrix_xyz,
    rotation_matrix_zyx,
)
from pm_robot_calibration.py_modules.hexapod_calibration.geometry_utils import (  # noqa: E402
    fit_sphere_fixed_radius,
)
from pm_robot_calibration.py_modules.hexapod_calibration.hexapod_calibration_runtime import (  # noqa: E402
    get_hexapod_calibration_positions_mm,
    get_hexapod_orientation_commands,
)
from pm_robot_calibration.py_modules.hexapod_calibration.sphere_calibration import (  # noqa: E402
    SphereCalibration,
)

# Same 3x3 grid (mm) as PmRobotCalibrationSmarpod.spawn_ball_frames.
GRID_MM = [(0, 0), (1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (-1, -1), (1, -1), (-1, 1)]

TRUE_B_R = rotation_matrix_zyx(*np.deg2rad([0.05, -0.08, 0.3]))
TRUE_B_T = np.array([1.2, -0.7, 57.3])     # mm
TRUE_J_T_P = np.array([0.3, -0.2, 12.0])   # mm


def _simulate(noise_um=0.0, true_radius=CALIBRATION_SPHERE_RADIUS_MM,
              true_rotation=rotation_matrix_zyx, seed=0):
    """Build a SphereCalibration from simulated top-of-sphere laser points."""
    rng = np.random.default_rng(seed)
    sphere_sets = []
    for x_cmd, y_cmd in get_hexapod_calibration_positions_mm():
        for cmd in get_hexapod_orientation_commands():
            R_n = true_rotation(*np.deg2rad([cmd['rx_cmd'], cmd['ry_cmd'], cmd['rz_cmd']]))
            center = TRUE_B_T + TRUE_B_R @ (np.array([x_cmd, y_cmd, 0.0]) + R_n @ TRUE_J_T_P)
            # The grid is centred on the *predicted* top, which is slightly off.
            grid_center = center[:2] + rng.normal(0.0, 0.02, 2)

            measurements = SphereMeasurements()
            for i, (gx, gy) in enumerate(GRID_MM):
                px, py = grid_center[0] + gx, grid_center[1] + gy
                dz = np.sqrt(true_radius**2 - (px - center[0])**2 - (py - center[1])**2)
                pz = center[2] + dz + rng.normal(0.0, noise_um * 1e-3)
                sid = f'CAL_Smarpod_Ball_{i + 1}'
                measurements.add_sphere_measurement(sid, SphereMeasurement(sid, Point(px, py, pz)))

            sphere_sets.append(SphereSet(
                sphere_set_id=f"x{x_cmd}_y{y_cmd}_rx{cmd['rx_cmd']}_ry{cmd['ry_cmd']}_rz{cmd['rz_cmd']}",
                rx_cmd=cmd['rx_cmd'], ry_cmd=cmd['ry_cmd'], rz_cmd=cmd['rz_cmd'],
                x_cmd=x_cmd, y_cmd=y_cmd,
                sphere_measurements=measurements,
            ))
    return SphereCalibration(sphere_sets=sphere_sets)


def _solve(sc, radius=CALIBRATION_SPHERE_RADIUS_MM):
    result = sc.solve_pivot_calibration(sc.fit_sphere_per_set(radius_mm=radius))
    dR = result.B_T_P[:3, :3] @ TRUE_B_R.T
    rot_err_deg = np.rad2deg(np.arccos(np.clip((np.trace(dR) - 1.0) / 2.0, -1.0, 1.0)))
    bt_err_um = (result.B_T_P[:3, 3] - TRUE_B_T) * 1e3
    jt_err_um = (result.J_t_P - TRUE_J_T_P) * 1e3
    return result, bt_err_um, jt_err_um, rot_err_deg


def test_fixed_radius_sphere_fit_recovers_center():
    center = np.array([1.0, -2.0, 50.0])
    points = np.array([
        [center[0] + gx, center[1] + gy,
         center[2] + np.sqrt(CALIBRATION_SPHERE_RADIUS_MM**2 - gx**2 - gy**2)]
        for gx, gy in GRID_MM
    ])
    fitted, rms, _ = fit_sphere_fixed_radius(points, CALIBRATION_SPHERE_RADIUS_MM)
    assert np.allclose(fitted, center, atol=1e-6)
    assert rms < 1e-6


def test_pivot_calibration_noise_free_recovery():
    result, bt_err, jt_err, rot_err = _solve(_simulate(noise_um=0.0))
    assert result.converged
    assert np.all(np.abs(bt_err) < 0.5)
    assert np.all(np.abs(jt_err) < 0.5)
    assert rot_err < 1e-3
    assert result.rms_error_mm * 1e3 < 0.5


@pytest.mark.parametrize('seed', range(5))
def test_pivot_calibration_noisy_recovery(seed):
    result, bt_err, jt_err, rot_err = _solve(_simulate(noise_um=1.0, seed=seed))
    assert result.converged
    assert np.all(np.abs(bt_err) < 10.0)
    assert np.all(np.abs(jt_err) < 10.0)
    assert rot_err < 0.03
    assert result.rms_error_mm * 1e3 < 5.0


def test_radius_error_maps_into_pivot_height():
    """Characterisation: a wrong assumed radius biases B_t_P.z ~1:1, invisibly."""
    true_radius = CALIBRATION_SPHERE_RADIUS_MM - 0.05
    result, bt_err, _, _ = _solve(_simulate(true_radius=true_radius))
    assert bt_err[2] == pytest.approx(-50.0, abs=5.0)
    assert result.rms_error_mm * 1e3 < 2.0  # the residuals do not reveal it


def test_wrong_rotation_convention_is_visible_in_residuals():
    """If the hexapod used R = Rx Ry Rz, the zyx model must show large residuals."""
    result, _, _, _ = _solve(_simulate(true_rotation=rotation_matrix_xyz))
    assert result.rms_error_mm * 1e3 > 5.0
