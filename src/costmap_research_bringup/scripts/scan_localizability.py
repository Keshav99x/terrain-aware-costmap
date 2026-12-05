"""2-D scan-matching localizability (degeneracy) from a single laser scan.

Following Zhang, Kaess & Singh (ICRA 2016) and X-ICP (Tuna et al., T-RO
2024): for each return p with local surface normal n (fitted to its beam
neighbours), a point-to-line constraint has the Jacobian row
J = [n_x, n_y, p_x n_y - p_y n_x] with respect to the planar pose (x, y,
theta). H = sum J^T J is the scan's information matrix; its smallest
eigenvalue (normalised per valid return) measures how well the scan can
constrain the pose, and the eigenvector shows the weak direction. Rotation is
scaled by a characteristic length so the three axes are comparable.
"""

import numpy as np

# Rotation column is divided by this length (m) so a 1 rad error and a
# ROTATION_SCALE_M translation error weigh the same.
ROTATION_SCALE_M = 1.0


def scan_points(ranges, angle_min, angle_increment, range_min, range_max):
    ranges = np.asarray(ranges, dtype=float)
    angles = angle_min + np.arange(ranges.size) * angle_increment
    valid = np.isfinite(ranges) & (ranges >= range_min) & (ranges <= range_max)
    safe = np.where(valid, ranges, 0.0)
    return np.column_stack((safe * np.cos(angles), safe * np.sin(angles))), valid


def localizability(ranges, angle_min, angle_increment, range_min, range_max,
                   neighbours=3, max_gap=0.15, max_line_residual=0.03):
    """Return a dict with the valid-return fraction, the number of returns on
    locally straight surfaces, normalised eigenvalues of H (ascending) and the
    weakest direction (unit vector in x, y, theta-scaled)."""
    points, valid = scan_points(ranges, angle_min, angle_increment, range_min, range_max)
    # Neighbours are the adjacent *valid* returns in beam order, so random
    # dropouts thin the patches instead of breaking them (a scan matcher is
    # barely affected by missing points; it is affected by noise and by the
    # geometry the points span).
    kept = points[valid]
    n = len(kept)
    rows = []
    for i in range(n if n > 2 * neighbours else 0):
        idx = [(i + k) % n for k in range(-neighbours, neighbours + 1)]
        patch = kept[idx]
        # Reject patches that jump between surfaces.
        if np.max(np.hypot(*np.diff(patch, axis=0).T)) > max_gap:
            continue
        centred = patch - patch.mean(axis=0)
        _, singular, vt = np.linalg.svd(centred, full_matrices=False)
        if singular[-1] / np.sqrt(len(patch)) > max_line_residual:
            continue  # not locally straight
        normal = vt[-1]
        p = kept[i]
        rows.append((normal[0], normal[1], (p[0] * normal[1] - p[1] * normal[0]) / ROTATION_SCALE_M))
    result = {"valid_fraction": float(valid.mean()), "line_returns": len(rows)}
    if len(rows) < 3:
        result.update(eigenvalues=np.zeros(3), weak_direction=np.array([0.0, 0.0, 1.0]))
        return result
    jac = np.array(rows)
    information = jac.T @ jac / len(rows)
    values, vectors = np.linalg.eigh(information)
    result.update(eigenvalues=values, weak_direction=vectors[:, 0])
    return result
