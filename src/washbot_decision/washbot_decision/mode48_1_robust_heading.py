"""Bounded local heading support; raw-beam EDGE remains in perception_core."""
import math
import numpy as np
from washbot_decision.mode48_1_perception_core import scan_points, line_heading


def heading_segment(scan, cfg, points_indices=None):
    points, indices = points_indices if points_indices is not None else scan_points(scan, cfg)
    roi = ((points[:, 0] >= -cfg.fit_rear) & (points[:, 0] <= cfg.fit_front)
           & (points[:, 1] > .02) & (points[:, 1] <= cfg.fit_max_distance))
    p, ix = points[roi], indices[roi]
    info = dict(gap_count=0, bridged_gap_count=0)
    if not len(p):
        return None, info
    cuts = []
    bridged = []
    distances = np.linalg.norm(np.diff(p, axis=0), axis=1)
    missing_beams = np.diff(ix)-1
    breaks = np.nonzero((missing_beams != 0) | (distances > cfg.line_join_gap))[0]
    for i in breaks:
        missing = int(missing_beams[i])
        distance = float(distances[i])
        info['gap_count'] += 1
        merge = False
        # Two real points on each side establish local tangent; never invent returns.
        if (0 <= missing <= 2 and distance <= .025 and i >= 1 and i+2 < len(p)
                and ix[i]-ix[i-1] == 1 and ix[i+2]-ix[i+1] == 1):
            a, b, jump = p[i]-p[i-1], p[i+2]-p[i+1], p[i+1]-p[i]
            na, nb = np.linalg.norm(a), np.linalg.norm(b)
            if min(na, nb) > .0001:
                a, b = a/na, b/nb
                cross = lambda u, v: abs(float(u[0]*v[1]-u[1]*v[0]))
                merge = (float(a@b) >= math.cos(math.radians(15))
                         and cross(a, jump) <= .006 and cross(b, jump) <= .006
                         and float(a@jump) > 0 and float(b@jump) > 0)
        if merge:
            bridged.append(i)
        else:
            cuts.append(i+1)
    candidates = []
    for group in np.split(np.arange(len(p)), cuts):
        q = p[group]
        near = q[np.abs(q[:, 0]) <= .10]
        if len(near) >= cfg.line_min_points:
            candidates.append((float(np.median(near[:, 1])), q,
                               int(sum(group[0] <= j < group[-1] for j in bridged))))
    if not candidates:
        return None, info
    _, q, info['bridged_gap_count'] = min(candidates, key=lambda x: x[0])
    return q, info


def robust_heading(q, cfg):
    out = dict(heading=None, heading_valid=False, heading_confidence=0.,
               segment_span=0., inlier_count=0, fit_residual=None,
               front_window_count=0, rear_window_count=0, method='invalid')
    if q is None or len(q) < cfg.line_min_points:
        return out
    q = q[np.all(np.isfinite(q), axis=1)]
    if len(q) < cfg.line_min_points:
        return out
    center = np.median(q, axis=0)
    cov = (q-center).T@(q-center)/len(q)
    _, vec = np.linalg.eigh(cov)
    normal = vec[:, 0]
    residual = np.abs((q-center)@normal)
    # One deterministic trim, then one 2x2 refit. No random consensus search.
    cutoff = min(cfg.line_threshold, max(.003, 3.*float(np.median(residual))))
    clean = q[residual <= cutoff]
    if len(clean) < cfg.line_min_points or len(clean)/len(q) < .8:
        return out
    center = np.mean(clean, axis=0)
    _, vec = np.linalg.eigh((clean-center).T@(clean-center)/len(clean))
    tangent, normal = vec[:, 1], vec[:, 0]
    span = float(np.ptp(clean@tangent))
    rms = float(np.sqrt(np.mean(((clean-center)@normal)**2)))
    back = clean[np.abs(clean[:, 0]+cfg.heading_window_center) <= cfg.heading_window_half_width]
    front = clean[np.abs(clean[:, 0]-cfg.heading_window_center) <= cfg.heading_window_half_width]
    out.update(segment_span=span, inlier_count=len(clean), fit_residual=rms,
               front_window_count=len(front), rear_window_count=len(back))
    if span < .10 or rms > .006:
        return out
    theta = line_heading(math.atan2(float(tangent[1]), float(tangent[0])))
    method = 'tls_fallback'
    if min(len(back), len(front)) >= cfg.heading_window_min_points:
        delta = np.median(front, axis=0)-np.median(back, axis=0)
        window = line_heading(math.atan2(float(delta[1]), float(delta[0])))
        if abs(line_heading(window-theta)) <= math.radians(8):
            theta, method = window, 'dual_window'
    if abs(theta) > cfg.line_max_angle:
        return out
    confidence = min(1., span/.20)*min(1., len(clean)/20.)*max(0., 1-rms/.012)
    out.update(heading=theta, heading_valid=True, heading_confidence=confidence, method=method)
    return out
