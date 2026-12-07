"""Refine the level-ground estimate from observed near-range returns."""

import numpy as np


def heights_above_floor(points):
    x, y, z = points.T
    near = (x >= .25) & (x <= 2.7) & (np.abs(z) < .115)
    if near.sum() < 35:
        return z
    x_fit, y_fit, z_fit = points[near][::3].T
    if np.ptp(x_fit) < .55 or np.ptp(y_fit) < .45:
        return z
    design = np.column_stack((x_fit, y_fit, np.ones_like(x_fit)))
    plane = np.linalg.lstsq(design, z_fit, rcond=None)[0]
    for _ in range(2):
        residual = z_fit-design @ plane
        center = np.median(residual)
        limit = max(.006, 3.*np.median(np.abs(residual-center)))
        keep = np.abs(residual-center) <= limit
        if keep.mean() < .60:
            return z
        plane = np.linalg.lstsq(design[keep], z_fit[keep], rcond=None)[0]
    if np.linalg.norm(plane[:2]) > .12 or abs(plane[2]) > .12:
        return z
    return z-(plane[0]*x+plane[1]*y+plane[2])
