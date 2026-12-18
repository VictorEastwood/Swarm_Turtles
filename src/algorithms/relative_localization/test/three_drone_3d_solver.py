"""Offline yaw-and-translation fits for aligned odometry and UWB ranges."""

from dataclasses import dataclass
from itertools import combinations, product

import numpy as np
from scipy.optimize import least_squares


HUBER_DELTA_M = 0.30
MIN_DISTINCT_TRANSLATION_M = 0.10
MIN_DISTINCT_YAW_RAD = np.deg2rad(5.0)
IDENTITY = np.zeros(4)


@dataclass(frozen=True)
class Candidate:
    """A local solution ranked by its training Huber score."""

    transforms: dict
    robust_rmse_m: float
    rmse_m: float
    singular_values: np.ndarray

    @property
    def observability_ratio(self):
        if not self.singular_values.size or self.singular_values[0] == 0:
            return 0.0
        return float(self.singular_values[-1] / self.singular_values[0])


def _wrap(angle):
    return (angle + np.pi) % (2 * np.pi) - np.pi


def _rotate(points, yaw):
    cosine, sine = np.cos(yaw), np.sin(yaw)
    rotation = np.array([[cosine, sine, 0.0], [-sine, cosine, 0.0], [0.0, 0.0, 1.0]])
    return points @ rotation


def predict(samples, edge, transforms, dimensions):
    """Predict the range from columns [time, xyz_i, xyz_j, range]."""
    i, j = edge
    left, right = transforms[i], transforms[j]
    separation = (
        _rotate(samples[:, 1:4], left[3]) + left[:3]
        - _rotate(samples[:, 4:7], right[3]) - right[:3]
    )
    return np.linalg.norm(separation[:, :dimensions], axis=1)


def _blocks(samples, edge, transforms, dimensions):
    i, j = edge
    left, right = transforms[i], transforms[j]
    a = _rotate(samples[:, 1:4], left[3])
    b = _rotate(samples[:, 4:7], right[3])
    difference = (a + left[:3] - b - right[:3])[:, :dimensions]
    distance = np.linalg.norm(difference, axis=1)
    direction = difference / np.maximum(distance, 1e-12)[:, None]
    a_yaw = -direction[:, 0] * a[:, 1] + direction[:, 1] * a[:, 0]
    b_yaw = -direction[:, 0] * b[:, 1] + direction[:, 1] * b[:, 0]
    return (
        distance - samples[:, 7],
        np.column_stack((direction, a_yaw)),
        -np.column_stack((direction, b_yaw)),
    )


def range_residual_jacobian(samples_by_edge, transforms, reference, dimensions):
    """
    Return unweighted residuals and their analytic Jacobian.

    Rows follow the sorted edges and sample order. Columns follow sorted non-reference
    robot IDs, with each block ordered as active translations followed by yaw in radians.
    """
    width = dimensions + 1
    free = [robot for robot in sorted(transforms) if robot != reference]
    columns = {robot: slice(index * width, (index + 1) * width)
               for index, robot in enumerate(free)}
    residuals, rows = [], []
    for edge, samples in sorted(samples_by_edge.items()):
        residual, left, right = _blocks(samples, edge, transforms, dimensions)
        jacobian = np.zeros((len(samples), width * len(free)))
        for robot, block in zip(edge, (left, right)):
            if robot != reference:
                jacobian[:, columns[robot]] = block
        residuals.append(residual)
        rows.append(jacobian)
    return np.concatenate(residuals), np.vstack(rows)


def _centers(samples_by_edge, reference):
    points = {}
    for (i, j), samples in samples_by_edge.items():
        points.setdefault(i, []).append(samples[:, 1:4])
        points.setdefault(j, []).append(samples[:, 4:7])
    result = {robot: np.concatenate(blocks).mean(axis=0) for robot, blocks in points.items()}
    result[reference] = np.zeros(3)
    return result


def _center_samples(samples_by_edge, centers):
    centered = {}
    for (i, j), samples in samples_by_edge.items():
        shifted = np.array(samples, dtype=float, copy=True)
        shifted[:, 1:4] -= centers[i]
        shifted[:, 4:7] -= centers[j]
        centered[i, j] = shifted
    return centered


def _refine(samples_by_edge, centers, seeds, reference, dimensions):
    free = [robot for robot in sorted(centers) if robot != reference]
    active = [*range(dimensions), 3]

    def unpack(params):
        transforms = {reference: IDENTITY.copy()}
        for robot, block in zip(free, params.reshape(len(free), len(active))):
            transform = np.zeros(4)
            transform[active] = block
            transforms[robot] = transform
        return transforms

    def evaluate(params):
        return range_residual_jacobian(samples_by_edge, unpack(params), reference, dimensions)

    candidates = []
    for seed in seeds:
        start = []
        for robot in free:
            transform = seed[robot].copy()
            transform[:3] += _rotate(centers[robot], transform[3])
            start.extend(transform[active])
        result = least_squares(
            lambda params: evaluate(params)[0], start,
            jac=lambda params: evaluate(params)[1], loss="huber", f_scale=HUBER_DELTA_M,
            x_scale="jac", max_nfev=200,
        )
        if not result.success:
            continue
        residuals, jacobian = evaluate(result.x)
        transforms = unpack(result.x)
        for robot in free:
            transform = transforms[robot]
            transform[3] = _wrap(transform[3])
            transform[:dimensions] -= _rotate(centers[robot], transform[3])[:dimensions]
        singular_values = np.linalg.svd(jacobian, compute_uv=False)
        singular_values = np.pad(singular_values, (0, jacobian.shape[1] - len(singular_values)))
        candidates.append(Candidate(
            transforms=transforms,
            robust_rmse_m=float(np.sqrt(2.0 * result.cost / len(residuals))),
            rmse_m=float(np.sqrt(np.mean(residuals**2))),
            singular_values=singular_values,
        ))
    unique = []
    for candidate in sorted(candidates, key=lambda fit: fit.robust_rmse_m):
        if all(_distinct(candidate.transforms, fit.transforms, centers, free, dimensions)
               for fit in unique):
            unique.append(candidate)
    return unique


def _distinct(left, right, centers, robots, dimensions):
    for robot in robots:
        a, b = left[robot], right[robot]
        if abs(_wrap(a[3] - b[3])) >= MIN_DISTINCT_YAW_RAD:
            return True
        a_center = a[:3] + _rotate(centers[robot], a[3])
        b_center = b[:3] + _rotate(centers[robot], b[3])
        if np.linalg.norm((a_center - b_center)[:dimensions]) >= MIN_DISTINCT_TRANSLATION_M:
            return True
    return False


def _translation_seeds(samples, yaw, dimensions):
    differences = samples[:, 1:4] - _rotate(samples[:, 4:7], yaw)
    mean = differences.mean(axis=0)
    rows = (differences - mean)[:, :dimensions]
    measured = samples[:, 7]
    rhs = 0.5 * (np.sum(rows**2, axis=1) - measured**2)
    offset = np.linalg.lstsq(rows, rhs, rcond=None)[0]
    yield np.r_[mean[:dimensions] + offset, np.zeros(3 - dimensions), yaw]
    if dimensions == 3:
        # A nearly planar track can give two opposite height solutions. Start both
        # even if the centered equation has rank three, since a thin vertical
        # direction can make its estimate sensitive to range error.
        horizontal = rows[:, :2]
        vertical = rows[:, 2]
        xy = np.linalg.lstsq(horizontal, rhs, rcond=None)[0]
        squared_height = measured**2 - np.sum((horizontal - xy)**2, axis=1) - vertical**2
        height = np.sqrt(max(1.0, np.median(squared_height)))
        for z in (-height, height):
            xy = np.linalg.lstsq(horizontal, rhs - vertical * z, rcond=None)[0]
            yield np.r_[mean + np.r_[xy, z], yaw]


def _pair_seeds(samples, dimensions):
    families = [[] for _ in range(1 if dimensions == 2 else 3)]
    for yaw in np.deg2rad(np.arange(-180, 180)):
        for family, transform in zip(families, _translation_seeds(samples, yaw, dimensions)):
            residual = (
                predict(samples, (0, 1), {0: IDENTITY, 1: transform}, dimensions) - samples[:, 7]
            )
            family.append((float(np.mean(residual**2)), transform))
    for family in families:
        minima = [entry for index, entry in enumerate(family)
                  if entry[0] <= min(family[index - 1][0], family[(index + 1) % len(family)][0])]
        for _, transform in sorted(minima, key=lambda entry: entry[0])[:8]:
            yield {0: IDENTITY, 1: transform}


def fit_pair(samples, dimensions):
    """Fit relative transform b→a. The candidates use keys 0 for a and 1 for b."""
    if dimensions not in (2, 3):
        raise ValueError("dimensions must be 2 or 3")
    if len(samples) < dimensions + 1:
        return []
    samples_by_edge = {(0, 1): samples}
    centers = _centers(samples_by_edge, 0)
    return _refine(
        _center_samples(samples_by_edge, centers), centers,
        _pair_seeds(samples, dimensions), 0, dimensions,
    )


def _compose(first, second):
    return np.r_[first[:3] + _rotate(second[:3], first[3]), _wrap(first[3] + second[3])]


def _inverse(transform):
    return np.r_[-_rotate(transform[:3], -transform[3]), _wrap(-transform[3])]


def _spanning_trees(edges, robots, reference):
    for tree in combinations(edges, len(robots) - 1):
        order = []
        seen = {reference}
        remaining = list(tree)
        while remaining:
            link = next((edge for edge in remaining if len(seen.intersection(edge)) == 1), None)
            if link is None:
                break
            remaining.remove(link)
            parent, child = link if link[0] in seen else link[::-1]
            order.append((link, parent, child))
            seen.add(child)
        if seen == robots:
            yield order


def _graph_seeds(samples_by_edge, pair_fits, centers, reference, dimensions):
    robots = set(centers)
    edges = sorted(edge for edge in samples_by_edge if pair_fits.get(edge))
    free = sorted(robots - {reference})
    starts = []
    for order in _spanning_trees(edges, robots, reference):
        branches = [pair_fits[edge][:4] for edge, _, _ in order]
        for chosen in product(*branches):
            transforms = {reference: IDENTITY.copy()}
            for (edge, parent, child), candidate in zip(order, chosen):
                step = candidate.transforms[1]
                if parent != edge[0]:
                    step = _inverse(step)
                transforms[child] = _compose(transforms[parent], step)
            if all(_distinct(transforms, other, centers, free, dimensions) for other in starts):
                starts.append(transforms)
    return starts


def fit_graph(samples_by_edge, pair_fits, reference=2, dimensions=3):
    """Refine UWB ranges from all edges, seeded by ranked pair fits on each tree."""
    if dimensions not in (2, 3):
        raise ValueError("dimensions must be 2 or 3")
    if not samples_by_edge:
        return []
    centers = _centers(samples_by_edge, reference)
    seeds = _graph_seeds(samples_by_edge, pair_fits, centers, reference, dimensions)
    return _refine(
        _center_samples(samples_by_edge, centers), centers, seeds, reference, dimensions,
    )
