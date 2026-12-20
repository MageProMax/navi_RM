"""Conservative ground-plane estimation for leveled navigation point clouds."""
import math
import numpy as np


def estimate_ground(points, radius=4., max_slope_deg=12., max_offset=.08,
                    threshold=.035, minimum_points=30):
    """Return z=a*x+b*y+c, or None without spatially supported near-ground data.

    Candidates come from the lowest return in each XY cell near the robot.
    A plane must intersect the expected floor near the robot; walls, ceilings,
    and elevated obstacle tops cannot establish an arbitrary new floor.
    """
    valid = (np.isfinite(points).all(axis=1) &
             (np.hypot(points[:, 0], points[:, 1]) <= radius) &
             (np.abs(points[:, 2]) <= .30))
    seeds = points[valid]
    if len(seeds) < minimum_points:
        return None
    cells = np.floor(seeds[:, :2]/.15).astype(np.int64)
    order = np.argsort(seeds[:, 2], kind='stable')
    _, indices = np.unique(cells[order], axis=0, return_index=True)
    seeds = seeds[order[indices]]
    if len(seeds) < minimum_points:
        return None
    if len(seeds) > 2000:
        seeds = seeds[np.linspace(0, len(seeds)-1, 2000).astype(int)]
    xy1 = np.column_stack((seeds[:, :2], np.ones(len(seeds))))
    slope_limit = math.tan(math.radians(max_slope_deg))
    rng = np.random.default_rng(0)
    best = None
    best_count = 0
    for _ in range(80):
        sample = rng.choice(len(seeds), 3, replace=False)
        try:
            plane = np.linalg.solve(xy1[sample], seeds[sample, 2])
        except np.linalg.LinAlgError:
            continue
        if np.hypot(*plane[:2]) > slope_limit or abs(plane[2]) > max_offset:
            continue
        inliers = np.abs(seeds[:, 2]-xy1@plane) <= threshold
        count = np.count_nonzero(inliers)
        if count > best_count:
            best, best_count = inliers, count
    if best is None or best_count < max(minimum_points, .35*len(seeds)):
        return None
    for _ in range(2):
        plane = np.linalg.lstsq(xy1[best], seeds[best, 2], rcond=None)[0]
        best = np.abs(seeds[:, 2]-xy1@plane) <= threshold
        if np.count_nonzero(best) < max(minimum_points, .35*len(seeds)):
            return None
    support = seeds[best]
    # A one-sided lidar may see the first floor returns several metres away.
    # Validate the fitted floor's intercept and spatial support, rather than
    # requiring returns inside a blind near-field disk.
    design = np.column_stack((support[:, :2], np.ones(len(support))))
    residual = support[:, 2]-design@plane
    variance = float(residual@residual)/max(1, len(support)-3)
    intercept_error = math.sqrt(max(0.,variance*np.linalg.pinv(design.T@design)[2,2]))
    if (np.hypot(*plane[:2]) > slope_limit or abs(plane[2]) > max_offset or
            intercept_error > threshold/2 or
            np.linalg.eigvalsh(np.cov(support[:, :2], rowvar=False))[0] < .02):
        return None
    return plane


def relative_height(points, plane):
    """Preserve XY ray endpoints and express height above the fitted floor."""
    corrected = points.copy()
    corrected[:, 2] -= points[:, :2]@plane[:2]+plane[2]
    return corrected


def floor_return_bias(points, height, origin):
    """Estimate measured height bias along rays from the lidar on a fixed flat floor.

    Fit a through-origin slope only where radial cells trace the floor outwards
    from near the sensor. Limit the correction to the last supported distance.
    """
    sectors, rings, ring_width = 24, 20, .5
    xy = points[:, :2] - origin[:2]
    radius = np.hypot(xy[:, 0], xy[:, 1])
    azimuth = np.arctan2(xy[:, 1], xy[:, 0])
    sector = np.floor((azimuth + np.pi) * (sectors / (2*np.pi))).astype(int) % sectors
    usable = ((radius >= ring_width) & (radius < rings * ring_width) &
              (np.abs(height) <= .014 + .028 * radius))
    indices = np.flatnonzero(usable)
    ring = (radius[indices] / ring_width).astype(int)
    # Overlapping directions also cover the edges of the downward lidar FOV.
    keys = np.concatenate([((sector[indices] + shift) % sectors) * rings + ring
                           for shift in (-1, 0, 1)])
    indices = np.tile(indices, 3)
    cell_height = np.full((sectors, rings), np.nan)
    cell_radius = np.full_like(cell_height, np.nan)
    if indices.size:
        order = np.lexsort((height[indices], keys))
        indices, keys = indices[order], keys[order]
        start = np.flatnonzero(np.r_[True, np.diff(keys) != 0])
        end = np.r_[start[1:], len(keys)]
        enough = end - start >= 3
        middle = ((start[enough] + end[enough]) // 2)
        sample = indices[middle]
        cell_height.flat[keys[middle]] = height[sample]
        cell_radius.flat[keys[middle]] = radius[sample]

    sum_rh = np.zeros(sectors)
    sum_rr = np.zeros(sectors)
    first = np.zeros(sectors)
    last = np.zeros(sectors)
    count = np.zeros(sectors, dtype=int)
    slope = np.zeros(sectors)
    for band in range(1, rings):
        z, r = cell_height[:, band], cell_radius[:, band]
        anchor = (count == 0) & (r <= 1.6) & (np.abs(z) <= .024)
        follows = ((count > 0) & (r - last < 1.45) &
                   (np.abs(z - r*slope) <= .015) & (np.abs(z) <= .028*r))
        use = anchor | follows
        first[anchor] = r[anchor]
        last[use] = r[use]
        count[use] += 1
        sum_rh[use] += r[use] * z[use]
        sum_rr[use] += r[use]**2
        slope[use] = sum_rh[use] / sum_rr[use]
    slope[(count < 3) | (last - first < 1.)] = 0.
    # Beyond the observed patch, an isolated object cannot establish the
    # height of the floor beneath it. Use the nominal datum for that return.
    limit = last[sector]
    ray_slope = slope[sector]
    supported = radius <= limit + .75
    offset = np.zeros_like(radius)

    # A rocking chassis can leave a small intercept as well as a tilt in
    # leveled returns. A through-origin fit alone then misses the floor.
    # Anchor an independent plane near the lidar, and apply it only in
    # directions where this scan actually traces that surface over distance.
    near = (radius >= .5) & (radius <= 4.) & (np.abs(height) <= .25)
    plane = estimate_ground(np.column_stack((xy[near], height[near])), radius=4.,
                            max_slope_deg=4., max_offset=.024, threshold=.012)
    if plane is None:
        return ray_slope, limit, supported, offset
    predicted = xy[:, 0]*plane[0] + xy[:, 1]*plane[1] + plane[2]
    # The spatial fit uses the lowest sample per cell to reject obstacle
    # tops. Center its height on the measured floor returns before slicing.
    residual = height - predicted
    inliers = near & (np.abs(residual) < .020)
    if np.any(inliers):
        shift = np.median(residual[inliers])
        plane[2] += shift
        predicted += shift
    if abs(plane[2]) > .024:
        return ray_slope, limit, supported, offset
    on_plane = (radius >= .5) & (radius < rings*ring_width) & (np.abs(height-predicted) <= .012)
    anchors = on_plane & (radius <= 1.6) & (np.abs(height) <= .035)
    if np.count_nonzero(anchors) < 12:
        return ray_slope, limit, supported, offset
    cells = sector[on_plane]*rings + (radius[on_plane]/ring_width).astype(int)
    hits = np.bincount(cells, minlength=sectors*rings).reshape(sectors, rings)
    # Use non-overlapping sectors here so an adjacent wall or floor patch
    # cannot validate a direction occluded from the side-mounted lidar.
    coverage = hits >= 3
    verified = np.zeros_like(coverage)
    for direction, row in enumerate(coverage):
        bands = np.flatnonzero(row)
        if not len(bands) or bands[0] > 4:
            continue
        breaks = np.flatnonzero(np.diff(bands) > 1)
        run = bands[:breaks[0]+1] if breaks.size else bands
        if len(run) >= 3:
            verified[direction, run] = True
    ring_index = np.minimum((radius/ring_width).astype(int), rings-1)
    # Retain the nominal chart where its floor already agrees within the
    # near-anchor tolerance. Small fluctuations there are mostly range noise.
    original = np.where(supported, ray_slope*np.minimum(radius, limit), 0.)
    use = ((radius < rings*ring_width) & verified[sector, ring_index] &
           (np.abs(predicted-original) > .024))
    ray_slope[use] = (predicted[use]-plane[2])/radius[use]
    limit[use] = radius[use]
    supported[use] = True
    offset[use] = plane[2]
    return ray_slope, limit, supported, offset
