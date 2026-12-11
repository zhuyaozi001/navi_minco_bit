"""Independent clearance candidate for offline comparisons, not a navigation input.

Ground anchors must come from independently verified ground observations. Unknown
body voxels and missing ground evidence preserve the caller's existing decision.
All heights and the resolution use the same map frame and metres.
"""

from math import floor, hypot, isfinite
from statistics import median


def classify(column, anchors, original, *, resolution, vehicle_height, margin,
             anchor_radius, ground_tolerance, ground_band, min_anchors=3):
    """Return (decision, reason); column is (z-centre, occupied/free/unknown).

    Anchors are (x, y, ground_z), measured relative to the candidate column.
    Only tightly agreeing nearby anchors support an estimated ground. Every voxel
    intersecting the body band must be present and known free before clearing an
    existing obstacle; occupied evidence always takes precedence.
    """
    if not all(isfinite(v) and v > 0 for v in
               (resolution, vehicle_height, anchor_radius, ground_tolerance)):
        raise ValueError("resolution, height, radius and tolerance must be positive")
    if not isfinite(margin) or margin < 0 or not isfinite(ground_band) or ground_band < 0:
        raise ValueError("margin and ground band must be nonnegative")
    near = [z for x, y, z in anchors if all(map(isfinite, (x, y, z)))
            and hypot(x, y) <= anchor_radius]
    if len(near) < min_anchors:
        return original, "insufficient_ground"
    ground = median(near)
    if max(abs(z - ground) for z in near) > ground_tolerance:
        return original, "inconsistent_ground"

    # Quantise to a shared origin: bin i spans [i*resolution, (i+1)*resolution).
    states = {}
    for z, state in column:
        if not isfinite(z) or state not in ("occupied", "free", "unknown"):
            raise ValueError("invalid voxel")
        idx = floor(z / resolution)
        if idx in states and states[idx] != state:
            raise ValueError("conflicting voxel states")
        states[idx] = state
    low = ground + ground_band
    high = ground + vehicle_height + margin
    if low >= high:
        raise ValueError("ground band must be below vehicle clearance")
    bins = range(floor(low / resolution), floor((high - 1e-12) / resolution) + 1)
    observed = [states.get(i, "unknown") for i in bins]
    if "occupied" in observed:
        return "occupied", "body_occupied"
    if "unknown" in observed:
        return original, "body_unobserved"
    return "free", "body_clear"
