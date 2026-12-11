"""Sensor evidence required before a newly started planner may return a path."""

import math


def project_scan(ranges, angle_min, angle_increment, range_min, range_max, transform):
    """Project valid marking endpoints into map, retaining empty-water scans.

    Transform is (x, y, z, qx, qy, qz, qw). Match the costmap's 8 m marking
    range and 0..2 m obstacle height filter. Quantize only duplicate returns.
    """
    if not ranges or not math.isfinite(angle_increment) or angle_increment <= 0:
        return False, []
    if (not all(math.isfinite(v) for v in (angle_min, range_min, range_max, *transform))
            or not 0 <= range_min < range_max):
        return False, []
    tx, ty, tz, qx, qy, qz, qw = transform
    hits = {}
    valid = False
    for index, distance in enumerate(ranges):
        if distance == math.inf:
            valid = True
            continue
        if not math.isfinite(distance) or not range_min <= distance <= range_max:
            continue
        valid = True
        if not 0.1 <= distance <= 8.0:
            continue
        angle = angle_min + index * angle_increment
        x, y = distance * math.cos(angle), distance * math.sin(angle)
        # Quaternion rotation of a planar laser endpoint, including hull tilt.
        px = tx + (1 - 2 * (qy * qy + qz * qz)) * x + 2 * (qx * qy - qw * qz) * y
        py = ty + 2 * (qx * qy + qw * qz) * x + (1 - 2 * (qx * qx + qz * qz)) * y
        pz = tz + 2 * (qx * qz - qw * qy) * x + 2 * (qy * qz + qw * qx) * y
        if 0 <= pz <= 2 and distance > 0.35:
            hits[round(px / 0.05), round(py / 0.05)] = (px, py)
    return valid, list(hits.values())


def map_contains_hits(data, width, height, resolution, origin, hits):
    """Require lethal/inscribed evidence near every fresh marking endpoint.

    One cell of tolerance covers cell boundaries and motion during one scan;
    inflated traversable costs and unknown cells never count as observations.
    """
    if (not all(math.isfinite(v) for v in (resolution, *origin))
            or resolution <= 0 or width <= 0 or height <= 0 or len(data) != width * height):
        return False
    for x, y in hits:
        mx = math.floor((x - origin[0]) / resolution)
        my = math.floor((y - origin[1]) / resolution)
        observed = any(
            data[yy * width + xx] in (253, 254)
            for yy in range(max(0, my - 1), min(height, my + 2))
            for xx in range(max(0, mx - 1), min(width, mx + 2))
        )
        if not observed:
            return False
    return True


def evidence_is_fresh(start_ns, scan_ns, map_ns, now_ns, received_age,
                      scan_count, map_count, max_age=1.0):
    """Reject pre-start, stale, future, or single-frame evidence."""
    return (
        scan_count >= 2 and map_count >= 2
        and start_ns < scan_ns <= map_ns <= now_ns
        and 0 <= now_ns - scan_ns <= max_age * 1e9
        and 0 <= received_age <= max_age
    )


def scan_for_map(scans, map_ns):
    """Pair a slower costmap with the newest scan preceding that publication."""
    return next((scan for scan in reversed(scans) if scan[0] <= map_ns), None)


def path_clears_hits(poses, hits, half_length=0.30, half_width=0.17):
    """Check the complete padded hull sweep against current scan endpoints."""
    if len(poses) < 2 or not all(math.isfinite(v) for p in poses for v in p):
        return False
    buckets = {}
    for x, y in hits:
        buckets.setdefault((math.floor(x / 0.5), math.floor(y / 0.5)), []).append((x, y))
    for first, last in zip(poses, poses[1:]):
        distance = math.hypot(last[0] - first[0], last[1] - first[1])
        turn = math.atan2(math.sin(last[2] - first[2]), math.cos(last[2] - first[2]))
        count = max(1, math.ceil(distance / 0.05), math.ceil(abs(turn) / 0.05))
        for index in range(count + 1):
            fraction = index / count
            x = first[0] + fraction * (last[0] - first[0])
            y = first[1] + fraction * (last[1] - first[1])
            yaw = first[2] + fraction * turn
            cosine, sine = math.cos(yaw), math.sin(yaw)
            bx, by = math.floor(x / 0.5), math.floor(y / 0.5)
            for xx in range(bx - 1, bx + 2):
                for yy in range(by - 1, by + 2):
                    for px, py in buckets.get((xx, yy), ()):
                        dx, dy = px - x, py - y
                        if (abs(cosine * dx + sine * dy) <= half_length
                                and abs(-sine * dx + cosine * dy) <= half_width):
                            return False
    return True
