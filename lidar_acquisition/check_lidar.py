"""Measure the real lidar and compare it with the published Mid-360S figures.

    python check_lidar.py --lidar 192.168.1.196 --host 192.168.1.50 [--seconds 10]
Keep the lidar still, indoors, with a flat wall, floor or ceiling in view.
Stop the viewer first: both use the same network ports.
"""
import argparse
import time

import numpy as np

import livox_mid360 as livox


def largest_plane(xyz, rng, tolerance=0.05, tries=300):
    """RANSAC plane, refined by least squares. Return (normal, offset, inlier mask)."""
    sample = xyz[rng.choice(len(xyz), min(len(xyz), 5000), replace=False)]
    best, normal, offset = 0, None, 0.0
    for _ in range(tries):
        a, b, c = sample[rng.choice(len(sample), 3, replace=False)]
        n = np.cross(b - a, c - a)
        size = np.linalg.norm(n)
        if size < 1e-3:
            continue
        n /= size
        count = np.count_nonzero(np.abs(sample @ n - a @ n) < tolerance)
        if count > best:
            best, normal, offset = count, n, a @ n
    for _ in range(5):
        near = np.abs(xyz @ normal - offset) < tolerance
        centre = xyz[near].mean(axis=0)
        normal = np.linalg.svd(np.cov((xyz[near] - centre).T))[2][2]
        offset = centre @ normal
    return normal, offset, np.abs(xyz @ normal - offset) < tolerance


def range_noise(xyz):
    """Median over small patches of the range spread around a local plane, in metres.

    Patches are 2 x 2 degree directions. In each, fit 1/r = a.u (exact for a plane)
    and take the residual along the beam. Rough or cluttered patches raise the
    spread, so only the largest flat surface should be passed in.
    """
    r = np.linalg.norm(xyz, axis=1)
    u = xyz / r[:, None]
    az = np.floor(np.degrees(np.arctan2(xyz[:, 1], xyz[:, 0])) / 2).astype(int)
    el = np.floor(np.degrees(np.arcsin(u[:, 2])) / 2).astype(int)
    order = np.lexsort((el, az))
    cuts = np.flatnonzero(np.diff(az[order]) | np.diff(el[order])) + 1
    spreads, ranges = [], []
    for patch in np.split(order, cuts):
        if len(patch) < 50:
            continue
        a, *_ = np.linalg.lstsq(u[patch], 1 / r[patch], rcond=None)
        residual = r[patch] - 1 / (u[patch] @ a)
        spreads.append(np.sqrt(residual @ residual / (len(patch) - 3)))
        ranges.append(r[patch].mean())
    return np.array(spreads), np.array(ranges)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--lidar", required=True)
    p.add_argument("--host", required=True)
    p.add_argument("--seconds", type=int, default=10)
    args = p.parse_args()

    lidar = livox.Lidar(args.lidar, args.host)
    before, changes = lidar.start()
    state = livox.WORK_STATES.get(before[livox.KEY_WORK_STATE][0], "?")
    print(f"Serial {lidar.serial}, state before start: {state}")
    print("Settings before:", {f"0x{k:04X}": v.hex() for k, v in before.items() if k != livox.KEY_SERIAL})
    print("Settings changed:", {f"0x{k:04X}": v.hex() for k, v in changes.items()})
    clouds, seq, deadline = [], 0, time.monotonic() + args.seconds + 25   # allow motor start
    while len(clouds) < args.seconds and time.monotonic() < deadline:
        cloud = lidar.wait_cloud(seq)
        if cloud:
            seq = cloud.seq
            clouds.append(cloud)
        elif lidar.state == "error":
            break
    print(f"State: {lidar.state}, faults: {lidar.faults or None}")
    lidar.stop()
    if len(clouds) < 3:
        raise SystemExit("Not enough data received from the lidar.")

    print("cloud  sampled  points  lost  corrupt")
    for c in clouds:
        print(f"{c.seq:5} {c.sampled:8} {len(c.xyz):7} {c.lost_packets:5} {c.corrupt:8}")
    rate = np.mean([c.sampled for c in clouds[1:]])
    xyz = np.concatenate([c.xyz for c in clouds]).astype(float)
    tag = np.concatenate([c.tag for c in clouds])
    r = np.linalg.norm(xyz, axis=1)
    el = np.degrees(np.arcsin(xyz[:, 2] / r))
    az = np.degrees(np.arctan2(xyz[:, 1], xyz[:, 0]))
    print(f"Samples per second   {rate:10.0f}    published 200,000")
    print(f"Elevation 0.1-99.9 % {np.percentile(el, .1):6.1f} to {np.percentile(el, 99.9):.1f} deg   published -7 to 52")
    print(f"Azimuth sectors seen {len(np.unique(np.floor(az / 5) % 72))}/72 (5 deg each)   published 360 deg")
    print(f"Range min/median/max {r.min():.2f} / {np.median(r):.2f} / {r.max():.2f} m   published 0.1 to 100")
    print(f"Points with lower-confidence tag {100 * np.mean((tag & 0x3F) > 0):.2f} %")

    rng = np.random.default_rng(0)
    good = xyz[(tag & 0x3F) == 0]
    normal, offset, near = largest_plane(good, rng)
    spreads, ranges = range_noise(good[near])
    print(f"Largest plane: {near.sum()} points, {abs(offset):.3f} m from the lidar, "
          f"tilt to z axis {np.degrees(np.arccos(min(1, abs(normal[2])))):.1f} deg")
    if len(spreads):
        print(f"Range noise (1 sigma) median {1000 * np.median(spreads):.1f} mm over {len(spreads)} patches "
              f"at {ranges.min():.1f}-{ranges.max():.1f} m   published <= 20 mm at 10 m, <= 40 mm at 0.2 m")


if __name__ == "__main__":
    main()
