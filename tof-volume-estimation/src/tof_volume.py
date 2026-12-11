#!/usr/bin/env python3
"""Experimental plane-referenced volume estimation for Arducam ToF (SDK 0.1.21)."""
from __future__ import annotations

import argparse
import json
import time
from pathlib import Path

import cv2
import numpy as np
import open3d as o3d
import ArducamDepthCamera as ac


def check_code(code, operation):
    if code != ac.TofErrorCode.ArducamSuccess:
        raise RuntimeError(f"{operation} failed: SDK returned {code!r}")


def get_intrinsics(camera, width, height, config_path):
    if config_path:
        cfg = json.loads(Path(config_path).read_text())
        values = [float(cfg[k]) for k in ("fx", "fy", "cx", "cy")]
    else:
        values = [float(camera.getControl(getattr(ac.Control, k)))
                  for k in ("INTRINSIC_FX", "INTRINSIC_FY",
                            "INTRINSIC_CX", "INTRINSIC_CY")]
    fx, fy, cx, cy = values
    if not np.all(np.isfinite(values)) or fx <= 0 or fy <= 0:
        raise RuntimeError("Invalid intrinsics; provide calibrated fx, fy, cx, cy via --intrinsics.")
    if not (-width <= cx <= 2 * width and -height <= cy <= 2 * height):
        raise RuntimeError("Principal point is outside plausible image bounds; check calibration.")
    return fx, fy, cx, cy


def capture_depth(camera, min_confidence, timeout_ms=2000):
    while True:
        frame = camera.requestFrame(timeout_ms)
        if frame is None:
            raise TimeoutError("Timed out waiting for a ToF frame.")
        try:
            if not isinstance(frame, ac.DepthData):
                continue
            depth = np.asarray(frame.depth_data, dtype=np.float32).copy()
            confidence = np.asarray(frame.confidence_data, dtype=np.float32).copy()
            valid = np.isfinite(depth) & (depth > 0) & np.isfinite(confidence)
            valid &= confidence >= min_confidence
            depth[~valid] = np.nan
            return depth, confidence
        finally:
            camera.releaseFrame(frame)


def depth_to_xyz(depth_mm, intrinsics):
    fx, fy, cx, cy = intrinsics
    h, w = depth_mm.shape
    u, v = np.meshgrid(np.arange(w), np.arange(h))
    z = depth_mm / 1000.0
    xyz = np.stack(((u - cx) * z / fx, (v - cy) * z / fy, z), axis=-1)
    xyz[~np.isfinite(z)] = np.nan
    return xyz


def cloud_from_depth(depth, intrinsics):
    xyz = depth_to_xyz(depth, intrinsics)
    valid = np.isfinite(xyz).all(axis=2)
    cloud = o3d.geometry.PointCloud()
    cloud.points = o3d.utility.Vector3dVector(xyz[valid])
    return cloud


def fit_reference_plane(cloud, threshold_m):
    if len(cloud.points) < 100:
        raise RuntimeError("Too few valid background points to fit a plane.")
    model, inliers = cloud.segment_plane(distance_threshold=threshold_m,
                                         ransac_n=3, num_iterations=1500)
    if len(inliers) < 100:
        raise RuntimeError("RANSAC could not find a sufficiently large reference plane.")
    plane = np.asarray(model, dtype=np.float64)
    centroid = np.asarray(cloud.points)[inliers].mean(axis=0)
    if np.dot(plane[:3], centroid) > 0:
        plane *= -1
    plane[:3] /= np.linalg.norm(plane[:3])
    return plane


def pixel_areas_on_plane(shape, intrinsics, plane):
    h, w = shape
    fx, fy, cx, cy = intrinsics
    yy, xx = np.meshgrid(np.arange(h + 1) - 0.5,
                         np.arange(w + 1) - 0.5, indexing="ij")
    rays = np.stack(((xx - cx) / fx, (yy - cy) / fy,
                     np.ones_like(xx)), axis=-1)
    denom = np.einsum("...i,i->...", rays, plane[:3])
    t = np.full(denom.shape, np.nan, dtype=np.float64)
    good = np.abs(denom) > 1e-9
    t[good] = -plane[3] / denom[good]
    corners = rays * t[..., None]
    a, b = corners[:-1, :-1], corners[:-1, 1:]
    c, d = corners[1:, 1:], corners[1:, :-1]
    area = (0.5 * np.linalg.norm(np.cross(b-a, c-a), axis=-1)
            + 0.5 * np.linalg.norm(np.cross(c-a, d-a), axis=-1))
    return area * 1e6  # mm^2


def estimate_volume(depth, intrinsics, plane, min_mm, max_mm, polarity, roi):
    xyz = depth_to_xyz(depth, intrinsics)
    height_mm = (np.einsum("...i,i->...", xyz, plane[:3]) + plane[3]) * 1000
    valid = np.isfinite(depth) & np.isfinite(height_mm)
    if polarity == "hole":
        valid &= height_mm <= -min_mm
    elif polarity == "object":
        valid &= height_mm >= min_mm
    else:
        valid &= np.abs(height_mm) >= min_mm
    valid &= np.abs(height_mm) <= max_mm
    if roi:
        x1, y1, x2, y2 = roi
        region = np.zeros(valid.shape, dtype=bool)
        region[max(0, y1):min(valid.shape[0], y2),
               max(0, x1):min(valid.shape[1], x2)] = True
        valid &= region
    area = pixel_areas_on_plane(depth.shape, intrinsics, plane)
    volume_mm3 = np.sum(np.where(valid, np.abs(height_mm) * area, 0.0))
    return float(volume_mm3 / 1e6), height_mm, valid


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--connection", choices=("CSI", "USB"), default="CSI")
    parser.add_argument("--index", type=int, default=0)
    parser.add_argument("--confidence", type=float, default=30)
    parser.add_argument("--plane-threshold-mm", type=float, default=6)
    parser.add_argument("--min-height-mm", type=float, default=5)
    parser.add_argument("--max-height-mm", type=float, default=250)
    parser.add_argument("--polarity", choices=("both", "object", "hole"), default="both")
    parser.add_argument("--intrinsics")
    parser.add_argument("--output", default="outputs")
    parser.add_argument("--roi", nargs=4, type=int, metavar=("X1", "Y1", "X2", "Y2"))
    args = parser.parse_args()

    camera = ac.ArducamCamera()
    opened = started = False
    out = Path(args.output)
    try:
        mode = ac.Connection.CSI if args.connection == "CSI" else ac.Connection.USB
        check_code(camera.open(mode, args.index), "Camera open")
        opened = True
        check_code(camera.start(ac.FrameType.DEPTH), "Camera start")
        started = True
        time.sleep(1)
        info = camera.getCameraInfo()
        intrinsics = get_intrinsics(camera, info.width, info.height, args.intrinsics)
        print(f"Camera: {info.width} x {info.height}")
        out.mkdir(parents=True, exist_ok=True)

        input("Clear the reference surface, keep the camera fixed, then press Enter...")
        background, bg_conf = capture_depth(camera, args.confidence)
        np.savez_compressed(out / "background.npz", depth_mm=background,
                            confidence=bg_conf, intrinsics=intrinsics)
        plane = fit_reference_plane(cloud_from_depth(background, intrinsics),
                                    args.plane_threshold_mm / 1000)
        print("Reference plane [a,b,c,d]:", plane.tolist())

        input("Place/aim at the object or pothole without moving the camera; press Enter...")
        scene, confidence = capture_depth(camera, args.confidence)
        np.savez_compressed(out / "scene.npz", depth_mm=scene,
                            confidence=confidence, intrinsics=intrinsics)
        litres, height, mask = estimate_volume(
            scene, intrinsics, plane, args.min_height_mm,
            args.max_height_mm, args.polarity, args.roi)
        print(f"Estimated {args.polarity} volume: {litres:.3f} L")
        print("Experimental result: compare with a known-volume reference before use.")

        cloud = cloud_from_depth(scene, intrinsics).voxel_down_sample(0.002)
        o3d.io.write_point_cloud(str(out / "scene_cloud.ply"), cloud)
        display = np.zeros(height.shape, dtype=np.float32)
        display[mask] = np.abs(height[mask])
        image = np.clip(display * 255 / max(args.max_height_mm, 1), 0, 255).astype(np.uint8)
        cv2.imwrite(str(out / "height_deviation.png"),
                    cv2.applyColorMap(image, cv2.COLORMAP_TURBO))
        cv2.imwrite(str(out / "measurement_mask.png"), mask.astype(np.uint8) * 255)
        result = {
            "volume_litres": litres, "polarity": args.polarity,
            "intrinsics_pixels": dict(zip(("fx", "fy", "cx", "cy"), intrinsics)),
            "plane": plane.tolist(),
            "thresholds_mm": {"minimum_height": args.min_height_mm,
                              "maximum_height": args.max_height_mm,
                              "plane_ransac": args.plane_threshold_mm},
            "confidence_threshold": args.confidence, "roi_xyxy": args.roi,
            "depth_unit": "millimetres (verify on hardware)"
        }
        (out / "result.json").write_text(json.dumps(result, indent=2))
        print(f"Diagnostics saved to {out.resolve()}")
    finally:
        if started:
            camera.stop()
        if opened:
            camera.close()


if __name__ == "__main__":
    main()
