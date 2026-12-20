#!/usr/bin/env python3
"""棋盘格相机标定: calib_images/*.png → 相机内参 + 可直接粘贴的 yaml。

用法:
  python3 tools/calibrate_camera.py [图像目录=calib_images] [--cols 9 --rows 6]

cols×rows 是棋盘格"内角点"数(OpenCV findChessboardCorners 的 patternSize,
即每行/每列的黑白交界交点数 = 方格数-1)。打印每张图检测/重投影误差,
末尾输出 pnp 段可直接粘贴的 camera_matrix / distort_coeffs 行。
"""

import argparse
import glob
import os

import cv2
import numpy as np


def try_detect(gray, size):
    flags = cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE
    ok, corners = cv2.findChessboardCorners(gray, size, flags)
    if not ok:
        return False, None
    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 50, 1e-3)
    corners = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), criteria)
    return True, corners


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dir", nargs="?", default="calib_images")
    parser.add_argument("--cols", type=int, default=9)
    parser.add_argument("--rows", type=int, default=6)
    parser.add_argument("--square-mm", type=float, default=20.0,
                        help="方格边长 mm(只影响外参尺度,不影响内参)")
    args = parser.parse_args()

    files = sorted(glob.glob(os.path.join(args.dir, "*.png")))
    if len(files) < 10:
        raise SystemExit(f"图片不足({len(files)} < 10),先跑 sf2_calib_capture")

    objp = np.zeros((args.cols * args.rows, 3), np.float32)
    objp[:, :2] = np.mgrid[0:args.cols, 0:args.rows].T.reshape(-1, 2)
    objp *= args.square_mm

    objpoints, imgpoints, used = [], [], []
    pattern = (args.cols, args.rows)
    for path in files:
        img = cv2.imread(path, cv2.IMREAD_COLOR)
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        ok, corners = try_detect(gray, pattern)
        if not ok and args.cols != args.rows:
            ok, corners = try_detect(gray, (args.rows, args.cols))
        if ok:
            objpoints.append(objp)
            imgpoints.append(corners)
            used.append(path)
        print(f"{'OK ' if ok else '-- '} {os.path.basename(path)}")

    if len(used) < 10:
        raise SystemExit(f"检出棋盘格的图不足({len(used)} < 10);"
                         "检查光照/棋盘平整度/角度,或换 --cols/--rows")

    shape = gray.shape[::-1]
    rms, K, dist, rvecs, tvecs = cv2.calibrateCamera(
        objpoints, imgpoints, shape, None, None,
        flags=cv2.CALIB_FIX_K3)
    dist = dist.flatten()[:5]

    per_img = []
    for i in range(len(objpoints)):
        proj, _ = cv2.projectPoints(objpoints[i], rvecs[i], tvecs[i], K, dist)
        per_img.append(cv2.norm(imgpoints[i].reshape(-1, 2),
                                proj.reshape(-1, 2), cv2.NORM_L2) /
                       len(proj))
    print(f"\n有效图像: {len(used)}/{len(files)}  总体 RMS: {rms:.3f}px  "
          f"单图重投影误差: mean={np.mean(per_img):.2f}px max={np.max(per_img):.2f}px")
    print("单图误差>0.5px 的图(可删除后重跑):")
    for p, e in zip(used, per_img):
        if e > 0.5:
            print(f"  {os.path.basename(p)}: {e:.2f}px")

    print("\n===== 粘贴到配置 pnp 段 =====")
    print("  camera_matrix: [{:.5f}, 0.0, {:.5f}, 0.0, {:.5f}, {:.5f}, 0.0, 0.0, 1.0]".format(
        K[0, 0], K[0, 2], K[1, 1], K[1, 2]))
    print("  distort_coeffs: [{:.6f}, {:.6f}, {:.6f}, {:.6f}, {:.6f}]".format(*dist))
    print("\n(标定完建议 model_scale 先回 1.0,再卷尺复测 2m/3.2m/4.5m 三点)")


if __name__ == "__main__":
    main()
