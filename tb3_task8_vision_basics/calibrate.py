"""Calibrate from saved chessboard images and write camera.yaml."""
import argparse
import glob
import os
import cv2
import numpy as np


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--folder', default='~/calib_images')
    ap.add_argument('--cols', type=int, default=9, help='inner corners across')
    ap.add_argument('--rows', type=int, default=6, help='inner corners down')
    ap.add_argument('--square', type=float, default=0.04, help='square size in metres')
    ap.add_argument('--out', default='camera.yaml')
    a = ap.parse_args()

    grid = np.zeros((a.cols * a.rows, 3), np.float32)
    grid[:, :2] = np.mgrid[0:a.cols, 0:a.rows].T.reshape(-1, 2) * a.square
    obj, img, size = [], [], None
    stop = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)

    for path in sorted(glob.glob(os.path.join(os.path.expanduser(a.folder), '*.png'))):
        gray = cv2.imread(path, cv2.IMREAD_GRAYSCALE)
        size = gray.shape[::-1]
        ok, corners = cv2.findChessboardCorners(gray, (a.cols, a.rows))
        print('OK  ' if ok else 'SKIP', path)
        if ok:
            obj.append(grid)
            img.append(cv2.cornerSubPix(gray, corners, (5, 5), (-1, -1), stop))

    if len(img) < 10:
        raise SystemExit(f'Only {len(img)} usable images; take at least 10 (20 is better).')
    rms, K, dist, _, _ = cv2.calibrateCamera(obj, img, size, None, None)
    fs = cv2.FileStorage(a.out, cv2.FILE_STORAGE_WRITE)
    fs.write('camera_matrix', K)
    fs.write('dist_coeffs', dist)
    fs.release()
    print(f'RMS reprojection error: {rms:.3f} px\nK =\n{K}\ndist = {dist.ravel()}\nSaved {a.out}')
