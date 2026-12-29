"""Create Gazebo models of an ArUco marker and a chessboard (no textures needed)."""
import os
import cv2
import numpy as np


def box(name, x, y, z, sx, sy, sz, v):
    c = f'{v} {v} {v} 1'
    return (f'<visual name="{name}"><pose>{x} {y} {z} 0 0 0</pose>'
            f'<geometry><box><size>{sx} {sy} {sz}</size></box></geometry>'
            f'<material><ambient>{c}</ambient><diffuse>{c}</diffuse></material></visual>\n')


def write_model(filename, name, black, cell):
    """black is a 2D bool array; the board faces the -x direction."""
    rows, cols = black.shape
    body = box('back', 0, 0, 0, 0.01, (cols + 2) * cell, (rows + 2) * cell, 1)
    for r in range(rows):
        for c in range(cols):
            if black[r, c]:
                y = (cols / 2 - c - 0.5) * cell
                z = (rows / 2 - r - 0.5) * cell
                body += box(f'c{r}_{c}', -0.006, y, z, 0.002, cell, cell, 0)
    with open(filename, 'w') as f:
        f.write(f'<?xml version="1.0"?>\n<sdf version="1.6"><model name="{name}">'
                f'<static>true</static><link name="link">\n{body}</link></model></sdf>\n')


def main():
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    draw = getattr(cv2.aruco, 'generateImageMarker', None) or cv2.aruco.drawMarker
    marker = draw(d, 0, 6)  # marker ID 0, one pixel per cell
    out = os.getcwd()
    write_model(os.path.join(out, 'aruco_0.sdf'), 'aruco_0', marker < 128, 0.2 / 6)
    board = np.indices((7, 10)).sum(axis=0) % 2 == 0  # 9x6 inner corners
    write_model(os.path.join(out, 'chessboard.sdf'), 'chessboard', board, 0.04)
    print('Wrote aruco_0.sdf and chessboard.sdf in', out)
