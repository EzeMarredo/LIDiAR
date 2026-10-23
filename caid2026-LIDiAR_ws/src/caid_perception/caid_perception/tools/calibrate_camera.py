"""
Calibración intrínseca (método de Zhang) desde el stream de la ESP32-CAM.

No necesita ROS ni el nodo de cámara: lee el MJPEG directo con OpenCV.
Escribe un YAML en el formato de camera_info_manager, que el nodo de cámara
puede cargar para publicar /camera/camera_info.

Uso:
    ros2 run caid_perception calibrate_camera --source http://<ip_cam>:81/stream \
        --cols 9 --rows 6 --square 0.025 --out esp32cam.yaml

    --cols / --rows: ESQUINAS INTERIORES del tablero (un tablero de 10x7 cuadros
                     tiene 9x6 esquinas interiores)
    --square:        lado del cuadro en metros, medido con calibre en la impresión

Teclas: c = capturar vista (solo si se ve el tablero), k = calibrar, q = salir.
Capturar 15-25 vistas: cerca y lejos, inclinado en los dos ejes, y con el
tablero en las esquinas de la imagen (ahí es donde más pesa la distorsión).
"""

import argparse

import cv2
import numpy as np


def write_yaml(path, name, w, h, K, D, rms):
    P = np.zeros((3, 4))
    P[:3, :3] = K

    def row(a):
        return '[' + ', '.join(f'{v:.8f}' for v in np.ravel(a)) + ']'
    with open(path, 'w') as f:
        f.write(f'# RMS de reproyección: {rms:.3f} px\n')
        f.write(f'image_width: {w}\nimage_height: {h}\ncamera_name: {name}\n')
        f.write(f'camera_matrix:\n  rows: 3\n  cols: 3\n  data: {row(K)}\n')
        f.write('distortion_model: plumb_bob\n')
        f.write(f'distortion_coefficients:\n  rows: 1\n  cols: 5\n  data: {row(D[:5])}\n')
        f.write(f'rectification_matrix:\n  rows: 3\n  cols: 3\n  data: {row(np.eye(3))}\n')
        f.write(f'projection_matrix:\n  rows: 3\n  cols: 4\n  data: {row(P)}\n')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--source', required=True)
    ap.add_argument('--cols', type=int, default=9)
    ap.add_argument('--rows', type=int, default=6)
    ap.add_argument('--square', type=float, default=0.025)
    ap.add_argument('--out', default='esp32cam.yaml')
    ap.add_argument('--name', default='esp32cam')
    args, _ = ap.parse_known_args()

    pattern = (args.cols, args.rows)
    objp = np.zeros((args.cols * args.rows, 3), np.float32)
    objp[:, :2] = np.mgrid[0:args.cols, 0:args.rows].T.reshape(-1, 2) * args.square
    obj_pts, img_pts = [], []
    size = None
    crit = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 1e-3)

    cap = cv2.VideoCapture(args.source)
    while True:
        ok, frame = cap.read()
        if not ok:
            cv2.waitKey(50)
            continue
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        size = gray.shape[::-1]
        found, corners = cv2.findChessboardCorners(
            gray, pattern, cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE)
        vis = frame.copy()
        if found:
            corners = cv2.cornerSubPix(gray, corners, (5, 5), (-1, -1), crit)
            cv2.drawChessboardCorners(vis, pattern, corners, found)
        cv2.putText(vis, f'vistas: {len(obj_pts)}  (c captura, k calibra, q sale)', (8, 20),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0) if found else (0, 0, 255), 2)
        cv2.imshow('calibracion', vis)
        k = cv2.waitKey(30) & 0xFF
        if k == ord('q'):
            break
        if k == ord('c') and found:
            obj_pts.append(objp.copy())
            img_pts.append(corners)
            print(f'vista {len(obj_pts)} capturada')
        if k == ord('k'):
            if len(obj_pts) < 10:
                print('hacen falta al menos 10 vistas (mejor 15-25)')
                continue
            rms, K, D, rvecs, tvecs = cv2.calibrateCamera(obj_pts, img_pts, size, None, None)
            # error por vista: sirve para detectar y descartar vistas malas
            per_view = []
            for o, i, r, t in zip(obj_pts, img_pts, rvecs, tvecs):
                proj, _ = cv2.projectPoints(o, r, t, K, D)
                per_view.append(float(np.sqrt(np.mean(np.sum((proj - i) ** 2, axis=2)))))
            print(f'RMS = {rms:.3f} px   (bueno: < 0.5; aceptable: < 1.0)')
            print('error por vista:', ' '.join(f'{e:.2f}' for e in per_view))
            print('K =\n', K, '\nD =', D.ravel())
            write_yaml(args.out, args.name, size[0], size[1], K, D.ravel(), rms)
            print(f'guardado {args.out}')
    cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
