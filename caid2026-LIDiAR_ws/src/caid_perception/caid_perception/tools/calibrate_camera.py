"""
Calibración intrínseca (método de Zhang) desde el stream de la ESP32-CAM.

No necesita ROS ni el nodo de cámara: lee el MJPEG directo con OpenCV.
Escribe un YAML en el formato de camera_info_manager, que el nodo de cámara
puede cargar para publicar /camera/camera_info.

Uso:
    ros2 run caid_perception calibrate_camera --source http://<ip_cam>:81/stream \
        --cols 9 --rows 6 --square 0.025 --out esp32cam.yaml --save-dir calib_imgs

    Recalibrar sin cámara, con las fotos ya guardadas (por ejemplo después de
    borrar las vistas con error alto):
    ros2 run caid_perception calibrate_camera --images calib_imgs \
        --cols 9 --rows 6 --square 0.025 --out esp32cam.yaml

    --cols / --rows: ESQUINAS INTERIORES del tablero (un tablero de 10x7 cuadros
                     tiene 9x6 esquinas interiores)
    --square:        lado del cuadro en metros, medido con calibre en la impresión

--save-dir:      carpeta donde se guarda cada vista capturada (PNG, sin pérdida)
--images:        carpeta con fotos ya guardadas: calibra directo, sin ventana

--fix-k3:        fija k3 = 0 (recomendado con lente normal y tablero chico)
--zero-tangent:  fija p1 = p2 = 0

Teclas: c = capturar vista (solo si se ve el tablero), k = calibrar, q = salir.
Capturar 15-25 vistas: cerca y lejos, inclinado en los dos ejes, y con el
tablero en las esquinas de la imagen (ahí es donde más pesa la distorsión).
"""

import argparse
import glob
import os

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


def calibrate(obj_pts, img_pts, size, names, args):
    flags = 0
    if args.fix_k3:
        flags |= cv2.CALIB_FIX_K3
    if args.zero_tangent:
        flags |= cv2.CALIB_ZERO_TANGENT_DIST
    rms, K, D, rvecs, tvecs = cv2.calibrateCamera(obj_pts, img_pts, size, None, None,
                                                  flags=flags)
    D = np.zeros(5) if D is None else np.ravel(D)
    k3 = 'fijo en 0' if args.fix_k3 else 'libre'
    tang = 'en 0' if args.zero_tangent else 'libre'
    print(f'modelo: k3 {k3}, tangencial {tang}')
    # error por vista: sirve para detectar y descartar vistas malas
    print(f'RMS = {rms:.3f} px   (bueno: < 0.5; aceptable: < 1.0)')
    print('error por vista (px):')
    for n, o, i, r, t in zip(names, obj_pts, img_pts, rvecs, tvecs):
        proj, _ = cv2.projectPoints(o, r, t, K, D)
        # reshape: OpenCV 4 devuelve las esquinas como (N,1,2) y OpenCV 5 como (N,2)
        d = proj.reshape(-1, 2) - np.asarray(i).reshape(-1, 2)
        e = float(np.sqrt(np.mean(np.sum(d ** 2, axis=1))))
        print(f'  {n}: {e:.2f}' + ('   <-- alto, conviene borrarla' if e > 2 * rms else ''))
    print('K =\n', K, '\nD =', D.ravel())
    write_yaml(args.out, args.name, size[0], size[1], K, D.ravel(), rms)
    print(f'guardado {os.path.abspath(args.out)}')


def find_corners(gray, pattern, crit):
    found, corners = cv2.findChessboardCorners(
        gray, pattern, cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE)
    if found:
        corners = cv2.cornerSubPix(gray, corners, (5, 5), (-1, -1), crit)
    return found, corners


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--source', default='')
    ap.add_argument('--images', default='')
    ap.add_argument('--save-dir', default='')
    ap.add_argument('--cols', type=int, default=9)
    ap.add_argument('--rows', type=int, default=6)
    ap.add_argument('--square', type=float, default=0.025)
    ap.add_argument('--out', default='esp32cam.yaml')
    ap.add_argument('--name', default='esp32cam')
    # Con lentes de campo normal (< ~90 grados) y pocas esquinas por vista, k3 suele
    # quedar mal condicionado y "explota" en los bordes: conviene fijarlo en 0.
    ap.add_argument('--fix-k3', action='store_true')
    ap.add_argument('--zero-tangent', action='store_true')
    args, _ = ap.parse_known_args()

    pattern = (args.cols, args.rows)
    objp = np.zeros((args.cols * args.rows, 3), np.float32)
    objp[:, :2] = np.mgrid[0:args.cols, 0:args.rows].T.reshape(-1, 2) * args.square
    obj_pts, img_pts = [], []
    size = None
    crit = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 1e-3)

    if args.images:                         # modo sin cámara
        files = sorted(glob.glob(os.path.join(args.images, '*.png')) +
                       glob.glob(os.path.join(args.images, '*.jpg')))
        names = []
        for f in files:
            gray = cv2.imread(f, cv2.IMREAD_GRAYSCALE)
            if gray is None:
                continue
            found, corners = find_corners(gray, pattern, crit)
            estado = 'ok' if found else 'SIN TABLERO, se ignora'
            print(f'{os.path.basename(f)}: {estado}')
            if found:
                size = gray.shape[::-1]
                obj_pts.append(objp.copy())
                img_pts.append(corners)
                names.append(os.path.basename(f))
        if len(obj_pts) < 10:
            raise SystemExit(f'solo {len(obj_pts)} vistas válidas: hacen falta al menos 10')
        calibrate(obj_pts, img_pts, size, names, args)
        return

    if not args.source:
        raise SystemExit('falta --source (stream) o --images (carpeta)')
    if args.save_dir:
        os.makedirs(args.save_dir, exist_ok=True)
    names = []
    cap = cv2.VideoCapture(args.source)
    while True:
        ok, frame = cap.read()
        if not ok:
            cv2.waitKey(50)
            continue
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        size = gray.shape[::-1]
        found, corners = find_corners(gray, pattern, crit)
        vis = frame.copy()
        if found:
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
            name = f'vista_{len(obj_pts):02d}.png'
            names.append(name)
            if args.save_dir:
                # se guarda el cuadro original (sin las esquinas dibujadas)
                cv2.imwrite(os.path.join(args.save_dir, name), frame)
                print(f'vista {len(obj_pts)} capturada -> {os.path.join(args.save_dir, name)}')
            else:
                print(f'vista {len(obj_pts)} capturada (solo en memoria)')
        if k == ord('k'):
            if len(obj_pts) < 10:
                print('hacen falta al menos 10 vistas (mejor 15-25)')
                continue
            calibrate(obj_pts, img_pts, size, names, args)
    cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
