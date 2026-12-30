"""
Lens calibration for the ESP32 camera, so the radar overlay lines up at the
edges of the wide-angle image too.

1. Print a chessboard (e.g. https://markhedleyjones.com/projects/calibration-checkerboard-collection)
   and tape it to something flat. Count the INNER corners (a 10x7 squares board has 9x6).
2. Run:  python calibrate_camera.py --cols 9 --rows 6 --square 25
3. Hold the board in front of the camera. When the corners light up, press SPACE
   to capture. Take 15-25 shots: near, far, tilted, and especially in the CORNERS
   and EDGES of the image (that's where the distortion is).
4. Press 'c' to compute. The result is saved to camera_calib.npz, which app.py
   picks up automatically.

Calibrate at the same resolution and with the same FLIP_FRAME setting you run app.py with.
"""

import argparse
import time

import cv2
import numpy as np

from app import CALIB_FILE, MjpegStream, find_camera_url


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cols", type=int, default=9, help="inner corners per row")
    ap.add_argument("--rows", type=int, default=6, help="inner corners per column")
    ap.add_argument("--square", type=float, default=25.0, help="square size in mm")
    ap.add_argument("--url", default=None, help="default: find the camera automatically")
    args = ap.parse_args()

    pattern = (args.cols, args.rows)
    objp = np.zeros((args.cols * args.rows, 3), np.float32)
    objp[:, :2] = np.mgrid[0:args.cols, 0:args.rows].T.reshape(-1, 2) * args.square

    obj_points, img_points = [], []
    size = None
    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)

    if args.url is None:
        args.url = find_camera_url()
    cam = MjpegStream(args.url)
    print(f"Connecting to {args.url} ...  SPACE = capture, c = compute, q = quit")
    last_id = 0

    while True:
        last_id, frame = cam.wait_frame(last_id, timeout=1.0)
        if frame is None:
            if cv2.waitKey(1) & 0xFF == ord("q"):
                break
            continue

        size = (frame.shape[1], frame.shape[0])
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        found, corners = cv2.findChessboardCorners(
            gray, pattern, cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_FAST_CHECK
        )
        view = frame.copy()
        if found:
            cv2.drawChessboardCorners(view, pattern, corners, found)
        for c in img_points:  # show where we already have coverage
            cv2.circle(view, tuple(int(v) for v in c.reshape(-1, 2).mean(axis=0)), 5, (255, 0, 255), -1)
        cv2.putText(view, f"Bilder: {len(img_points)}  (SPACE ta, c berakna, q avbryt)", (10, 25),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
        cv2.imshow("Kalibrering", view)

        key = cv2.waitKey(1) & 0xFF
        if key == ord(" ") and found:
            corners = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), criteria)
            obj_points.append(objp)
            img_points.append(corners)
            print(f"  Bild {len(img_points)} tagen")
            time.sleep(0.2)
        elif key == ord("c"):
            if len(img_points) < 8:
                print("Take at least 8 images first (15-25 is better).")
                continue
            break
        elif key == ord("q"):
            cam.stop()
            cv2.destroyAllWindows()
            return

    cam.stop()
    cv2.destroyAllWindows()
    if len(img_points) < 8:
        return

    print("Computing...")
    rms, K, dist, _, _ = cv2.calibrateCamera(obj_points, img_points, size, None, None)
    np.savez(CALIB_FILE, K=K, dist=dist, size=np.array(size))
    hfov = 2 * np.degrees(np.arctan(size[0] / (2 * K[0, 0])))
    print(f"Done. RMS error {rms:.3f} px (below ~0.5 is good, above 1 means redo it).")
    print(f"Effektiv horisontell FOV (utan distorsion): {hfov:.1f}°")
    print(f"Sparat till {CALIB_FILE}")


if __name__ == "__main__":
    main()
