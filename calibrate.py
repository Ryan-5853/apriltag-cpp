"""Interactive chessboard calibration: SPACE capture, S solve/save, ESC quit."""
import argparse
import json
from pathlib import Path
import cv2
import numpy as np


def main():
    p = argparse.ArgumentParser(description="USB 相机棋盘格标定（内角点数量）")
    p.add_argument("--camera", type=int, default=0)
    p.add_argument("--cols", type=int, default=9)
    p.add_argument("--rows", type=int, default=6)
    p.add_argument("--square", type=float, default=.025, help="每格边长，单位米")
    p.add_argument("--width", type=int, default=1280)
    p.add_argument("--height", type=int, default=720)
    args = p.parse_args()
    if min(args.cols, args.rows) < 3 or args.square <= 0:
        p.error("角点行列至少为 3，方格边长必须为正")
    cap = cv2.VideoCapture(args.camera, cv2.CAP_DSHOW)
    if not cap.isOpened():
        cap.release()
        cap = cv2.VideoCapture(args.camera, cv2.CAP_MSMF)
    if not cap.isOpened():
        raise SystemExit("无法打开摄像头，请先在 Web UI 停止采集并检查编号")
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)
    obj = np.zeros((args.cols * args.rows, 3), np.float32)
    obj[:, :2] = np.mgrid[0:args.cols, 0:args.rows].T.reshape(-1, 2) * args.square
    objects, images = [], []
    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                raise RuntimeError("无法读取摄像头")
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            found, corners = cv2.findChessboardCornersSB(gray, (args.cols, args.rows))
            if found:
                cv2.drawChessboardCorners(frame, (args.cols, args.rows), corners, found)
            cv2.putText(frame, f"Samples: {len(images)} | SPACE capture | S save (15+) | ESC quit",
                        (12, 28), cv2.FONT_HERSHEY_SIMPLEX, .55, (0, 220, 100), 1)
            cv2.imshow("Camera calibration", frame)
            key = cv2.waitKey(10) & 255
            if key == 27:
                break
            if key == 32 and found:
                objects.append(obj.copy())
                images.append(corners.copy())
                print(f"Captured {len(images)}; change board position and angle")
            if key in (ord("s"), ord("S")) and len(images) >= 15:
                rms, matrix, dist, _, _ = cv2.calibrateCamera(objects, images, gray.shape[::-1], None, None)
                cfg = dict(width=gray.shape[1], height=gray.shape[0],
                           fx=float(matrix[0, 0]), fy=float(matrix[1, 1]),
                           cx=float(matrix[0, 2]), cy=float(matrix[1, 2]),
                           distortion=dist.reshape(-1).tolist(), calibrated=True, rms_px=rms)
                target = Path(__file__).parent / "calibration.json"
                target.write_text(json.dumps(cfg, indent=2), "utf-8")
                print(f"Saved {target}; RMS={rms:.4f} px")
                break
    finally:
        cap.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
