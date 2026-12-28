"""Show processed camera frames in a window until Esc is pressed."""

import argparse

import cv2


def camera_parser(description):
    parser = argparse.ArgumentParser(
        description=description, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--camera", type=int, default=0, help="camera number (default: 0)")
    return parser


def run(camera, title, process, on_key=None):
    """Call process(frame) on every frame, which returns the image to show."""
    capture = cv2.VideoCapture(camera)
    try:
        if not capture.isOpened():
            raise SystemExit(f"Could not open camera {camera}")
        while True:
            ok, frame = capture.read()
            if not ok:
                raise SystemExit("The camera stopped sending frames")
            cv2.imshow(title, process(frame))
            key = cv2.waitKey(1) & 0xFF
            if key == 27:
                return
            if on_key is not None:
                on_key(key)
    finally:
        capture.release()
        cv2.destroyAllWindows()
