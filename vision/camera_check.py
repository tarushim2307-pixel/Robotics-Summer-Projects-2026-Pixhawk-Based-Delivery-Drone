"""Show the camera image, to check that the camera works."""

from vision import live_view


def main():
    args = live_view.camera_parser(__doc__).parse_args()
    live_view.run(args.camera, "Camera check - Esc to quit", lambda frame: frame)


if __name__ == "__main__":
    main()
