"""Search for the landing marker in a spiral, then land."""

from delivery_drone.launch_common import mission_launch


def generate_launch_description():
    return mission_launch('aruco_spiral_search', float_args={
        'marker_x': (3.0, 'Expected marker position, metres east of takeoff'),
        'marker_y': (2.0, 'Expected marker position, metres north of takeoff'),
    })
