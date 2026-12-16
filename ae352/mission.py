"""Reference waypoint schedule in NED."""

import numpy as np


WAYPOINTS = np.array([
    [1.0,  0.0, 0.0, -0.3,  0.0],
    [2.0,  0.0, 0.0, -0.6,  0.0],
    [4.0,  0.0, 0.0, -1.0,  0.0],
    [9.0,  3.0, 0.0, -1.0,  0.0],
    [10.0, 3.0, 2.0, -1.0, 30.0],
    [11.0, 3.0, 2.0, -1.0, 60.0],
    [1e9,  3.0, 2.0, -1.0, 90.0],
])


def student_mission_commands(t):
    i = min(int(np.searchsorted(WAYPOINTS[:, 0], t, side="right")), len(WAYPOINTS) - 1)
    wp = WAYPOINTS[i]
    return np.array([wp[1], wp[2], wp[3], 0.0, 0.0, np.radians(wp[4])]), 1.0
