"""Coordinate transforms shared by the live estimator and preview geometry."""
import numpy as np


def eye_world_pose(mode, position, rotation, eye):
    if mode == 'moving_eyes':
        return position + rotation @ eye['p'], rotation @ eye['R']
    return eye['p'], eye['R']


def bearing_ray(mode, position, rotation, eye, beacon):
    origin, orientation = eye_world_pose(mode, position, rotation, eye)
    target = beacon if mode == 'moving_eyes' else position + rotation @ beacon
    return orientation.T @ (target - origin)
