"""Forward kinematics of the Perro legs, read from the URDF."""

import xml.etree.ElementTree as ET

import numpy as np


LEGS = ('FL', 'FR', 'RR', 'RL')


def _vector(text, default='0 0 0'):
    return np.array([float(value) for value in (text or default).split()])


def _axis_rotation(axis, angle):
    axis = axis / np.linalg.norm(axis)
    skew = np.array([
        [0.0, -axis[2], axis[1]],
        [axis[2], 0.0, -axis[0]],
        [-axis[1], axis[0], 0.0],
    ])
    return np.eye(3) + np.sin(angle) * skew + (1.0 - np.cos(angle)) * skew @ skew


def _rpy_rotation(rpy):
    roll, pitch, yaw = rpy
    return (
        _axis_rotation(np.array([0.0, 0.0, 1.0]), yaw)
        @ _axis_rotation(np.array([0.0, 1.0, 0.0]), pitch)
        @ _axis_rotation(np.array([1.0, 0.0, 0.0]), roll)
    )


class LegKinematics:
    """Foot-tip positions in the base_link frame for given joint angles."""

    def __init__(self, model_path):
        model = ET.parse(model_path).getroot()
        self._joints = {}
        for joint in model.findall('joint'):
            origin = joint.find('origin')
            axis = joint.find('axis')
            child = joint.find('child').get('link')
            self._joints[child] = (
                joint.get('name'),
                joint.find('parent').get('link'),
                _vector(origin.get('xyz') if origin is not None else None),
                _rpy_rotation(
                    _vector(origin.get('rpy') if origin is not None else None)
                ),
                _vector(axis.get('xyz')) if axis is not None else None,
            )
        # The foot tip is the sphere collision at the end of each shin.
        self._tips = {}
        for link in model.findall('link'):
            name = link.get('name')
            if not name.endswith('_shin_link'):
                continue
            for collision in link.findall('collision'):
                if collision.find('geometry/sphere') is not None:
                    self._tips[name[:2]] = _vector(
                        collision.find('origin').get('xyz')
                    )
                    break
        self._masses = {}
        for link in model.findall('link'):
            inertial = link.find('inertial')
            if inertial is not None:
                self._masses[link.get('name')] = (
                    float(inertial.find('mass').get('value')),
                    _vector(inertial.find('origin').get('xyz')),
                )
        missing = set(LEGS) - self._tips.keys()
        if missing:
            raise ValueError(f'No foot-tip sphere found for legs {sorted(missing)}')

    def link_frame(self, link, angles):
        """Return (position, rotation) of a link in base_link for given angles."""
        chain = []
        while link in self._joints:
            chain.append(self._joints[link])
            link = self._joints[link][1]
        rotation = np.eye(3)
        position = np.zeros(3)
        for name, _, xyz, origin_rotation, axis in reversed(chain):
            position = position + rotation @ xyz
            rotation = rotation @ origin_rotation
            if axis is not None:
                rotation = rotation @ _axis_rotation(axis, angles.get(name, 0.0))
        return position, rotation

    def foot(self, leg, angles):
        """Return the foot tip of one leg; angles maps joint name to radians."""
        position, rotation = self.link_frame(f'{leg}_shin_link', angles)
        return position + rotation @ self._tips[leg]

    def centre_of_mass(self, angles):
        """Return the whole-robot centre of mass in base_link."""
        total = 0.0
        moment = np.zeros(3)
        for link, (mass, offset) in self._masses.items():
            position, rotation = self.link_frame(link, angles)
            total += mass
            moment += mass * (position + rotation @ offset)
        return moment / total

    def feet(self, joint_names, positions):
        """Return {leg: (N, 3) array} of foot tips for N joint-angle rows."""
        rows = [dict(zip(joint_names, row)) for row in positions]
        return {
            leg: np.array([self.foot(leg, angles) for angles in rows])
            for leg in LEGS
        }
