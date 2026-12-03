"""Perro in MuJoCo with Dynamixel servo models: physics without ROS.

The URDF is loaded as is, on a floating base over a floor. Each joint is
driven like a Dynamixel in position mode: the duty cycle grows with the
position error (P control) and the motor torque follows the DC motor line,
stall torque at rest falling to zero at the no-load speed. Goals change
every 20 ms row and are held in between, as on the bus.
"""

import math
import os
import re
import tempfile
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
import yaml

WORKSPACE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PACKAGE = os.path.join(WORKSPACE, 'src', 'perro')
CONFIG = os.path.join(PACKAGE, 'config')
URDF = os.path.join(PACKAGE, 'urdf', 'perro.urdf.xacro')
MESHES = os.path.join(PACKAGE, 'meshes')

JOINT_NAMES = (
    'FL_hip_roll', 'FL_hip_pitch', 'FL_knee',
    'FR_hip_roll', 'FR_hip_pitch', 'FR_knee',
    'RR_hip_roll', 'RR_hip_pitch', 'RR_knee',
    'RL_hip_roll', 'RL_hip_pitch', 'RL_knee',
)
# Must match HOME_HIP_PITCH_OFFSETS / HOME_KNEE_OFFSETS in perro/gait_player.py.
HOME_OFFSETS = {
    'FL_hip_pitch': math.pi, 'FR_hip_pitch': -math.pi,
    'RR_hip_pitch': math.pi, 'RL_hip_pitch': -math.pi,
    'FL_knee': -math.pi / 2, 'FR_knee': math.pi / 2,
    'RR_knee': -math.pi / 2, 'RL_knee': math.pi / 2,
}
ROW_PERIOD = 0.02

# Datasheet figures at 12 V (MX-28 also at 14.8 V). full_torque_error is the
# position error (rad) at which the servo drives at full duty: AX compliance
# slope 32 = 32 ticks of 0.29 deg; the MX PID is much stiffer. armature is
# the rotor inertia seen through the gearbox (estimated).
SERVOS = {
    'ax12a': {'label': 'AX-12A', 'stall_nm': 1.5, 'no_load_rpm': 59, 'mass_g': 54.6,
              'full_torque_error': 32 * 0.005118, 'armature': 6e-4},
    'ax18a': {'label': 'AX-18A', 'stall_nm': 1.8, 'no_load_rpm': 97, 'mass_g': 54.5,
              'full_torque_error': 32 * 0.005118, 'armature': 3e-4},
    'mx28': {'label': 'MX-28 (12 V)', 'stall_nm': 2.5, 'no_load_rpm': 55, 'mass_g': 72.0,
             'full_torque_error': math.radians(2.0), 'armature': 4.5e-4},
    'mx28_14v': {'label': 'MX-28 (14.8 V)', 'stall_nm': 3.1, 'no_load_rpm': 67, 'mass_g': 72.0,
                 'full_torque_error': math.radians(2.0), 'armature': 4.5e-4},
}
# Mixed fits: servo per joint type (hip_roll, hip_pitch, knee).
LAYOUTS = {
    'ax18a_legs': {'label': 'AX-12A roll + AX-18A legs',
                   'hip_roll': 'ax12a', 'hip_pitch': 'ax18a', 'knee': 'ax18a'},
}
FITS = sorted(SERVOS) + sorted(LAYOUTS)
# The link whose URDF mass includes each joint's servo: hip-roll servos sit
# in the base, hip-pitch and knee servos in the thigh.
SERVO_LINK = {'hip_roll': 'base_link', 'hip_pitch': '{leg}_thigh_link', 'knee': '{leg}_thigh_link'}
URDF_SERVO = 'ax12a'


def joint_servos(fit):
    """Return (label, [servo spec per joint in JOINT_NAMES order])."""
    if fit in SERVOS:
        return SERVOS[fit]['label'], [SERVOS[fit]] * len(JOINT_NAMES)
    layout = LAYOUTS[fit]
    return layout['label'], [SERVOS[layout[name[3:]]] for name in JOINT_NAMES]
FOOT_FRICTION = 1.2  # rubber tips, as in the Gazebo model
GEAR_FRICTION_NM = 0.02
TIMESTEP = 0.0005


def _mjcf_from_urdf():
    text = open(URDF, encoding='utf-8').read()
    text = text.replace('package://perro/meshes/', '')
    text = re.sub(
        r'(<robot\b[^>]*>)',
        r'\1<mujoco><compiler meshdir="' + MESHES.replace('\\', '/') + r'" '
        r'balanceinertia="true" discardvisual="false" fusestatic="false"/></mujoco>'
        r'<link name="world"/><joint name="root" type="floating">'
        r'<parent link="world"/><child link="base_link"/></joint>',
        text, count=1)
    model = mujoco.MjModel.from_xml_string(text)
    path = os.path.join(tempfile.gettempdir(), 'perro_mujoco_urdf.xml')
    mujoco.mj_saveLastXML(path, model)
    return ET.parse(path).getroot()


def build_model(fit='ax12a'):
    """Return (MjModel, label, [servo spec per joint]) for a servo type or layout."""
    label, specs = joint_servos(fit)
    root = _mjcf_from_urdf()
    option = root.find('option')
    if option is None:
        option = ET.SubElement(root, 'option')
    option.set('timestep', str(TIMESTEP))
    option.set('integrator', 'implicitfast')
    visual = root.find('visual')
    if visual is None:
        visual = ET.SubElement(root, 'visual')
    ET.SubElement(visual, 'global', offwidth='1280', offheight='720')
    asset = root.find('asset')
    ET.SubElement(asset, 'texture', name='grid', type='2d', builtin='checker', width='512',
                  height='512', rgb1='.82 .84 .86', rgb2='.74 .76 .79')
    ET.SubElement(asset, 'material', name='grid', texture='grid', texrepeat='20 20',
                  reflectance='0.05')
    world = root.find('worldbody')
    ET.SubElement(world, 'light', pos='0 0 2', dir='0 0 -1', directional='true')
    ET.SubElement(world, 'geom', name='floor', type='plane', size='20 20 0.1',
                  material='grid', contype='0', conaffinity='1',
                  friction=f'{FOOT_FRICTION} 0.02 0.001')
    for geom in root.iter('geom'):
        if geom.get('name') == 'floor':
            continue
        if geom.get('contype') == '0' and geom.get('conaffinity') == '0':
            continue  # visual-only mesh
        geom.set('contype', '1')
        geom.set('conaffinity', '0')
        geom.set('friction', f'{FOOT_FRICTION} 0.02 0.001')
    spec_of = dict(zip(JOINT_NAMES, specs))
    for joint in root.iter('joint'):
        if joint.get('name') in spec_of:
            joint.set('armature', str(spec_of[joint.get('name')]['armature']))
            joint.set('frictionloss', str(GEAR_FRICTION_NM))
            joint.set('limited', 'true')
    actuator = ET.SubElement(root, 'actuator')
    for name, spec in spec_of.items():
        ET.SubElement(actuator, 'motor', name=name, joint=name, gear='1',
                      ctrllimited='true',
                      ctrlrange=f'{-spec["stall_nm"]} {spec["stall_nm"]}')
    camera_body = root.find(".//body[@name='base_link']")
    ET.SubElement(camera_body, 'camera', name='side', mode='trackcom',
                  pos='0.05 -0.45 0.16', xyaxes='1 0 0 0 0.3 1')
    model = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding='unicode'))
    extra_kg = {}
    for name, spec in spec_of.items():
        link = SERVO_LINK[name[3:]].format(leg=name[:2])
        extra_kg[link] = (extra_kg.get(link, 0.0)
                          + (spec['mass_g'] - SERVOS[URDF_SERVO]['mass_g']) / 1000.0)
    for link, extra in extra_kg.items():
        body = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, link)
        scale = 1.0 + extra / model.body_mass[body]
        model.body_mass[body] *= scale
        model.body_inertia[body] *= scale
    return model, label, specs


class Servos:
    """Dynamixel-like position servos on every joint."""

    def __init__(self, model, specs):
        with open(os.path.join(CONFIG, 'servo_map.yaml'), encoding='utf-8') as f:
            servo_map = yaml.safe_load(f)
        joints = servo_map['joints']
        self.neutral = np.array(servo_map['hardware_home_ticks'])
        self.rad_per_unit = servo_map['rad_per_unit']
        self.directions = np.array([joints[n]['direction'] for n in JOINT_NAMES])
        self.home = np.array([joints[n]['default_rad'] + HOME_OFFSETS.get(n, 0.0)
                              for n in JOINT_NAMES])
        ids = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n) for n in JOINT_NAMES]
        self.qpos = np.array([model.jnt_qposadr[i] for i in ids])
        self.qvel = np.array([model.jnt_dofadr[i] for i in ids])
        self.stall = np.array([s['stall_nm'] for s in specs])
        self.no_load = np.array([s['no_load_rpm'] * 2 * math.pi / 60 for s in specs])
        self.gain = np.array([1.0 / s['full_torque_error'] for s in specs])
        self.goal = self.home.copy()

    def angles(self, ticks):
        return self.home + self.directions * (np.asarray(ticks) - self.neutral) * self.rad_per_unit

    def set_ticks(self, ticks):
        self.goal = self.angles(ticks)

    def torques(self, data):
        """Return (joint torques, fraction of servos driving flat out)."""
        q = data.qpos[self.qpos]
        w = data.qvel[self.qvel]
        demand = self.gain * (self.goal - q)
        duty = np.clip(demand, -1.0, 1.0)
        torque = np.clip(self.stall * (duty - w / self.no_load), -self.stall, self.stall)
        return torque, float(np.mean(np.abs(demand) >= 1.0))


def load_rows(path):
    rows = []
    with open(path, encoding='utf-8') as sequence_file:
        for line in sequence_file:
            if not line.strip():
                continue
            values = [int(v) for v in line.split(',')]
            packet = values[17:]
            ticks = {}
            for index in range(12):
                servo_id, low, high = packet[7 + index * 3:10 + index * 3]
                ticks[servo_id] = low + (high << 8)
            rows.append([ticks[i] for i in range(1, 13)])
    return rows


FOOT_GEOMS = ('FL_shin_link', 'FR_shin_link', 'RR_shin_link', 'RL_shin_link')


def foot_contacts(model, data):
    """Return the set of legs whose foot sphere touches the floor."""
    floor = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, 'floor')
    down = set()
    for contact in data.contact[:data.ncon]:
        other = contact.geom2 if contact.geom1 == floor else contact.geom1
        if floor not in (contact.geom1, contact.geom2):
            continue
        if model.geom_type[other] == mujoco.mjtGeom.mjGEOM_SPHERE:
            body = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, model.geom_bodyid[other])
            down.add(body[:2])
    return down


def simulate(rows, servo='ax12a', settle=1.0, hold_after=1.0, render=False, fps=50,
             slowdown=1.0, width=960, height=540):
    """Play tick rows on the physics model; return a metrics dict.

    With render, the dict also holds 'frames': images to play at fps, slowdown
    times slower than real time.
    """
    model, servo_label, specs = build_model(servo)
    data = mujoco.MjData(model)
    servos = Servos(model, specs)
    data.qpos[servos.qpos] = servos.home
    mujoco.mj_forward(model, data)
    lowest = min(data.geom_xpos[g][2] - model.geom_size[g][0] for g in range(model.ngeom)
                 if model.geom_type[g] == mujoco.mjtGeom.mjGEOM_SPHERE)
    data.qpos[2] -= lowest - 0.0005
    mujoco.mj_forward(model, data)

    neutral = list(servos.neutral)
    schedule = ([neutral] * round(settle / ROW_PERIOD) + list(rows)
                + [rows[-1]] * round(hold_after / ROW_PERIOD))
    play_start = round(settle / ROW_PERIOD) * ROW_PERIOD
    play_end = play_start + len(rows) * ROW_PERIOD
    steps_per_row = round(ROW_PERIOD / TIMESTEP)

    renderer = None
    frames = []
    if render:
        renderer = mujoco.Renderer(model, height, width)
        camera = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, 'side')
        frame_every = max(1, round(1.0 / (fps * slowdown) / TIMESTEP))

    log = {'t': [], 'xyz': [], 'rpy': [], 'feet': [], 'saturated': []}
    fell = None
    step = 0
    for ticks in schedule:
        servos.set_ticks(ticks)
        for _ in range(steps_per_row):
            torque, flat_out = servos.torques(data)
            data.ctrl[:] = torque
            mujoco.mj_step(model, data)
            step += 1
            if step % 10 == 0:
                quat = data.qpos[3:7]
                w, x, y, z = quat
                roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
                pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
                yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
                log['t'].append(data.time)
                log['xyz'].append(data.qpos[:3].copy())
                log['rpy'].append((roll, pitch, yaw))
                log['feet'].append(foot_contacts(model, data))
                log['saturated'].append(flat_out)
                if fell is None and (abs(roll) > 1.0 or abs(pitch) > 1.0 or data.qpos[2] < 0.04):
                    fell = data.time
            if renderer is not None and step % frame_every == 0:
                renderer.update_scene(data, camera=camera)
                frames.append(renderer.render().copy())

    if renderer is not None:
        renderer.close()

    t = np.array(log['t'])
    xyz = np.array(log['xyz'])
    rpy = np.array(log['rpy'])
    playing = (t >= play_start) & (t <= play_end)
    airborne = np.array([len(f) == 0 for f in log['feet']])
    flights, run = [], 0.0
    dt = t[1] - t[0]
    for up, live in zip(airborne, playing):
        if up and live:
            run += dt
        elif run:
            flights.append(run)
            run = 0.0
    window = t + 1.0 <= play_end
    best_second = max((np.interp(s + 1.0, t, xyz[:, 0]) - np.interp(s, t, xyz[:, 0])
                       for s in t[playing & window]), default=0.0)
    start = xyz[np.argmax(t >= play_start)]
    end = xyz[np.argmax(t >= play_end)] if t[-1] >= play_end else xyz[-1]
    return {
        'servo': servo_label,
        'mass_kg': float(sum(model.body_mass)),
        'seconds': len(rows) * ROW_PERIOD,
        'forward_m': float(end[0] - start[0]),
        'sideways_m': float(end[1] - start[1]),
        'speed_m_s': float((end[0] - start[0]) / (len(rows) * ROW_PERIOD)),
        'top_speed_m_s': float(best_second),
        'yaw_deg': float(math.degrees(rpy[playing][-1, 2] - rpy[playing][0, 2])),
        'airborne_fraction': float(airborne[playing].mean()),
        'longest_flight_ms': 1000.0 * max(flights, default=0.0),
        'max_roll_deg': float(np.degrees(np.abs(rpy[playing, 0]).max())),
        'max_pitch_deg': float(np.degrees(np.abs(rpy[playing, 1]).max())),
        'min_height_cm': float(100 * xyz[playing, 2].min()),
        'max_height_cm': float(100 * xyz[playing, 2].max()),
        'saturated_fraction': float(np.mean(np.array(log['saturated'])[playing])),
        'fell_at_s': fell,
        'log': {'t': t, 'xyz': xyz, 'rpy': rpy, 'airborne': airborne},
        'frames': frames,
    }
