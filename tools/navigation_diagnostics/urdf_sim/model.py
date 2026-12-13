"""Adapt a local 27sentry CAD export without changing the source or distributing meshes."""
from pathlib import Path
from xml.etree import ElementTree as ET
from zipfile import ZipFile

import numpy as np

ARCHIVE = Path.home() / '27sentry_corrected_ros2.zip'
WHEELS = ['front_left', 'front_right', 'rear_left', 'rear_right']


def adapt(source, output):
    if source.suffix == '.zip':
        with ZipFile(source) as archive:
            root = ET.fromstring(archive.read('sentry_description/urdf/sentry.urdf'))
    else:
        root = ET.parse(source).getroot()

    def joint(name):
        return root.find(f"joint[@name='{name}_joint']")

    def offset(name):
        origin = joint(name).find('origin')
        if not np.allclose(np.fromstring(origin.get('rpy'), sep=' '), 0):
            raise ValueError(f'{name} is not in the expected FLU convention')
        return np.fromstring(origin.get('xyz'), sep=' ')

    chassis = offset('base_link') + offset('cad_base') + offset('chassis')
    centers = np.array([chassis+offset(name+'_wheel') for name in WHEELS])
    if not np.allclose(centers.mean(axis=0)[:2], 0., atol=.001):
        raise ValueError('wheel centroid is not at the footprint')
    print('CAD wheel radius from ground, wheel arm, yaw origin, scanner origin (m)',
          centers[:, 2].mean(), np.linalg.norm(centers[0, :2]),
          chassis+offset('gimbal_yaw'), chassis+offset('gimbal_yaw')+offset('front_mid360s'))
    # Keep CAD wheel axes. Use the reported arm and the measured mounting transform.
    for name, center in zip(WHEELS, centers):
        center[:2] *= .23 / np.linalg.norm(center[:2])
        joint(name+'_wheel').find('origin').set('xyz', ' '.join(map(str, center-chassis)))
    yaw = joint('gimbal_yaw')
    yaw.find('parent').set('link', 'base_footprint')
    yaw.find('axis').set('xyz', '0 0 1')
    yaw.find('origin').set('xyz', '0 0 0.20')
    yaw.set('name', 'gimbal_yaw_odom_joint')
    joint('front_mid360s').find('origin').attrib.update(
        xyz='0 0.15 0.22', rpy='0 1.0471975512 1.5707963268')
    # The SDK supplies already aligned clouds in front_mid360.
    for tag in ['link', 'joint']:
        root.find(f"{tag}[@name='front_mid360{'' if tag=='link' else '_joint'}']").set(
            'name', 'livox_physical' if tag=='link' else 'physical_mount')
    physical = root.find("joint[@name='physical_mount']")
    physical.find('child').set('link', 'livox_physical')
    physical.find('origin').set('rpy', '0 0 0')
    ET.SubElement(root, 'link', name='front_mid360')
    sdk = ET.SubElement(root, 'joint', name='aligned_cloud', type='fixed')
    ET.SubElement(sdk, 'parent', link='gimbal_yaw')
    ET.SubElement(sdk, 'child', link='front_mid360')
    for link in root.findall('link'):
        for tag in ('visual', 'collision'):
            for child in link.findall(tag):
                link.remove(child)
    ET.ElementTree(root).write(output, encoding='utf-8', xml_declaration=True)


def geometry(model):
    robot = ET.parse(model)
    def xyz(name, tag='origin'):
        return np.fromstring(robot.find(f"joint[@name='{name}_joint']/{tag}").get('xyz'), sep=' ')
    chassis = xyz('base_link') + xyz('cad_base') + xyz('chassis')
    rows, radii = [], []
    for name in WHEELS:
        x, y, radius = chassis + xyz(name+'_wheel')
        ax, ay, _ = xyz(name+'_wheel', 'axis')
        c, s = np.array([ay, -ax])/np.hypot(ax, ay)
        rows.append([c, s, x*s-y*c])
        radii.append(radius)
    return np.array(rows), np.array(radii)
