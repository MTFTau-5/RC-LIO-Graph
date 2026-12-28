"""Nested, synthetic venue variants for the fixed RC field trajectory."""
import xml.etree.ElementTree as ET
import numpy as np
import mujoco


def venue(path, group):
    if group == 'A':
        return mujoco.MjModel.from_xml_path(str(path))
    root = ET.parse(path).getroot()
    root.find('compiler').set('meshdir', str((path.parent/'meshes').resolve()))
    world = root.find('worldbody')

    def box(center, half, parent=world):
        ET.SubElement(parent, 'geom', type='box', pos=' '.join(map(str, center)),
                      size=' '.join(map(str, half)))

    for sign in (-1, 1):
        box((sign*12, 0, 4), (.08, 15, 4))
        box((0, sign*15, 4), (12, .08, 4))
    if group in ('C', 'D'):
        for x, y in [(-8, -11), (-9, 2), (-7, 9), (10, -7), (8, 12)]:
            box((x, y, 3), (.23, .23, 3))
            box((x, 0, 6), (.15, 14, .15))
        for k in range(6):
            box((2, 8+k, .25*(k+1)), (4, .49, .25*(k+1)))
    if group == 'D':
        for i, half in enumerate([(.2, .2, .9), (.3, .3, .4), (.55, .25, .6)]):
            actor = ET.SubElement(world, 'body', name=f'actor{i}', mocap='true')
            box((0, 0, half[2]), half, actor)
    return mujoco.MjModel.from_xml_string(ET.tostring(root, encoding='unicode'))


def move_actors(model, data, t):
    data.mocap_pos[-3:] = [(6.4, 5*np.sin(.45*t), 0), (5*np.cos(.6*t), -6.7, 0),
                           (-7, 4*np.sin(.3*t), 0)]
    mujoco.mj_forward(model, data)
