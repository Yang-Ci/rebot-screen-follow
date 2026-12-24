"""Six-axis display assembly. The removed gripper must not contribute gravity."""
from pathlib import Path
import json
import math
import xml.etree.ElementTree as ET

PAYLOAD = Path(__file__).resolve().parents[2] / 'config/screen_payload.json'


def mount_rotation(config):
    """Map the display's up, left, forward axes into the original J6 frame."""
    import numpy as np
    roll = config['mount_roll_deg']
    if type(roll) not in (float, int) or not math.isfinite(roll):
        raise ValueError('屏幕安装角无效')
    a = math.radians(roll)
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])


def screen_camera_rotation():
    # Optical right is the viewer's left. Optical down is negative display up.
    return mount_rotation(json.loads(PAYLOAD.read_text(encoding='utf-8'))) @ [
        [0., -1., 0.], [1., 0., 0.], [0., 0., 1.]]


def screen_model(urdf_path, payload_path=PAYLOAD):
    import numpy as np
    import pinocchio as pin

    # Retain link6 itself. Remove the original gripper subtree, including both
    # moving fingers and the fixed wrist camera, before Pinocchio merges links.
    root = ET.parse(urdf_path).getroot()
    if root.find("joint[@name='joint6']/child").get('link') != 'link6':
        raise ValueError('无法确认 J6 法兰坐标系')
    remove = {'link6'}
    while remove:
        children = set()
        for joint in root.findall('joint'):
            if joint.find('parent').get('link') in remove:
                children.add(joint.find('child').get('link'))
                root.remove(joint)
        for link in root.findall('link'):
            if link.get('name') in children:
                root.remove(link)
        remove = children
    model = pin.buildModelFromXML(ET.tostring(root, encoding='unicode'))
    if list(model.names)[1:] != [f'joint{i}' for i in range(1, 7)] or model.nv != 6:
        raise ValueError('屏幕模型必须仅包含 J1–J6')

    cfg = json.loads(Path(payload_path).read_text(encoding='utf-8'))
    mass, com = cfg['mass_g'], cfg['com_from_flange_mm']
    if (not isinstance(com, list) or len(com) != 3
            or any(type(x) not in (float, int) or not math.isfinite(x) for x in [mass, *com])
            or mass <= 0 or com[2] < 0):
        raise ValueError('屏幕总质量或重心配置无效')
    # Local +X up, +Y left, +Z normal to the display. Flange plane at +9 mm.
    # A point mass suffices for static gravity, not inverse dynamics.
    lever = (mount_rotation(cfg) @ com + [0., 0., 9.]) / 1000.
    jid = model.getJointId('joint6')
    model.inertias[jid] = model.inertias[jid] + pin.Inertia(mass/1000., lever, np.zeros((3, 3)))
    print(f'[六轴] J6 外部总负载 {mass} g，重心相对法兰 {com} mm，已移除原夹爪及腕部相机模型', flush=True)
    return model
