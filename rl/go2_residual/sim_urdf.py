"""URDF for the simulator, derived from the one the controller uses.

The robot's URDF has many small links on fixed joints (rotors, lower calf,
IMU, camera). Pinocchio lumps them into their parents. PhysX would simulate
each as a body of its own, and gives those without a mass a default one, so
the simulated robot would be heavier than the controller's model.

simulation_urdf() does the same lumping: every link on a fixed joint is merged
into its parent (mass, inertia, collision shapes), except the feet, which are
needed for contact sensing. Mesh visuals are replaced by the collision shapes,
so no mesh files are needed.
"""

from __future__ import annotations

import hashlib
import os
import re
import tempfile
import xml.etree.ElementTree as ET

import numpy as np


def _vec(text, default="0 0 0"):
    return np.array([float(x) for x in (text or default).split()])


def _rot(rpy):
    (sr, sp, sy), (cr, cp, cy) = np.sin(rpy), np.cos(rpy)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr]])


def _rpy(R):
    pitch = np.arcsin(np.clip(-R[2, 0], -1.0, 1.0))
    if abs(R[2, 0]) > 1.0 - 1e-9:  # gimbal lock: put everything into yaw
        return np.array([0.0, pitch, np.arctan2(-R[0, 1], R[1, 1])])
    return np.array([np.arctan2(R[2, 1], R[2, 2]), pitch, np.arctan2(R[1, 0], R[0, 0])])


def _origin(elem):
    o = elem.find("origin")
    if o is None:
        return np.eye(3), np.zeros(3)
    return _rot(_vec(o.get("rpy"))), _vec(o.get("xyz"))


def _set_origin(elem, R, p):
    o = elem.find("origin")
    if o is None:
        o = ET.Element("origin")
        elem.insert(0, o)
    o.set("xyz", " ".join(f"{x:.9g}" for x in p))
    o.set("rpy", " ".join(f"{x:.9g}" for x in _rpy(R)))


def _inertial(link):
    """Mass, centre of mass and inertia about it, in the link frame."""
    i = link.find("inertial")
    if i is None or i.find("mass") is None:
        return 0.0, np.zeros(3), np.zeros((3, 3))
    R, p = _origin(i)
    e = i.find("inertia")
    xx, xy, xz, yy, yz, zz = (float(e.get(k, 0.0)) for k in
                              ("ixx", "ixy", "ixz", "iyy", "iyz", "izz"))
    I = np.array([[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]])
    return float(i.find("mass").get("value")), p, R @ I @ R.T


def _steiner(d):
    return d @ d * np.eye(3) - np.outer(d, d)


def convert(urdf_xml: str, keep: str = ".*_foot") -> str:
    root = ET.fromstring(urdf_xml)
    links = {l.get("name"): l for l in root.findall("link")}
    joints = root.findall("joint")
    inertials = {n: _inertial(l) for n, l in links.items()}

    def merge(joint):
        child, parent = joint.find("child").get("link"), joint.find("parent").get("link")
        R, p = _origin(joint)
        for c in links[child].findall("collision"):
            Rc, pc = _origin(c)
            _set_origin(c, R @ Rc, R @ pc + p)
            links[parent].append(c)
        m1, c1, I1 = inertials[parent]
        m2, c2, I2 = inertials[child]
        c2, I2 = R @ c2 + p, R @ I2 @ R.T
        m = m1 + m2
        if m > 0.0:
            c = (m1 * c1 + m2 * c2) / m
            inertials[parent] = (m, c, I1 + m1 * _steiner(c1 - c) + I2 + m2 * _steiner(c2 - c))
        # joints that hung on the child now hang on the parent
        for j in joints:
            if j.find("parent").get("link") == child:
                Rj, pj = _origin(j)
                _set_origin(j, R @ Rj, R @ pj + p)
                j.find("parent").set("link", parent)
        root.remove(links.pop(child))
        root.remove(joint)
        joints.remove(joint)

    while True:
        fixed = [j for j in joints if j.get("type") == "fixed"
                 and not re.fullmatch(keep, j.find("child").get("link"))]
        if not fixed:
            break
        merge(fixed[0])

    for name, link in links.items():
        m, c, I = inertials[name]
        if m <= 0.0:
            raise ValueError(f"link {name} has no mass, not even with its fixed children")
        for tag in ("inertial", "visual"):
            for e in link.findall(tag):
                link.remove(e)
        e = ET.Element("inertial")
        _set_origin(e, np.eye(3), c)
        ET.SubElement(e, "mass", value=f"{m:.9g}")
        ET.SubElement(e, "inertia", **{k: f"{I[a, b]:.9g}" for k, a, b in (
            ("ixx", 0, 0), ("ixy", 0, 1), ("ixz", 0, 2), ("iyy", 1, 1), ("iyz", 1, 2),
            ("izz", 2, 2))})
        link.insert(0, e)
        for c in link.findall("collision"):
            v = ET.SubElement(link, "visual")
            v.extend(ET.fromstring(ET.tostring(x)) for x in c
                     if x.tag in ("origin", "geometry"))
    return ET.tostring(root, encoding="unicode")


def simulation_urdf(urdf_path: str, keep: str = ".*_foot") -> str:
    """Writes the converted URDF to a temporary folder and returns its path."""
    with open(urdf_path, encoding="utf-8") as f:
        xml = convert(f.read(), keep)
    digest = hashlib.md5(xml.encode()).hexdigest()[:12]
    folder = os.path.join(tempfile.gettempdir(), f"sim_urdf_{os.getuid()}_{digest}")
    os.makedirs(folder, exist_ok=True)
    path = os.path.join(folder, os.path.basename(urdf_path))
    tmp = f"{path}.{os.getpid()}"
    with open(tmp, "w", encoding="utf-8") as f:
        f.write(xml)
    os.replace(tmp, path)  # atomic: several processes may start at once
    return path
