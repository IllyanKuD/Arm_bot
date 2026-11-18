"""
Cinématique du bras SO-ARM101, lue directement depuis le URDF.

Ce module ne dépend PAS de SOFA (uniquement numpy + la bibliothèque standard),
ce qui permet de le tester et de l'utiliser hors simulation.

Ce qu'il expose :
    make_T(xyz, rpy)               -> matrice homogène 4x4 (convention URDF)
    JOINTS, JOINT_ORDER            -> chaîne série base -> mors mobile
    LINKS                          -> liste des liens (base_link compris)
    LINK_VISUALS                   -> {lien: [ {mesh, xyz, rpy, rgba}, ... ]}
    INERTIALS                      -> {lien: {mass, com, I}}
    link_transform_matrices(q)     -> {lien: T_monde_lien (4x4)}
    end_effector_pose(q)           -> T_monde_pince (gripper_frame_link)
    matrix_to_quat_xyzw(R)         -> quaternion [x, y, z, w] (format SOFA Rigid3d)
"""
import os
import xml.etree.ElementTree as ET

import numpy as np

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
SO101_DIR = os.path.normpath(os.path.join(BASE_DIR, "..", "SO101"))
URDF_PATH = os.path.join(SO101_DIR, "so101_new_calib.urdf")


# --------------------------------------------------------------------------- #
#  Outils mathématiques
# --------------------------------------------------------------------------- #
def rpy_to_matrix(rpy):
    """Convention URDF : R = Rz(yaw) @ Ry(pitch) @ Rx(roll)."""
    r, p, y = rpy
    cr, sr = np.cos(r), np.sin(r)
    cp, sp = np.cos(p), np.sin(p)
    cy, sy = np.cos(y), np.sin(y)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp,     cp * sr,                cp * cr],
    ])


def axis_angle_matrix(axis, angle):
    """Rotation d'angle `angle` autour de l'axe unitaire `axis` (Rodrigues)."""
    a = np.asarray(axis, dtype=float)
    a = a / np.linalg.norm(a)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + np.sin(angle) * K + (1 - np.cos(angle)) * (K @ K)


def make_T(xyz, rpy):
    T = np.eye(4)
    T[:3, :3] = rpy_to_matrix(rpy)
    T[:3, 3] = xyz
    return T


def matrix_to_quat_xyzw(R):
    """Matrice de rotation 3x3 -> quaternion [x, y, z, w] (méthode de Shepperd, robuste)."""
    R = np.asarray(R, dtype=float)
    tr = R[0, 0] + R[1, 1] + R[2, 2]
    if tr > 0:
        s = 2.0 * np.sqrt(tr + 1.0)
        w = 0.25 * s
        x = (R[2, 1] - R[1, 2]) / s
        y = (R[0, 2] - R[2, 0]) / s
        z = (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = 2.0 * np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2])
        w = (R[2, 1] - R[1, 2]) / s
        x = 0.25 * s
        y = (R[0, 1] + R[1, 0]) / s
        z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = 2.0 * np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2])
        w = (R[0, 2] - R[2, 0]) / s
        x = (R[0, 1] + R[1, 0]) / s
        y = 0.25 * s
        z = (R[1, 2] + R[2, 1]) / s
    else:
        s = 2.0 * np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1])
        w = (R[1, 0] - R[0, 1]) / s
        x = (R[0, 2] + R[2, 0]) / s
        y = (R[1, 2] + R[2, 1]) / s
        z = 0.25 * s
    q = np.array([x, y, z, w])
    q /= np.linalg.norm(q)
    return [float(v) for v in q]


# --------------------------------------------------------------------------- #
#  Lecture du URDF
# --------------------------------------------------------------------------- #
def _floats(text, default):
    return [float(v) for v in text.split()] if text else list(default)


def _origin(elem):
    o = elem.find("origin") if elem is not None else None
    if o is None:
        return [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]
    return _floats(o.get("xyz"), [0, 0, 0]), _floats(o.get("rpy"), [0, 0, 0])


def load_urdf(path=URDF_PATH):
    if not os.path.isfile(path):
        raise FileNotFoundError(
            f"URDF introuvable : {path}\n"
            "Le dossier SO101 doit être à côté du dossier scripts (mon_projet_sofa/SO101).")
    root = ET.parse(path).getroot()

    materials = {}
    for m in root.findall("material"):
        c = m.find("color")
        if c is not None:
            materials[m.get("name")] = _floats(c.get("rgba"), [0.7, 0.7, 0.7, 1])

    links, visuals, inertials = [], {}, {}
    for link in root.findall("link"):
        name = link.get("name")
        links.append(name)
        visuals[name] = []
        for v in link.findall("visual"):
            mesh = v.find("geometry/mesh")
            if mesh is None:
                continue
            xyz, rpy = _origin(v)
            mat = v.find("material")
            rgba = [0.7, 0.7, 0.7, 1.0]
            if mat is not None:
                c = mat.find("color")
                rgba = _floats(c.get("rgba"), rgba) if c is not None else materials.get(mat.get("name"), rgba)
            # chemins relatifs au URDF, normalisés pour Windows comme pour Linux
            rel = mesh.get("filename").replace("package://", "")
            visuals[name].append(dict(mesh=os.path.normpath(rel), xyz=xyz, rpy=rpy, rgba=rgba))
        inert = link.find("inertial")
        if inert is not None:
            com, _ = _origin(inert)
            i = inert.find("inertia").attrib
            I = np.array([[float(i["ixx"]), float(i["ixy"]), float(i["ixz"])],
                          [float(i["ixy"]), float(i["iyy"]), float(i["iyz"])],
                          [float(i["ixz"]), float(i["iyz"]), float(i["izz"])]])
            inertials[name] = dict(mass=float(inert.find("mass").get("value")),
                                   com=np.array(com), I=I)

    joints = {}
    for j in root.findall("joint"):
        xyz, rpy = _origin(j)
        lim = j.find("limit")
        joints[j.get("name")] = dict(
            name=j.get("name"), type=j.get("type"),
            parent=j.find("parent").get("link"), child=j.find("child").get("link"),
            xyz=xyz, rpy=rpy,
            axis=_floats(j.find("axis").get("xyz") if j.find("axis") is not None else None, [0, 0, 1]),
            lower=float(lim.get("lower")) if lim is not None else 0.0,
            upper=float(lim.get("upper")) if lim is not None else 0.0,
            effort=float(lim.get("effort")) if lim is not None else 0.0,
            velocity=float(lim.get("velocity")) if lim is not None else 0.0,
        )
    return links, visuals, inertials, joints


_LINKS_ALL, LINK_VISUALS, INERTIALS, _JOINTS_ALL = load_urdf()

# Chaîne série : on part du lien racine et on suit les articulations rotoïdes
_children = {j["child"] for j in _JOINTS_ALL.values()}
BASE_LINK = next(l for l in _LINKS_ALL if l not in _children)

JOINTS = []
_cur = BASE_LINK
while True:
    nxt = [j for j in _JOINTS_ALL.values() if j["parent"] == _cur and j["type"] == "revolute"]
    if not nxt:
        break
    JOINTS.append(nxt[0])
    _cur = nxt[0]["child"]

JOINT_ORDER = [j["name"] for j in JOINTS]
LINKS = [BASE_LINK] + [j["child"] for j in JOINTS]

# Repère de la pince (articulation fixe gripper_frame_joint), utile pour le point outil
_tip = [j for j in _JOINTS_ALL.values() if j["type"] == "fixed" and j["child"] == "gripper_frame_link"]
TIP_PARENT = _tip[0]["parent"] if _tip else LINKS[-1]
TIP_T = make_T(_tip[0]["xyz"], _tip[0]["rpy"]) if _tip else np.eye(4)

# Matrices d'origine pré-calculées (optimisation : la boucle physique les appelle souvent)
_JOINT_ORIGIN_T = [make_T(j["xyz"], j["rpy"]) for j in JOINTS]
_JOINT_AXIS = [np.asarray(j["axis"], dtype=float) / np.linalg.norm(j["axis"]) for j in JOINTS]


def forward_kinematics(angles):
    """Renvoie (pivots[N,3], axes[N,3], {lien: T_monde_lien}) pour les angles donnés (rad)."""
    n = len(JOINTS)
    if len(angles) != n:
        raise ValueError(f"{n} angles attendus ({', '.join(JOINT_ORDER)}), reçu {len(angles)}")
    T = np.eye(4)
    pivots = np.zeros((n, 3))
    axes = np.zeros((n, 3))
    links = {BASE_LINK: T.copy()}
    for i in range(n):
        T_pivot = T @ _JOINT_ORIGIN_T[i]
        pivots[i] = T_pivot[:3, 3]
        axes[i] = T_pivot[:3, :3] @ _JOINT_AXIS[i]
        T_rot = np.eye(4)
        T_rot[:3, :3] = axis_angle_matrix(_JOINT_AXIS[i], angles[i])
        T = T_pivot @ T_rot
        links[JOINTS[i]["child"]] = T
    return pivots, axes, links


def link_transform_matrices(angles):
    return forward_kinematics(angles)[2]


def end_effector_pose(angles):
    return link_transform_matrices(angles)[TIP_PARENT] @ TIP_T


if __name__ == "__main__":
    np.set_printoptions(precision=4, suppress=True)
    print("Articulations :", JOINT_ORDER)
    print("Liens         :", LINKS)
    for l in LINKS:
        print(f"  {l:28s} {len(LINK_VISUALS[l])} mesh(es)")
    print("Pince à q=0   :", end_effector_pose([0.0] * len(JOINTS))[:3, 3])
