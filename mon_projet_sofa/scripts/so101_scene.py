"""
Simulation SOFA du bras SO-ARM101.

Lancement recommandé (PowerShell, dossier mon_projet_sofa) : .\run_simulation.ps1 [mode]
(il utilise runSofa ; le lancement direct par Python ci-dessous peut afficher une vue vide)

Lancer (PowerShell, depuis le dossier scripts) :
    python so101_scene.py              # mode démo : le bras enchaîne des mouvements tout seul
    python so101_scene.py angles       # suit les consignes de angles.txt (servo en position)
    python so101_scene.py torques      # applique les couples de torques.txt
    python so101_scene.py kinematic    # affiche directement angles.txt (pas de physique)
ou avec runSofa :
    $env:SO101_MODE="angles"; runSofa -l SofaPython3 so101_scene.py

La physique (gravité, inerties, servos STS3215) est calculée en Python dans
so101_dynamics.py ; SOFA sert au rendu 3D et à la boucle de simulation.
"""
import math
import os
import sys
import time

import numpy as np
import Sofa
import Sofa.Core

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
if BASE_DIR not in sys.path:
    sys.path.insert(0, BASE_DIR)

from so101_kinematics import (SO101_DIR, LINKS, LINK_VISUALS, JOINT_ORDER,
                              link_transform_matrices, matrix_to_quat_xyzw, make_T)
from so101_dynamics import dynamics_step, LOWER, UPPER
from so101_io import VectorFile

ANGLES_FILE = os.path.join(BASE_DIR, "angles.txt")
TORQUES_FILE = os.path.join(BASE_DIR, "torques.txt")
MODES = ("demo", "angles", "torques", "kinematic")
SHOW_FRAMES = False     # True : repères colorés sur chaque pièce (diagnostic de l'affichage)
REAL_TIME = os.environ.get("SO101_REALTIME", "1") != "0"   # ralentit à la vitesse réelle
N = len(JOINT_ORDER)

# Séquence de la démo : (durée de la transition en s, angles en degrés)
# Les poses de prise ont été calculées par cinématique inverse : pince verticale,
# 3,5 cm au-dessus de la table, à 23 cm de la base (gauche : pan < 0, droite : pan > 0).
#        pan   lift  elbow  w_flex  w_roll  gripper
DEMO = [
    (2.0, [0,   -100,   90,    55,     0,     0]),   # position repliée (repos)
    (1.5, [0,      0,    0,     0,     0,    40]),   # milieu des courses, ouvre la pince
    (1.5, [-45,    7,  -11,    94,     0,    60]),   # au-dessus de l'objet (gauche)
    (1.0, [-45,  8.6,  6.2,  75.2,     0,    60]),   # descend
    (0.8, [-45,  8.6,  6.2,  75.2,     0,     0]),   # ferme la pince
    (1.0, [-45,    7,  -11,    94,     0,     0]),   # soulève
    (2.0, [45,     7,  -11,    94,    90,     0]),   # transporte à droite en tournant le poignet
    (1.0, [45,   8.6,  6.2,  75.2,     0,     0]),   # repose
    (0.8, [45,   8.6,  6.2,  75.2,     0,    60]),   # lâche
    (1.0, [45,     7,  -11,    94,     0,    60]),   # se dégage
    (1.5, [0,    -30,   20,    10,     0,    10]),
]


def demo_targets(t):
    """Consigne de la démo à l'instant t (interpolation douce entre les poses, en boucle)."""
    total = sum(d for d, _ in DEMO)
    t = t % total
    prev = np.radians(DEMO[-1][1])
    for dur, pose in DEMO:
        pose = np.radians(pose)
        if t <= dur:
            s = 0.5 - 0.5 * math.cos(math.pi * t / dur)
            return (prev + s * (pose - prev)).tolist()
        t -= dur
        prev = pose
    return prev.tolist()


def get_mode():
    for arg in sys.argv[1:]:
        if arg.lower() in MODES:
            return arg.lower()
    mode = os.environ.get("SO101_MODE", "demo").strip().lower()
    if mode not in MODES:
        print(f"[SO101] Mode inconnu '{mode}', modes possibles : {MODES}. Mode démo utilisé.")
        mode = "demo"
    return mode


# SOFA affiche par défaut avec l'axe Y vers le haut, le URDF a Z vers le haut :
# on tourne uniquement l'AFFICHAGE de -90° autour de X : (x, y, z) -> (x, z, -y).
# La physique (so101_dynamics) reste dans le repère du URDF.
DISPLAY_T = np.array([[1.0, 0, 0, 0], [0, 0, 1, 0], [0, -1, 0, 0], [0, 0, 0, 1]])

# Repère de chaque mesh par rapport à son lien (constant)
VISUAL_T = {link: [make_T(v["xyz"], v["rpy"]) for v in LINK_VISUALS[link]] for link in LINKS}


def mesh_world_poses(angles):
    """{lien: [pose Rigid3 [x,y,z,qx,qy,qz,qw] de chaque mesh]} dans le repère monde."""
    mats = link_transform_matrices(angles)
    poses = {}
    for link in LINKS:
        poses[link] = []
        for T_vis in VISUAL_T[link]:
            T = DISPLAY_T @ mats[link] @ T_vis
            poses[link].append([float(v) for v in T[:3, 3]] + matrix_to_quat_xyzw(T[:3, :3]))
    return poses


class SO101Controller(Sofa.Core.Controller):
    def __init__(self, mo_by_link, mode, *args, **kwargs):
        Sofa.Core.Controller.__init__(self, *args, **kwargs)
        self.listening = True
        self.mo_by_link = mo_by_link
        self.mode = mode
        self.time = 0.0
        self.angles = demo_targets(0.0) if mode == "demo" else [0.0] * N
        self.angvels = [0.0] * N
        self.angles_file = VectorFile(ANGLES_FILE, N, [0.0] * N)
        self.torques_file = VectorFile(TORQUES_FILE, N, [0.0] * N)
        self._next_print = 0.0
        self._wall0 = None
        self.apply_visual(self.angles)
        print(f"[SO101] Mode : {mode}")
        if mode in ("angles", "kinematic"):
            print(f"[SO101] Consignes lues dans {ANGLES_FILE}")
        elif mode == "torques":
            print(f"[SO101] Couples lus dans {TORQUES_FILE}")

    def apply_visual(self, angles):
        poses = mesh_world_poses(angles)
        for link, mos in self.mo_by_link.items():
            for mo, pose in zip(mos, poses[link]):
                with mo.position.writeable() as pos:
                    pos[0] = pose

    def step(self, dt):
        """Un pas de simulation (séparé de l'évènement SOFA pour pouvoir le tester)."""
        self.time += dt
        targets, torques = None, None
        if self.mode == "demo":
            targets = demo_targets(self.time)
        elif self.mode == "angles":
            targets = self.angles_file.read()
        elif self.mode == "torques":
            torques = self.torques_file.read()
        elif self.mode == "kinematic":
            self.angles = np.clip(self.angles_file.read(), LOWER, UPPER).tolist()
            self.apply_visual(self.angles)
            return

        try:
            self.angles, self.angvels = dynamics_step(self.angles, self.angvels, torques, dt,
                                                      targets=targets)
        except FloatingPointError as e:
            print(f"[SO101] {e} -> remise à zéro")
            self.angles, self.angvels = [0.0] * N, [0.0] * N
        self.apply_visual(self.angles)

        if self.time >= self._next_print:
            self._next_print = self.time + 1.0
            deg = " ".join(f"{math.degrees(a):7.1f}" for a in self.angles)
            print(f"[SO101] t={self.time:6.2f}s  angles (deg) : {deg}")

    def onAnimateBeginEvent(self, event):
        self.step(float(self.getContext().getDt()))
        if REAL_TIME:
            # runSofa calcule aussi vite que possible : on attend pour rester en temps réel
            now = time.perf_counter()
            if self._wall0 is None:
                self._wall0 = now - self.time
            ahead = self.time - (now - self._wall0)
            if ahead > 0:
                time.sleep(min(ahead, 0.1))
            elif ahead < -0.5:          # trop en retard (pause, PC lent) : on se recale
                self._wall0 = now - self.time


def createScene(root, mode=None):
    mode = mode or get_mode()
    root.gravity = [0, 0, -9.81]   # info seulement : la gravité est appliquée par so101_dynamics
    root.dt = 0.02
    root.animate = True            # démarre directement (sinon bouton ▶ / touche Espace)

    for p in ["Sofa.Component.StateContainer", "Sofa.Component.IO.Mesh",
              "Sofa.Component.Mapping.NonLinear", "Sofa.GL.Component.Rendering3D",
              "Sofa.Component.Visual", "Sofa.Component.Setting",
              "Sofa.GL.Component.Shader"]:
        root.addObject("RequiredPlugin", name=p, pluginName=p)

    root.addObject("DefaultAnimationLoop")
    root.addObject("DefaultVisualManagerLoop")
    # showBehaviorModels : affiche un petit repère (axes rouge/vert/bleu) sur chaque pièce.
    # Mettre SHOW_FRAMES = False pour les masquer.
    flags = "showVisualModels showBehaviorModels" if SHOW_FRAMES else "showVisualModels"
    root.addObject("VisualStyle", displayFlags=flags)
    root.addObject("BackgroundSetting", color=[0.93, 0.94, 0.96, 1])

    # Caméra : créée et cadrée automatiquement par SOFA.
    # Éclairage (repère d'affichage : Y vers le haut)
    root.addObject("LightManager")
    root.addObject("DirectionalLight", direction=[-0.4, -1.0, -0.6], color=[1, 1, 1, 1])
    root.addObject("DirectionalLight", direction=[0.6, -0.5, 0.8], color=[0.5, 0.5, 0.55, 1])
    root.addObject("DirectionalLight", direction=[0.0, 1.0, 0.0], color=[0.25, 0.25, 0.25, 1])

    # Sol (simple plaque visuelle à z = 0)
    floor = root.addChild("floor")
    floor.addObject("OglModel", name="visual",
                    position=[(DISPLAY_T[:3, :3] @ p).tolist() for p in
                              ([-0.3, -0.4, -0.001], [0.6, -0.4, -0.001], [0.6, 0.4, -0.001], [-0.3, 0.4, -0.001])],
                    triangles=[[0, 1, 2], [0, 2, 3]], color=[0.78, 0.79, 0.82, 1])

    poses0 = mesh_world_poses([0.0] * N)
    mo_by_link = {}
    robot = root.addChild("SO101")
    for link in LINKS:
        link_node = robot.addChild(link)
        mo_by_link[link] = []
        for i, vis in enumerate(LINK_VISUALS[link]):
            part = link_node.addChild(f"mesh{i}")
            mo = part.addObject("MechanicalObject", template="Rigid3d", name="dof",
                                position=[poses0[link][i]], showObject=SHOW_FRAMES,
                                showObjectScale=0.02)
            mo_by_link[link].append(mo)

            mesh_path = os.path.join(SO101_DIR, vis["mesh"])
            if not os.path.isfile(mesh_path):
                raise FileNotFoundError(f"Mesh introuvable : {mesh_path}")
            visu = part.addChild("visu")
            visu.addObject("MeshSTLLoader", name="loader", filename=mesh_path)
            visu.addObject("OglModel", name="visual", src="@loader", color=list(vis["rgba"]))
            # globalToLocalCoords=False : les sommets du STL sont exprimés dans le repère du mesh
            # (c'était la cause des pièces mal placées dans l'ancienne version)
            visu.addObject("RigidMapping", template="Rigid3d,Vec3d", input="@../dof",
                           output="@visual", globalToLocalCoords=False)

    root.addObject(SO101Controller(mo_by_link, mode, name="SO101Controller"))
    return root


def main():
    import Sofa.Simulation
    import Sofa.Gui
    import SofaRuntime

    root = Sofa.Core.Node("root")
    createScene(root)
    Sofa.Simulation.init(root)

    gui = "imgui"
    try:
        SofaRuntime.importPlugin("SofaImGui")
    except Exception:
        gui = "glfw"
    try:
        SofaRuntime.importPlugin("SofaGLFW")
    except Exception:
        pass
    supported = Sofa.Gui.GUIManager.ListSupportedGUI(",")
    if gui not in supported.split(","):
        gui = "glfw" if "glfw" in supported else ""
    print(f"[SO101] Interfaces disponibles : {supported} -> utilisation de '{gui}'")

    Sofa.Gui.GUIManager.Init("SO101", gui)
    Sofa.Gui.GUIManager.createGUI(root, __file__)
    Sofa.Gui.GUIManager.SetDimension(1280, 860)
    Sofa.Gui.GUIManager.MainLoop(root)
    Sofa.Gui.GUIManager.closeGUI()


if __name__ == "__main__":
    main()
