"""
Simulation SOFA du bras SO-ARM101.

Lancement recommandé (PowerShell, dossier mon_projet_sofa) : .\run_simulation.ps1 [mode]
(il utilise runSofa ; le lancement direct par Python ci-dessous peut afficher une vue vide)

Lancer (PowerShell, depuis le dossier scripts) :
    python so101_scene.py              # mode démo : le bras enchaîne des mouvements tout seul
    python so101_scene.py angles       # suit les consignes de angles.txt (servo en position)
    python so101_scene.py torques      # applique les couples de torques.txt
    python so101_scene.py kinematic    # affiche directement angles.txt (pas de physique)
    python so101_scene.py twin         # jumeau numérique : reçoit le vrai bras via so101_bridge.py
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
from so101_twin import TwinReceiver, DEFAULT_PORT

ANGLES_FILE = os.path.join(BASE_DIR, "angles.txt")
TORQUES_FILE = os.path.join(BASE_DIR, "torques.txt")
MODES = ("demo", "angles", "torques", "kinematic", "twin")
UDP_PORT = int(os.environ.get("SO101_UDP_PORT", DEFAULT_PORT))
GHOST_COLOR = [0.25, 0.55, 1.0, 0.45]     # bras réel (mode twin) : bleu transparent
# Le bras réel (fantôme) est invisible (OglModel enable=False) tant qu'aucune mesure n'arrive.
# Il n'est jamais déplacé loin : SOFA cadre la vue sur toute la scène au démarrage.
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
    def __init__(self, mo_by_link, mode, *args, ghost_mos=None, ghost_visuals=None, **kwargs):
        Sofa.Core.Controller.__init__(self, *args, **kwargs)
        self.listening = True
        self.mo_by_link = mo_by_link
        self.ghost_mos = ghost_mos
        self.ghost_visuals = ghost_visuals or []
        self.ghost_shown = False
        self.receiver = None
        self.twin_target = None
        self.twin_measured = None
        self.twin_started = False
        self._err_max = [0.0] * N
        self.mode = mode
        self.time = 0.0
        self.angles = demo_targets(0.0) if mode == "demo" else [0.0] * N
        self.angvels = [0.0] * N
        self.angles_file = VectorFile(ANGLES_FILE, N, [0.0] * N)
        self.torques_file = VectorFile(TORQUES_FILE, N, [0.0] * N)
        self._next_print = 0.0
        self._wall0 = None
        self.apply_visual(self.angles)
        if ghost_mos is not None:
            self.apply_visual(self.angles, ghost_mos)
        print(f"[SO101] Mode : {mode}")
        if mode == "twin":
            self.receiver = TwinReceiver(UDP_PORT)
            print(f"[SO101] Jumeau : en écoute UDP sur le port {UDP_PORT}. Lancez so101_bridge.py "
                  "(jaune = simulation, bleu = bras réel)")
        if mode in ("angles", "kinematic"):
            print(f"[SO101] Consignes lues dans {ANGLES_FILE}")
        elif mode == "torques":
            print(f"[SO101] Couples lus dans {TORQUES_FILE}")

    def apply_visual(self, angles, mo_by_link=None, offset=None):
        poses = mesh_world_poses(angles)
        for link, mos in (mo_by_link or self.mo_by_link).items():
            for mo, pose in zip(mos, poses[link]):
                if offset is not None:
                    pose = [pose[0] + offset[0], pose[1] + offset[1], pose[2] + offset[2]] + pose[3:]
                with mo.position.writeable() as pos:
                    pos[0] = pose

    def show_ghost(self, visible):
        self.ghost_shown = visible
        for v in self.ghost_visuals:
            try:
                v.enable.value = bool(visible)
            except AttributeError:
                pass
        if visible:
            print("[SO101] Jumeau : mesures du follower reçues, bras réel (bleu) affiché")

    def twin_step(self, dt):
        """Mode jumeau : consignes et mesures reçues du pont (angles URDF, radians)."""
        msg = self.receiver.poll()
        if msg is not None:
            if msg.get("target") is not None:
                self.twin_target = msg["target"]
            if msg.get("measured") is not None:
                self.twin_measured = msg["measured"]
            if not self.twin_started:
                # départ sans à-coup : la simulation part de la pose du vrai bras
                start = self.twin_measured or self.twin_target
                self.angles, self.angvels = list(start), [0.0] * N
                self.twin_started = True
                print("[SO101] Jumeau : premières données reçues")
        if self.ghost_mos is not None:
            if self.twin_measured is not None:
                if not self.ghost_shown:
                    self.show_ghost(True)
                self.apply_visual(self.twin_measured, self.ghost_mos)

        if self.twin_target is not None and self.twin_measured is not None:
            err = [abs(a - b) for a, b in zip(self.angles, self.twin_measured)]
            self._err_max = [max(e, m) for e, m in zip(err, self._err_max)]
        return self.twin_target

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
        elif self.mode == "twin":
            targets = self.twin_step(dt)
            if targets is None:                       # rien reçu : le bras simulé ne bouge pas
                if self.time >= self._next_print:
                    self._next_print = self.time + 2.0
                    print(f"[SO101] Jumeau : en attente du pont (port UDP {UDP_PORT})...")
                return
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
        if self.ghost_mos is not None and not self.ghost_shown:
            self.apply_visual(self.angles, self.ghost_mos)   # invisible, collé au bras simulé

        if self.time >= self._next_print:
            self._next_print = self.time + 1.0
            deg = " ".join(f"{math.degrees(a):7.1f}" for a in self.angles)
            print(f"[SO101] t={self.time:6.2f}s  angles (deg) : {deg}")
            if self.mode == "twin":
                age = self.receiver.age()
                if self.twin_measured is not None:
                    err = " ".join(f"{math.degrees(e):7.1f}" for e in self._err_max)
                    print(f"[SO101]   écart max simu/réel sur 1 s (deg) : {err}")
                    self._err_max = [0.0] * N
                if age is not None and age > 1.0:
                    print(f"[SO101]   plus de données du pont depuis {age:.0f} s")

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

    # Caméra (repère d'affichage : Y vers le haut) : de face, à droite, légèrement au-dessus.
    # SOFA calcule l'orientation à partir de lookAt. Sans caméra, SOFA cadrerait toute la scène,
    # y compris le bras réel caché sous le sol en mode twin.
    root.addObject("InteractiveCamera", name="camera", position=[0.68, 0.41, 0.44],
                   lookAt=[0.23, 0.18, 0.0])
    # Éclairage (repère d'affichage : Y vers le haut)
    root.addObject("LightManager")
    root.addObject("DirectionalLight", direction=[-0.4, -1.0, -0.6], color=[1, 1, 1, 1])
    root.addObject("DirectionalLight", direction=[0.6, -0.5, 0.8], color=[0.5, 0.5, 0.55, 1])
    root.addObject("DirectionalLight", direction=[0.0, 1.0, 0.0], color=[0.25, 0.25, 0.25, 1])

    # Sol (simple plaque visuelle à z = 0)
    floor = root.addChild("floor")
    floor.addObject("OglModel", name="visual",
                    position=[(DISPLAY_T[:3, :3] @ p).tolist() for p in
                              ([-0.2, -0.3, -0.001], [0.45, -0.3, -0.001], [0.45, 0.3, -0.001], [-0.2, 0.3, -0.001])],
                    triangles=[[0, 1, 2], [0, 2, 3]], color=[0.78, 0.79, 0.82, 1])

    mo_by_link, _ = add_robot(root, "SO101")
    ghost_mos, ghost_visuals = (add_robot(root, "SO101_reel", color=GHOST_COLOR, enabled=False)
                                if mode == "twin" else (None, None))

    root.addObject(SO101Controller(mo_by_link, mode, name="SO101Controller",
                                   ghost_mos=ghost_mos, ghost_visuals=ghost_visuals))
    return root


def add_robot(root, name, color=None, enabled=True):
    """Ajoute un bras complet (17 pièces) ; renvoie ({lien: [MechanicalObject]}, [OglModel])."""
    poses0 = mesh_world_poses([0.0] * N)
    mo_by_link = {}
    visuals = []
    robot = root.addChild(name)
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
            visuals.append(visu.addObject("OglModel", name="visual", src="@loader",
                                          color=list(color or vis["rgba"]), enable=enabled))
            # globalToLocalCoords=False : les sommets du STL sont exprimés dans le repère du mesh
            # (c'était la cause des pièces mal placées dans l'ancienne version)
            visu.addObject("RigidMapping", template="Rigid3d,Vec3d", input="@../dof",
                           output="@visual", globalToLocalCoords=False)
    return mo_by_link, visuals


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
