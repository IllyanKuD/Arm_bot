"""
Test de la simulation dans SOFA, sans fenêtre. À lancer après l'installation :
    py -3.12 test_headless.py

Vérifie que : SofaPython3 se charge, la scène se crée, les 17 meshes sont lus,
SOFA place chaque mesh au bon endroit (RigidMapping) et le bras bouge.
"""
import os
import sys

import numpy as np

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, BASE_DIR)


def quat_to_R(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def main():
    print("1. Import de SOFA ...", end=" ", flush=True)
    try:
        import Sofa
        import Sofa.Core
        import Sofa.Simulation
    except ImportError as e:
        print("ECHEC")
        print(f"   {e}\n   -> Vérifier SOFA_ROOT, PYTHONPATH et que vous utilisez Python 3.12 "
              "(voir README_WINDOWS.md).")
        return 1
    print("OK")

    from so101_scene import createScene
    from so101_kinematics import LINKS, LINK_VISUALS

    print("2. Création de la scène ...", end=" ", flush=True)
    root = Sofa.Core.Node("root")
    createScene(root, "demo")
    Sofa.Simulation.init(root)
    print("OK")

    def parts():
        robot = root.getChild("SO101")
        for link in LINKS:
            node = robot.getChild(link)
            for i in range(len(LINK_VISUALS[link])):
                part = node.getChild(f"mesh{i}")
                visu = part.getChild("visu")
                yield (f"{link}/mesh{i}", part.getObject("dof"),
                       visu.getObject("loader"), visu.getObject("visual"))

    print("3. Lecture des meshes ...", end=" ", flush=True)
    n_vertices = 0
    for name, dof, loader, visual in parts():
        nv = len(loader.position.value)
        if nv == 0:
            print(f"ECHEC : {name} vide ({loader.filename.value})")
            return 1
        n_vertices += nv
    print(f"OK ({n_vertices} sommets)")

    p0 = np.array(root.getChild("SO101").getChild("gripper_link").getChild("mesh0")
                  .getObject("dof").position.value[0][:3])
    dt = float(root.dt.value)
    for _ in range(100):                    # 2 secondes de simulation
        Sofa.Simulation.animate(root, dt)

    print("4. Placement des meshes par SOFA ...", end=" ", flush=True)
    worst = 0.0
    for name, dof, loader, visual in parts():
        pose = np.array(dof.position.value[0])
        local = np.array(loader.position.value)
        expected = local @ quat_to_R(pose[3:]).T + pose[:3]
        got = np.array(visual.position.value)
        err = max(np.abs(expected.min(0) - got.min(0)).max(), np.abs(expected.max(0) - got.max(0)).max())
        worst = max(worst, err)
        if err > 2e-3:
            print(f"ECHEC : {name} décalé de {err * 1000:.1f} mm")
            return 1
    print(f"OK (écart max {worst * 1000:.2f} mm)")

    p1 = np.array(root.getChild("SO101").getChild("gripper_link").getChild("mesh0")
                  .getObject("dof").position.value[0][:3])
    moved = np.linalg.norm(p1 - p0)
    print(f"5. Mouvement : la pince s'est déplacée de {moved * 100:.1f} cm en 2 s ...",
          "OK" if moved > 0.01 else "ECHEC")
    if moved <= 0.01:
        return 1
    print("\nTout fonctionne. Fenêtre 3D : .\\run_simulation.ps1 (Windows) ou ./run_simulation.sh (Linux)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
