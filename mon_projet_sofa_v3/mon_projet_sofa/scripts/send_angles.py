"""
Envoie des consignes au bras simulé (à lancer dans un 2e terminal pendant la simulation).

Exemples (PowerShell, dans le dossier scripts) :
    py -3.12 send_angles.py 0 -45 60 30 0 20          # angles en degrés -> angles.txt
    py -3.12 send_angles.py --rad 0 -0.8 1 0.5 0 0.3  # angles en radians
    py -3.12 send_angles.py --torques 0.3 0 0 0 0 0   # couples en N.m -> torques.txt
    py -3.12 send_angles.py --wave                    # petite animation continue (Ctrl+C pour arrêter)

Ordre : shoulder_pan shoulder_lift elbow_flex wrist_flex wrist_roll gripper
"""
import math
import os
import sys
import time

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, BASE_DIR)
from so101_io import write_values

ANGLES_FILE = os.path.join(BASE_DIR, "angles.txt")
TORQUES_FILE = os.path.join(BASE_DIR, "torques.txt")


def main(argv):
    flags = {a for a in argv if a.startswith("--")}
    nums = [float(a) for a in argv if not a.startswith("--")]

    if "--wave" in flags:
        print("Animation envoyée dans angles.txt (lancer la scène en mode 'angles'). Ctrl+C pour arrêter.")
        t0 = time.time()
        try:
            while True:
                t = time.time() - t0
                q = [40 * math.sin(0.6 * t), -30 + 25 * math.sin(0.9 * t), 30 + 25 * math.sin(0.9 * t),
                     30 * math.sin(1.3 * t), 90 * math.sin(0.5 * t), 30 + 30 * math.sin(2.0 * t)]
                write_values(ANGLES_FILE, q, degrees=True)
                time.sleep(0.05)
        except KeyboardInterrupt:
            return 0

    if len(nums) != 6:
        print(__doc__)
        return 1
    if "--torques" in flags:
        write_values(TORQUES_FILE, nums)
        print(f"Couples (N.m) écrits dans {TORQUES_FILE} : {nums}")
    else:
        degrees = "--rad" not in flags
        write_values(ANGLES_FILE, nums, degrees=degrees)
        print(f"Consigne ({'deg' if degrees else 'rad'}) écrite dans {ANGLES_FILE} : {nums}")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
