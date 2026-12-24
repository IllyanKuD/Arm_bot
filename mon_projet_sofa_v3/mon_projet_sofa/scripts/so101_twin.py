"""
Outils communs du jumeau numérique (bras réel <-> simulation SOFA).

Uniquement la bibliothèque standard de Python : ce module est importé à la fois
par le pont côté robot (environnement LeRobot), par la scène SOFA et par l'analyse.

  * Conversion des valeurs LeRobot (degrés, 0 = milieu de course ; pince 0..100)
    vers les angles du URDF (radians), réglable dans twin_config.json.
  * Envoi / réception des états par UDP (même PC ou deux PC sur le même réseau).
  * Enregistrement CSV d'une session.
"""
import csv
import json
import math
import os
import socket
import time

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
CONFIG_FILE = os.path.join(BASE_DIR, "twin_config.json")
DEFAULT_PORT = 5005

JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
ARM_JOINTS = JOINTS[:5]

# Butées du URDF (degrés), pour la pince et pour borner les valeurs affichées
URDF_LIMITS_DEG = {
    "shoulder_pan": (-110.0, 110.0), "shoulder_lift": (-100.0, 100.0),
    "elbow_flex": (-96.8, 96.8), "wrist_flex": (-95.0, 95.0),
    "wrist_roll": (-157.2, 162.8), "gripper": (-10.0, 100.0),
}

DEFAULT_CONFIG = {
    "_aide": ("sign : 1 ou -1 si l'articulation simulée tourne dans le mauvais sens ; "
              "offset_deg : décalage ajouté (degrés) ; pince : 0..100 LeRobot -> degrés URDF. "
              "Le fichier est relu automatiquement pendant que le pont tourne."),
    "joints": {j: {"sign": 1, "offset_deg": 0.0} for j in ARM_JOINTS},
    "gripper": {"deg_at_0": 0.0, "deg_at_100": 100.0},
    # Numéros de série USB (vérifiés sur votre installation le 24/12/2026 :
    # le port 5C93131519 réagit quand on bouge le follower)
    "ports": {"leader_serial": "5C94084275", "follower_serial": "5C93131519"},
}


# --------------------------------------------------------------------------- #
#  Configuration de la conversion
# --------------------------------------------------------------------------- #
class TwinConfig:
    def __init__(self, path=CONFIG_FILE):
        self.path = path
        self._mtime = None
        self.data = json.loads(json.dumps(DEFAULT_CONFIG))
        if not os.path.isfile(path):
            self.save()
        self.reload(force=True)

    def reload(self, force=False):
        """Relit le fichier s'il a changé. Renvoie True si la configuration a changé."""
        try:
            mtime = os.path.getmtime(self.path)
            if not force and mtime == self._mtime:
                return False
            with open(self.path, encoding="utf-8") as f:
                data = json.load(f)
            merged = json.loads(json.dumps(DEFAULT_CONFIG))
            for j in ARM_JOINTS:
                merged["joints"][j].update(data.get("joints", {}).get(j, {}))
            merged["gripper"].update(data.get("gripper", {}))
            merged["ports"].update(data.get("ports", {}))
            self.data = merged
            self._mtime = mtime
            return True
        except (OSError, ValueError) as e:
            print(f"[twin] twin_config.json illisible ({e}) : configuration précédente conservée")
            return False

    def save(self):
        with open(self.path, "w", encoding="utf-8") as f:
            json.dump(self.data, f, indent=2, ensure_ascii=False)
        self._mtime = os.path.getmtime(self.path)

    def swap_ports(self):
        p = self.data["ports"]
        p["leader_serial"], p["follower_serial"] = p["follower_serial"], p["leader_serial"]
        self.save()
        return p

    def set_joint(self, joint, sign, offset_deg):
        self.data["joints"][joint] = {"sign": int(sign), "offset_deg": round(float(offset_deg), 2)}
        self.save()

    def set_gripper(self, deg_at_0, deg_at_100):
        self.data["gripper"] = {"deg_at_0": round(float(deg_at_0), 2), "deg_at_100": round(float(deg_at_100), 2)}
        self.save()

    def flip(self, joint):
        if joint not in ARM_JOINTS:
            raise ValueError(f"articulation inconnue '{joint}' ; possibles : {', '.join(ARM_JOINTS)}")
        self.data["joints"][joint]["sign"] = -int(self.data["joints"][joint]["sign"])
        self.save()
        return self.data["joints"][joint]["sign"]

    # LeRobot {"shoulder_pan.pos": deg, ..., "gripper.pos": 0..100} -> URDF [rad x6]
    def lerobot_to_urdf(self, values):
        out = []
        for j in ARM_JOINTS:
            c = self.data["joints"][j]
            out.append(math.radians(c["sign"] * float(values[f"{j}.pos"]) + c["offset_deg"]))
        g = self.data["gripper"]
        pct = float(values["gripper.pos"])
        out.append(math.radians(g["deg_at_0"] + (g["deg_at_100"] - g["deg_at_0"]) * pct / 100.0))
        return out

    # URDF [rad x6] -> LeRobot {"name.pos": ...} (pour renvoyer une trajectoire au vrai bras)
    def urdf_to_lerobot(self, q):
        out = {}
        for j, a in zip(ARM_JOINTS, q[:5]):
            c = self.data["joints"][j]
            out[f"{j}.pos"] = (math.degrees(a) - c["offset_deg"]) / c["sign"]
        g = self.data["gripper"]
        span = g["deg_at_100"] - g["deg_at_0"]
        out["gripper.pos"] = (math.degrees(q[5]) - g["deg_at_0"]) * 100.0 / span
        return out


# --------------------------------------------------------------------------- #
#  Transport UDP
# --------------------------------------------------------------------------- #
class TwinSender:
    """Envoie {"t", "seq", "target", "measured"} (angles URDF en radians) à la scène SOFA."""

    def __init__(self, host="127.0.0.1", port=DEFAULT_PORT):
        self.addr = (host, int(port))
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.seq = 0

    def send(self, target=None, measured=None, t=None):
        self.seq += 1
        msg = {"t": time.time() if t is None else t, "seq": self.seq,
               "target": None if target is None else [round(float(v), 6) for v in target],
               "measured": None if measured is None else [round(float(v), 6) for v in measured]}
        try:
            self.sock.sendto(json.dumps(msg).encode(), self.addr)
        except OSError as e:           # réseau absent : on n'arrête pas le robot pour ça
            if self.seq % 100 == 1:
                print(f"[twin] envoi UDP impossible vers {self.addr} : {e}")

    def close(self):
        self.sock.close()


class TwinReceiver:
    """Côté SOFA : socket non bloquante, on ne garde que le message le plus récent."""

    def __init__(self, port=DEFAULT_PORT, host="0.0.0.0"):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind((host, int(port)))
        self.sock.setblocking(False)
        self.port = int(port)
        self.last = None
        self.last_wall = None
        self.count = 0

    def poll(self):
        """Lit tous les paquets en attente ; renvoie le dernier message valide (ou None)."""
        newest = None
        while True:
            try:
                data, _ = self.sock.recvfrom(65536)
            except (BlockingIOError, InterruptedError):
                break
            except OSError:
                break
            try:
                msg = json.loads(data.decode())
            except ValueError:
                continue
            if self.last is not None and msg.get("seq", 0) < self.last.get("seq", 0) \
                    and msg.get("seq", 0) > 5:
                continue               # paquet en retard (l'UDP ne garantit pas l'ordre)
            newest = msg
            self.count += 1
        if newest is not None:
            self.last = newest
            self.last_wall = time.time()
        return newest

    def age(self):
        return None if self.last_wall is None else time.time() - self.last_wall

    def close(self):
        self.sock.close()


# --------------------------------------------------------------------------- #
#  Enregistrement
# --------------------------------------------------------------------------- #
CSV_HEADER = (["t"] + [f"target_{j}" for j in JOINTS] + [f"measured_{j}" for j in JOINTS])


class TwinRecorder:
    """CSV : temps (s) puis consignes et mesures, en radians (convention URDF)."""

    def __init__(self, path):
        self.path = path
        self.f = open(path, "w", newline="", encoding="utf-8")
        self.w = csv.writer(self.f)
        self.w.writerow(CSV_HEADER)
        self.t0 = None
        self.rows = 0

    def write(self, t, target, measured):
        if self.t0 is None:
            self.t0 = t
        blank = [""] * len(JOINTS)
        self.w.writerow([f"{t - self.t0:.4f}"]
                        + ([f"{v:.6f}" for v in target] if target is not None else blank)
                        + ([f"{v:.6f}" for v in measured] if measured is not None else blank))
        self.rows += 1
        if self.rows % 50 == 0:
            self.f.flush()

    def close(self):
        self.f.close()


def load_recording(path):
    """Lit un CSV de session -> (t, target, measured) en listes ; valeurs manquantes = None."""
    t, target, measured = [], [], []
    with open(path, newline="", encoding="utf-8") as f:
        r = csv.reader(f)
        header = next(r)
        if header[:1] != ["t"]:
            raise ValueError(f"{path} n'est pas un enregistrement du jumeau")
        for row in r:
            if not row:
                continue
            t.append(float(row[0]))
            tg = row[1:7]
            ms = row[7:13]
            target.append([float(v) for v in tg] if all(tg) else None)
            measured.append([float(v) for v in ms] if all(ms) else None)
    return t, target, measured
