"""
Échange de consignes avec la simulation via de petits fichiers texte.

Format d'un fichier (angles.txt ou torques.txt) : 6 nombres séparés par des espaces,
virgules ou retours à la ligne, dans l'ordre :
    shoulder_pan shoulder_lift elbow_flex wrist_flex wrist_roll gripper
Pour angles.txt, on peut commencer par le mot « deg » pour donner des degrés
(par défaut : radians). Les lignes commençant par # sont ignorées.
"""
import math
import os
import time


def parse_values(text, n):
    tokens = []
    for line in text.splitlines():
        line = line.split("#", 1)[0]
        tokens += line.replace(",", " ").replace(";", " ").split()
    degrees = False
    if tokens and tokens[0].lower() in ("deg", "degrees", "degres", "rad", "radians"):
        degrees = tokens.pop(0).lower().startswith("deg")
    values = [float(t) for t in tokens]
    if len(values) != n:
        raise ValueError(f"{n} valeurs attendues, {len(values)} trouvées")
    return [math.radians(v) for v in values] if degrees else values


class VectorFile:
    """Lecture tolérante : si le fichier est absent, en cours d'écriture (fréquent sous
    Windows) ou mal formé, on garde la dernière valeur valide au lieu de tout remettre à 0."""

    def __init__(self, path, n, default):
        self.path, self.n = path, n
        self.value = list(default)
        self._mtime = None
        self.error = None

    def read(self):
        try:
            mtime = os.path.getmtime(self.path)
            if mtime == self._mtime:
                return self.value
            with open(self.path, "r", encoding="utf-8-sig") as f:
                self.value = parse_values(f.read(), self.n)
            self._mtime = mtime
            self.error = None
        except FileNotFoundError:
            self.error = "absent"
        except (OSError, ValueError) as e:     # fichier verrouillé / à moitié écrit
            self.error = str(e)
        return self.value


def write_values(path, values, degrees=False, retries=20):
    """Écriture atomique (fichier temporaire + remplacement), avec ré-essais sous Windows
    si la simulation est justement en train de lire le fichier."""
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        f.write(("deg " if degrees else "") + " ".join(f"{v:.6f}" for v in values) + "\n")
    for i in range(retries):
        try:
            os.replace(tmp, path)
            return
        except PermissionError:
            time.sleep(0.01)
    raise PermissionError(f"Impossible d'écrire {path} (fichier verrouillé ?)")
