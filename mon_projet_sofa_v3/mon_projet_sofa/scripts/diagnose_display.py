"""
Diagnostic de l'affichage X11 sous Linux (pourquoi la fenêtre SOFA ne s'ouvre pas).

    python3 diagnose_display.py           # rapport complet
    python3 diagnose_display.py --quick   # code de sortie 0 si le serveur X répond, 1 sinon

SOFA (SofaGLFW) ouvre ses fenêtres uniquement via X11. Sous Wayland (Fedora), c'est
Xwayland qui sert X11. Ce script teste la connexion au serveur X SANS pouvoir bloquer
(délais limités), contrairement à SOFA qui attend indéfiniment.
Uniquement la bibliothèque standard : fonctionne avec n'importe quel python3.
"""
import os
import re
import shutil
import socket
import subprocess
import sys

TIMEOUT = 4.0
# Demande d'ouverture de connexion X11 (little-endian, protocole 11.0, sans authentification)
X11_SETUP = b"l\x00" + (11).to_bytes(2, "little") + (0).to_bytes(2, "little") + b"\x00" * 6


def display_number(display):
    m = re.match(r"^(?:unix)?:(\d+)(?:\.\d+)?$", display or "")
    return int(m.group(1)) if m else None


def probe(address, label):
    """Renvoie (ok, message). ok=True si le serveur X a répondu (même par un refus d'accès)."""
    s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    s.settimeout(TIMEOUT)
    try:
        s.connect(address)
    except FileNotFoundError:
        return None, f"{label} : absent"
    except (BlockingIOError, socket.timeout):
        return False, f"{label} : la connexion BLOQUE (le serveur n'accepte personne)"
    except OSError as e:                  # refus net : socket non utilisée, ne bloque pas
        return None, f"{label} : non utilisée ({e.strerror})"
    try:
        s.sendall(X11_SETUP)
        reply = s.recv(8)
    except socket.timeout:
        return False, f"{label} : connecté, mais le serveur X ne répond pas en {TIMEOUT:.0f} s"
    except OSError as e:
        return False, f"{label} : erreur ({e})"
    finally:
        s.close()
    if not reply:
        return False, f"{label} : le serveur a fermé la connexion sans répondre"
    status = {0: "répond (accès refusé sans cookie : normal)", 1: "répond (accès accordé)",
              2: "répond (authentification demandée)"}.get(reply[0], f"répond (code {reply[0]})")
    return True, f"{label} : {status}"


def run(cmd):
    try:
        r = subprocess.run(cmd, capture_output=True, text=True, timeout=10)
        return (r.stdout + r.stderr).strip()
    except (OSError, subprocess.TimeoutExpired):
        return ""


def xwayland_info():
    exe = shutil.which("Xwayland") or ("/usr/bin/Xwayland" if os.path.exists("/usr/bin/Xwayland") else None)
    if not exe:
        return None, None
    out = run([exe, "-version"])
    m = re.search(r"Xwayland Version (\d+)\.(\d+)", out)
    return exe, (int(m.group(1)), int(m.group(2))) if m else None


def x_processes():
    names = []
    for pid in os.listdir("/proc"):
        if pid.isdigit():
            try:
                with open(f"/proc/{pid}/comm") as f:
                    c = f.read().strip()
                if c in ("Xwayland", "Xorg", "X", "Xvfb"):
                    names.append(f"{c}(pid {pid})")
            except OSError:
                pass
    return names


def session_x_ok(display):
    n = display_number(display)
    if n is None:
        return False, [f"DISPLAY='{display or ''}' : pas d'affichage X11 local utilisable"]
    msgs = []
    oks = []
    for addr, label in ((f"/tmp/.X11-unix/X{n}", f"socket fichier  /tmp/.X11-unix/X{n}"),
                        ("\0" + f"/tmp/.X11-unix/X{n}", f"socket abstraite @/tmp/.X11-unix/X{n}")):
        ok, msg = probe(addr, label)
        msgs.append(msg)
        if ok is not None:
            oks.append(ok)
    # en panne si une socket bloque, ou si aucune ne répond
    return (bool(oks) and all(oks) and any(oks)), msgs


def main():
    quick = "--quick" in sys.argv
    display = os.environ.get("DISPLAY", "")
    ok, msgs = session_x_ok(display)
    if quick:
        return 0 if ok else 1

    print("=== Session ===")
    for v in ("XDG_SESSION_TYPE", "XDG_CURRENT_DESKTOP", "WAYLAND_DISPLAY", "DISPLAY", "XAUTHORITY"):
        print(f"  {v:20s} = {os.environ.get(v, '(vide)')}")
    try:
        print("  /tmp/.X11-unix       :", " ".join(sorted(os.listdir("/tmp/.X11-unix"))) or "(vide)")
    except OSError:
        print("  /tmp/.X11-unix       : absent")
    procs = x_processes()
    print("  serveurs X lancés    :", ", ".join(procs) if procs else "aucun")

    exe, ver = xwayland_info()
    print("\n=== Xwayland ===")
    if exe:
        vs = f"{ver[0]}.{ver[1]}" if ver else "inconnue"
        rootful = ver is not None and ver >= (23, 1)
        print(f"  {exe}  version {vs}  (fenêtre autonome possible : {'oui' if rootful else 'non'})")
    else:
        print("  Xwayland N'EST PAS installé")
    if shutil.which("rpm"):
        print("  paquets :", run(["rpm", "-q", "xorg-x11-server-Xwayland", "libxcb", "mutter"]).replace("\n", " | "))

    print("\n=== Test du serveur X de la session ===")
    for m in msgs:
        print("  " + m)

    print("\n=== Conclusion ===")
    if ok:
        print("  Le serveur X de la session répond. Si SOFA bloque quand même, essayez :")
        print("    SO101_XWAYLAND=1 ./run_simulation.sh twin     (serveur X privé)")
        print("    conda deactivate puis ./run_simulation.sh twin")
    else:
        print("  Le serveur X de votre session ne répond pas : c'est ce qui bloque SOFA")
        print("  (les applications Wayland natives, comme Firefox, ne sont pas concernées).")
        if exe and ver and ver >= (23, 1):
            print("  Solution sans rien modifier au système : ./run_simulation.sh twin")
            print("  lance automatiquement un serveur Xwayland privé, dans sa propre fenêtre.")
        elif exe:
            print("  Votre Xwayland est trop ancien pour la fenêtre autonome : sudo dnf upgrade --refresh")
        else:
            print("  Installez Xwayland :  sudo dnf install xorg-x11-server-Xwayland")
            print("  puis fermez la session et reconnectez-vous.")
        print("  Pour réparer la session elle-même : fermer la session et se reconnecter,")
        print("  et  sudo dnf upgrade --refresh  (corrections récentes de mutter / libxcb).")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
