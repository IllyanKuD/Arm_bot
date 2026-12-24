"""
Pont entre le vrai SO-ARM101 (LeRobot) et la simulation SOFA (mode "twin").

À lancer dans l'environnement LeRobot (Fedora) :
    conda activate lerobot312
    cd .../mon_projet_sofa/scripts

    python so101_bridge.py leader              # lit seulement le bras leader (aucun moteur alimenté)
    python so101_bridge.py teleop              # téléopération leader -> follower + envoi à SOFA
    python so101_bridge.py teleop --record     # ... et enregistre la session (dossier recordings/)
    python so101_bridge.py calibrate           # aligne la simu sur votre leader (guidé, avec SOFA ouvert)
    python so101_bridge.py flip elbow_flex     # inverse le sens d'une articulation dans la simu
    python so101_bridge.py ports               # affiche les ports trouvés
    python so101_bridge.py swap                # échange leader et follower (numéros de série)

Options utiles :
    --host 192.168.1.20   adresse du PC qui fait tourner SOFA (défaut : ce PC)
    --udp-port 5005       port UDP (le même que SO101_UDP_PORT côté SOFA)
    --fps 60              fréquence de la boucle
    --leader-port / --follower-port   ports série (défaut : détection par numéro de série)
    --soft-start 2        durée (s) du démarrage en douceur du follower vers la pose du leader
    --max-step 10         limite LeRobot permanente du déplacement par pas (freine le follower)

Ctrl+C arrête proprement (comme lerobot-teleoperate, le follower relâche ses moteurs).
"""
import argparse
import glob
import logging
import math
import os
import sys
import threading
import time

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, BASE_DIR)
from so101_twin import (TwinConfig, TwinSender, TwinRecorder, DEFAULT_PORT, ARM_JOINTS, JOINTS)

# Identifiants LeRobot de votre installation (les numéros de série sont dans twin_config.json)
LEADER_ID = "my_awesome_leader_arm"
FOLLOWER_ID = "my_awesome_follower_arm"


# --------------------------------------------------------------------------- #
#  Ports série
# --------------------------------------------------------------------------- #
def find_port(serial, fallback):
    """Chemin stable /dev/serial/by-id/... contenant le numéro de série, sinon fallback."""
    hits = sorted(glob.glob(f"/dev/serial/by-id/*{serial}*"))
    if hits:
        return os.path.realpath(hits[0])
    return fallback


def role_ports(cfg):
    """(port leader, port follower, numéro leader, numéro follower) d'après twin_config.json."""
    ls, fs = cfg.data["ports"]["leader_serial"], cfg.data["ports"]["follower_serial"]
    return find_port(ls, None), find_port(fs, None), ls, fs


def safe_connect(dev, what, arm_id):
    """Connexion SANS jamais lancer de calibration ni écrire dans les moteurs.
    Si les moteurs ne correspondent pas au fichier de calibration, on s'arrête : c'est
    presque toujours un leader et un follower inversés."""
    try:
        dev.connect(calibrate=False)
    except TypeError:                      # très anciennes versions de LeRobot
        dev.connect()
    if hasattr(dev, "is_calibrated") and not dev.is_calibrated:
        try:
            dev.disconnect()
        except Exception:
            pass
        sys.exit(
            f"\n[bridge] ARRÊT : le bras branché sur {dev.config.port} ne correspond pas à la calibration "
            f"'{arm_id}' ({what}).\n"
            "  Causes possibles :\n"
            "   - leader et follower inversés  -> python so101_bridge.py swap   (puis relancez)\n"
            "   - calibration du bras modifiée -> restaurez-la (guide, section 9, « Restaurer une calibration »)\n"
            "  Par sécurité, le pont n'écrit jamais rien dans les moteurs.")


def check_port(port, what):
    if not os.path.exists(port):
        sys.exit(f"[bridge] Port du {what} introuvable : {port}. Branché ? (python so101_bridge.py ports)")
    if not os.access(port, os.R_OK | os.W_OK):
        sys.exit(f"[bridge] Pas le droit d'accéder à {port}.\n"
                 f"         sudo chmod 666 {port}   (ou : sudo usermod -aG dialout $USER puis reconnexion)")


# --------------------------------------------------------------------------- #
#  LeRobot (import tolérant : anciennes et nouvelles versions)
# --------------------------------------------------------------------------- #
def lerobot_classes():
    try:
        from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig
    except ImportError:
        try:
            from lerobot.robots.so101_follower import SO101Follower, SO101FollowerConfig
        except ImportError:
            sys.exit("[bridge] LeRobot introuvable. Activez l'environnement : conda activate lerobot312")
    try:
        from lerobot.teleoperators.so_leader import SO101Leader, SO101LeaderConfig
    except ImportError:
        from lerobot.teleoperators.so101_leader import SO101Leader, SO101LeaderConfig
    return SO101Follower, SO101FollowerConfig, SO101Leader, SO101LeaderConfig


def make_config(cls, **kw):
    """Crée la config en forçant les degrés ; anciennes versions sans use_degrees : prévenir."""
    try:
        return cls(use_degrees=True, **kw)
    except TypeError:
        print("[bridge] ATTENTION : votre LeRobot n'a pas l'option use_degrees ; les valeurs sont "
              "peut-être en -100..100 et non en degrés. Mettez LeRobot à jour (pip install -U lerobot).")
        return cls(**kw)


# --------------------------------------------------------------------------- #
#  Affichage console
# --------------------------------------------------------------------------- #
def fmt(values):
    return " ".join(f"{values[f'{j}.pos']:7.1f}" for j in JOINTS)


HEADER = "            " + " ".join(f"{j[:7]:>7s}" for j in JOINTS)


# --------------------------------------------------------------------------- #
#  Boucles
# --------------------------------------------------------------------------- #
def run(args):
    SO101Follower, SO101FollowerConfig, SO101Leader, SO101LeaderConfig = lerobot_classes()
    cfg = TwinConfig()
    sender = TwinSender(args.host, args.udp_port)

    auto_leader, auto_follower, _, _ = role_ports(cfg)
    leader_port = args.leader_port or auto_leader or "/dev/ttyACM1"
    check_port(leader_port, "leader")
    leader = SO101Leader(make_config(SO101LeaderConfig, port=leader_port, id=args.leader_id))

    follower = None
    if args.mode == "teleop":
        follower_port = args.follower_port or auto_follower or "/dev/ttyACM0"
        check_port(follower_port, "follower")
        if follower_port == leader_port:
            sys.exit("[bridge] Leader et follower sur le même port : vérifiez les numéros de série.")
        kw = dict(port=follower_port, id=args.follower_id)
        if args.max_step:
            kw["max_relative_target"] = float(args.max_step)
        follower = SO101Follower(make_config(SO101FollowerConfig, **kw))

    recorder = None
    if args.record:
        os.makedirs(os.path.join(BASE_DIR, "recordings"), exist_ok=True)
        name = args.record if isinstance(args.record, str) else time.strftime("session_%Y%m%d_%H%M%S.csv")
        path = name if os.path.isabs(name) else os.path.join(BASE_DIR, "recordings", name)
        recorder = TwinRecorder(path)
        print(f"[bridge] Enregistrement : {path}")

    print(f"[bridge] Leader : {leader_port}" + (f" | Follower : {follower.config.port}" if follower else ""))
    safe_connect(leader, "leader", args.leader_id)
    start_pose = None
    if follower is not None:
        safe_connect(follower, "follower", args.follower_id)
        obs = follower.get_observation()
        start_pose = {k: float(v) for k, v in obs.items() if k.endswith(".pos")}
        if not args.max_step:
            # les avertissements « clamped to be safe » ne concernent que --max-step
            logging.getLogger("lerobot.robots.utils").setLevel(logging.ERROR)
    print(f"[bridge] Connecté. Envoi vers SOFA : {args.host}:{args.udp_port}  ({args.fps} Hz). Ctrl+C pour arrêter.")
    print(HEADER)

    period = 1.0 / args.fps
    n, t_cfg = 0, 0.0
    t_start = time.perf_counter()
    t_print, n_print = t_start, 0
    try:
        while True:
            t0 = time.perf_counter()
            if t0 - t_cfg > 1.0:                      # relecture de twin_config.json
                t_cfg = t0
                if cfg.reload():
                    print("[bridge] twin_config.json rechargé")

            action = leader.get_action()
            measured_raw = None
            if follower is not None:
                elapsed = t0 - t_start
                if start_pose is not None and elapsed < args.soft_start:
                    # démarrage en douceur : interpolation de la pose initiale vers le leader
                    s_ = elapsed / args.soft_start
                    s_ = s_ * s_ * (3 - 2 * s_)
                    action = {k: start_pose.get(k, v) + s_ * (v - start_pose.get(k, v))
                              for k, v in action.items()}
                sent = follower.send_action(action)   # consigne réellement envoyée (bornée)
                action = sent if sent else action
                measured_raw = follower.get_observation()

            target = cfg.lerobot_to_urdf(action)
            measured = cfg.lerobot_to_urdf(measured_raw) if measured_raw is not None else None
            now = time.time()
            sender.send(target, measured, t=now)
            if recorder is not None:
                recorder.write(now, target, measured)
            n += 1

            if t0 - t_print > 0.5 or n == 1:
                hz = (n - n_print) / max(t0 - t_print, 1e-6) if n > 1 else 0.0
                t_print, n_print = t0, n
                line = "leader    : " + fmt(action)
                if measured_raw is not None:
                    line += "\nfollower  : " + fmt(measured_raw)
                    line += "\nécart (°) : " + " ".join(
                        f"{action[f'{j}.pos'] - measured_raw[f'{j}.pos']:7.1f}" for j in JOINTS)
                print(f"{line}   [{hz:4.0f} Hz]\n")

            if args.duration and t0 - t_start >= args.duration:
                break
            dt = period - (time.perf_counter() - t0)
            if dt > 0:
                time.sleep(dt)
    except KeyboardInterrupt:
        print("\n[bridge] Arrêt demandé.")
    finally:
        if recorder is not None:
            recorder.close()
            print(f"[bridge] {recorder.rows} lignes enregistrées dans {recorder.path}")
            print(f"         Analyse : python so101_compare.py \"{recorder.path}\"")
        for dev in (follower, leader):
            if dev is not None:
                try:
                    dev.disconnect()
                except Exception as e:
                    print(f"[bridge] déconnexion : {e}")
        sender.close()


# --------------------------------------------------------------------------- #
#  Calibration guidée du jumeau (leader seul, aucun moteur alimenté)
# --------------------------------------------------------------------------- #
# Pose de départ affichée (angles URDF, degrés) et deux positions de référence par articulation
CAL_HOME = [0.0, 0.0, 0.0, 0.0, 0.0, 20.0]
CAL_STEPS = [
    ("shoulder_pan", "la BASE (rotation)", -45.0, 45.0),
    ("shoulder_lift", "l'ÉPAULE", 0.0, -60.0),
    ("elbow_flex", "le COUDE", 0.0, 60.0),
    ("wrist_flex", "le POIGNET (flexion)", -45.0, 45.0),
    ("wrist_roll", "le POIGNET (rotation)", -90.0, 90.0),
    ("gripper", "la PINCE", 0.0, 60.0),
]


def read_joint(leader, joint, n=15):
    vals = []
    for _ in range(n):
        vals.append(float(leader.get_action()[f"{joint}.pos"]))
        time.sleep(0.01)
    vals.sort()
    return vals[len(vals) // 2]                       # médiane : insensible à un pic de lecture


def calibrate(leader, cfg, sender, ask=input):
    """Pour chaque articulation : SOFA affiche 2 positions, l'utilisateur y place le leader.
    On en déduit le sens et le décalage (les degrés LeRobot sont de vrais degrés : pas d'échelle)."""
    target = {"q": list(CAL_HOME)}
    stop = threading.Event()

    def stream():                                       # SOFA doit recevoir la pose en continu
        while not stop.is_set():
            sender.send([math.radians(v) for v in target["q"]], None)
            time.sleep(1 / 30)

    th = threading.Thread(target=stream, daemon=True)
    th.start()
    results = []
    try:
        print("\nCalibration du jumeau. Gardez SOFA ouvert en mode twin (./run_simulation.sh twin).")
        print("Pour chaque étape, le bras JAUNE prend une position : placez la MÊME articulation du")
        print("leader dans la même position (les autres articulations n'ont pas d'importance),")
        print("puis appuyez sur Entrée. Tapez s puis Entrée pour passer une articulation.\n")
        for joint, label, r1, r2 in CAL_STEPS:
            pts = []
            for k, ref in enumerate((r1, r2), 1):
                q = list(CAL_HOME)
                q[[j for j, *_ in CAL_STEPS].index(joint)] = ref
                target["q"] = q
                ans = ask(f"[{joint}] {k}/2 : placez {label} comme le bras jaune, puis Entrée ")
                if ans.strip().lower() == "s":
                    pts = None
                    break
                lr = read_joint(leader, joint)
                pts.append((ref, lr))
                print(f"          lu sur le leader : {lr:7.1f}  (référence simu : {ref:6.1f}°)")
            if not pts:
                print(f"          {joint} : inchangé\n")
                continue
            (u1, l1), (u2, l2) = pts
            if abs(l2 - l1) < 5:
                print(f"          {joint} : le leader n'a presque pas bougé entre les deux positions, ignoré\n")
                continue
            if joint == "gripper":
                # droite passant par les deux points : angle URDF en fonction du pourcentage LeRobot
                slope = (u2 - u1) / (l2 - l1)
                deg0, deg100 = u1 - slope * l1, u1 + slope * (100 - l1)
                cfg.set_gripper(deg0, deg100)
                print(f"          pince : 0 % -> {deg0:.1f}°, 100 % -> {deg100:.1f}°\n")
                results.append((joint, f"0%={deg0:.0f}°, 100%={deg100:.0f}°", None))
                continue
            sign = 1 if (u2 - u1) * (l2 - l1) > 0 else -1
            offset = ((u1 - sign * l1) + (u2 - sign * l2)) / 2
            incoherence = abs((u2 - u1) - sign * (l2 - l1))
            cfg.set_joint(joint, sign, offset)
            note = "" if incoherence < 15 else "  <- les 2 positions ne concordent pas bien, refaites cette articulation"
            print(f"          {joint} : sens {sign:+d}, décalage {offset:+.1f}°, écart entre les 2 points "
                  f"{incoherence:.0f}°{note}\n")
            results.append((joint, f"sens {sign:+d}, décalage {offset:+.1f}°", incoherence))
    finally:
        stop.set()
        th.join(timeout=1)
    print("Résultat enregistré dans twin_config.json :")
    for joint, txt, inc in results:
        print(f"  {joint:14s} {txt}" + (f"   (cohérence {inc:.0f}°)" if inc is not None else ""))
    print("\nRelancez  python so101_bridge.py leader  et vérifiez que les deux bras se superposent.")
    return results


def run_calibrate(args):
    _, _, SO101Leader, SO101LeaderConfig = lerobot_classes()
    cfg = TwinConfig()
    auto_leader, _, _, _ = role_ports(cfg)
    leader_port = args.leader_port or auto_leader or "/dev/ttyACM1"
    check_port(leader_port, "leader")
    leader = SO101Leader(make_config(SO101LeaderConfig, port=leader_port, id=args.leader_id))
    safe_connect(leader, "leader", args.leader_id)
    sender = TwinSender(args.host, args.udp_port)
    try:
        calibrate(leader, cfg, sender)
    except KeyboardInterrupt:
        print("\n[bridge] Calibration interrompue (les articulations déjà faites sont enregistrées).")
    finally:
        leader.disconnect()
        sender.close()


def main(argv=None):
    p = argparse.ArgumentParser(description="Pont SO-ARM101 réel -> simulation SOFA")
    p.add_argument("mode", choices=["leader", "teleop", "calibrate", "flip", "ports", "swap"])
    p.add_argument("joint", nargs="?", help="pour 'flip' : articulation à inverser")
    p.add_argument("--host", default="127.0.0.1")
    p.add_argument("--udp-port", type=int, default=DEFAULT_PORT)
    p.add_argument("--fps", type=float, default=60.0)
    p.add_argument("--leader-port")
    p.add_argument("--follower-port")
    p.add_argument("--leader-id", default=LEADER_ID)
    p.add_argument("--follower-id", default=FOLLOWER_ID)
    p.add_argument("--max-step", type=float, default=None)
    p.add_argument("--soft-start", type=float, default=2.0,
                   help="durée (s) du démarrage en douceur du follower (0 pour désactiver)")
    p.add_argument("--record", nargs="?", const=True, default=None,
                   help="enregistre la session (nom de fichier optionnel)")
    p.add_argument("--duration", type=float, default=None, help="arrêt automatique après N secondes")
    args = p.parse_args(argv)

    if args.mode in ("ports", "swap"):
        cfg = TwinConfig()
        if args.mode == "swap":
            cfg.swap_ports()
            print("Leader et follower échangés dans twin_config.json.")
        lp, fp, ls, fs = role_ports(cfg)
        print(f"Leader   : {lp or 'non trouvé'}   (numéro de série {ls})")
        print(f"Follower : {fp or 'non trouvé'}   (numéro de série {fs})")
        print("Tous     :", " ".join(sorted(glob.glob("/dev/ttyACM*"))) or "aucun /dev/ttyACM*")
        print("Vérification : python so101_bridge.py leader, puis bougez le LEADER à la main :\n"
              "les valeurs doivent changer. Si elles changent quand on bouge le follower : swap.")
        return 0
    if args.mode == "flip":
        if not args.joint:
            p.error(f"précisez l'articulation : {', '.join(ARM_JOINTS)}")
        sign = TwinConfig().flip(args.joint)
        print(f"{args.joint} : sens = {sign:+d} (pris en compte en moins d'une seconde si le pont tourne)")
        return 0
    if args.mode == "calibrate":
        run_calibrate(args)
        return 0
    run(args)
    return 0


if __name__ == "__main__":
    sys.exit(main())
