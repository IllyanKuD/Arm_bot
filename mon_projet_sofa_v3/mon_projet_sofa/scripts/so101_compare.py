"""
Compare la simulation au vrai bras à partir d'une session enregistrée par so101_bridge.py.

    python so101_compare.py recordings/session_xxx.csv          # comparaison + graphique
    python so101_compare.py recordings/session_xxx.csv --fit    # cherche les meilleurs réglages

La simulation reçoit exactement les mêmes consignes que le follower réel (celles du leader),
part de la même pose, puis on compare les angles articulation par articulation.
--fit ajuste : la raideur du servo (SERVO_KP), le retard de la chaîne de commande
(USB + servo), et le frottement visqueux (DAMPING), puis indique les valeurs à reporter
dans so101_dynamics.py.

Besoin : numpy et matplotlib (présents dans lerobot312).
"""
import argparse
import math
import os
import sys
import time

import numpy as np

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, BASE_DIR)
import so101_dynamics as D
from so101_twin import load_recording, JOINTS

SUBSTEP = 0.002          # pas de calcul physique maximal (s)
DEFAULTS = dict(kp=D.SERVO_KP, kv=D.SERVO_KV, damping=D.DAMPING, friction=D.FRICTION)


def load(path):
    t, tg, ms = load_recording(path)
    keep = [i for i in range(len(t)) if tg[i] is not None and ms[i] is not None]
    if len(keep) < 20:
        raise SystemExit("Pas assez de lignes avec consigne ET mesure : enregistrez en mode teleop "
                         "(python so101_bridge.py teleop --record).")
    t = np.array([t[i] for i in keep])
    tg = np.array([tg[i] for i in keep])
    ms = np.array([ms[i] for i in keep])
    order = np.argsort(t, kind="stable")
    t, tg, ms = t[order], tg[order], ms[order]
    uniq = np.concatenate([[True], np.diff(t) > 1e-6])
    return t[uniq], tg[uniq], ms[uniq]


def set_params(kp_scale=1.0, damping_scale=1.0, friction_scale=1.0):
    D.SERVO_KP = DEFAULTS["kp"] * kp_scale
    D.SERVO_KV = DEFAULTS["kv"] * math.sqrt(kp_scale)   # garde un amortissement relatif similaire
    D.DAMPING = DEFAULTS["damping"] * damping_scale
    D.FRICTION = DEFAULTS["friction"] * friction_scale


def simulate(t, targets, q0, delay=0.0):
    """Rejoue les consignes (retardées de `delay` s) dans la simulation ; renvoie q[N,6]."""
    tg_delayed = np.column_stack([np.interp(t - delay, t, targets[:, j]) for j in range(6)])
    q, qd = list(q0), [0.0] * 6
    out = np.zeros_like(targets)
    out[0] = q0
    for i in range(len(t) - 1):
        dt = float(np.clip(t[i + 1] - t[i], 1e-3, 0.2))
        n_sub = max(1, int(math.ceil(dt / SUBSTEP)))
        try:
            q, qd = D.dynamics_step(q, qd, None, dt, n_substeps=n_sub, targets=tg_delayed[i])
        except FloatingPointError:
            out[i + 1:] = np.nan
            break
        out[i + 1] = q
    return out


def estimate_delay(t, target, measured, max_delay=0.3):
    """Retard (s) qui aligne au mieux la mesure sur la consigne (toutes articulations du bras)."""
    best, best_err = 0.0, None
    for d in np.arange(0.0, max_delay + 1e-9, 0.005):
        shifted = np.column_stack([np.interp(t - d, t, target[:, j]) for j in range(5)])
        err = np.nanmean((shifted - measured[:, :5]) ** 2)
        if best_err is None or err < best_err:
            best, best_err = d, err
    return best


def rms_deg(a, b):
    return np.degrees(np.sqrt(np.nanmean((a - b) ** 2, axis=0)))


def report(t, tg, ms, sim, title):
    e_sim = rms_deg(sim, ms)
    e_real = rms_deg(tg, ms)
    e_simtrack = rms_deg(tg, sim)
    mx = np.degrees(np.nanmax(np.abs(sim - ms), axis=0))
    print(f"\n{title}")
    print(f"  {'articulation':14s} {'simu-réel':>10s} {'max':>8s} {'consigne-réel':>14s} {'consigne-simu':>14s}   (RMS, degrés)")
    for j, name in enumerate(JOINTS):
        print(f"  {name:14s} {e_sim[j]:10.2f} {mx[j]:8.1f} {e_real[j]:14.2f} {e_simtrack[j]:14.2f}")
    arm = float(np.sqrt(np.mean(e_sim[:5] ** 2)))
    print(f"  => écart simu/réel moyen sur le bras (sans la pince) : {arm:.2f}°")
    return arm


def plot(t, tg, ms, sims, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(6, 1, figsize=(11, 13), sharex=True)
    colors = ["#d9822b", "#2a9d5c"]
    for j, ax in enumerate(axes):
        ax.plot(t, np.degrees(tg[:, j]), color="#999999", lw=1, ls="--", label="consigne (leader)")
        ax.plot(t, np.degrees(ms[:, j]), color="#2f6fdf", lw=1.6, label="réel (follower)")
        for (label, sim), c in zip(sims, colors):
            ax.plot(t, np.degrees(sim[:, j]), color=c, lw=1.2, label=label)
        ax.set_ylabel(f"{JOINTS[j]}\n(deg)", fontsize=8)
        ax.grid(alpha=0.3)
    axes[0].legend(loc="upper right", fontsize=8, ncol=2 + len(sims))
    axes[-1].set_xlabel("temps (s)")
    fig.suptitle("SO-ARM101 : simulation vs bras réel", fontsize=12)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)

    # Deuxième figure : uniquement les écarts simulation - réel (plus lisible)
    fig, axes = plt.subplots(6, 1, figsize=(11, 11), sharex=True)
    for j, ax in enumerate(axes):
        ax.axhline(0, color="#2f6fdf", lw=1)
        for (label, sim), c in zip(sims, colors):
            ax.plot(t, np.degrees(sim[:, j] - ms[:, j]), color=c, lw=1, label=label)
        ax.set_ylabel(f"{JOINTS[j]}\n(deg)", fontsize=8)
        ax.grid(alpha=0.3)
    axes[0].legend(loc="upper right", fontsize=8, ncol=len(sims))
    axes[-1].set_xlabel("temps (s)")
    fig.suptitle("Écart simulation - réel (0 = la simulation colle au vrai bras)", fontsize=12)
    fig.tight_layout()
    err_path = path.replace("_comparaison.png", "_ecarts.png")
    fig.savefig(err_path, dpi=110)
    plt.close(fig)
    return err_path


def fit(t, tg, ms, seconds):
    """Recherche grossière puis fine : retard, raideur servo, frottement visqueux."""
    sel = t <= t[0] + seconds
    tt, tgg, mss = t[sel], tg[sel], ms[sel]
    d0 = estimate_delay(tt, tgg, mss)
    print(f"\n[fit] retard apparent consigne -> réel : {d0 * 1000:.0f} ms "
          f"(inclut le temps de réponse du servo)")

    def score(kp_s, damp_s, delay):
        set_params(kp_s, damp_s)
        sim = simulate(tt, tgg, mss[0], delay)
        return float(np.sqrt(np.nanmean((sim[:, :5] - mss[:, :5]) ** 2))) if np.all(np.isfinite(sim)) else 1e9

    t0 = time.time()
    print("[fit] environ 30 simulations, compter 2 à 5 minutes...")
    results = []
    for kp_s in (0.1, 0.25, 0.5, 1.0, 2.0):
        for delay in (0.0, 0.02, 0.04, 0.07, 0.1):
            results.append((score(kp_s, 1.0, delay), kp_s, 1.0, delay))
    best = min(results)
    for damp_s in (0.5, 2.0, 4.0):
        results.append((score(best[1], damp_s, best[3]), best[1], damp_s, best[3]))
    best = min(results)
    # affinage autour du meilleur point
    for kp_s in (best[1] * 0.7, best[1] * 1.4):
        for delay in (max(0.0, best[3] - 0.01), best[3] + 0.01):
            results.append((score(kp_s, best[2], delay), kp_s, best[2], delay))
    best = min(results)
    set_params(1.0, 1.0)
    print(f"[fit] {len(results)} simulations en {time.time() - t0:.0f} s")
    return dict(kp_scale=best[1], damping_scale=best[2], delay=best[3], rms=math.degrees(best[0]))


def main(argv=None):
    p = argparse.ArgumentParser(description="Comparaison simulation / bras réel")
    p.add_argument("csv")
    p.add_argument("--fit", action="store_true", help="ajuste les paramètres de la simulation")
    p.add_argument("--fit-seconds", type=float, default=20.0, help="durée utilisée pour l'ajustement")
    p.add_argument("--no-plot", action="store_true")
    args = p.parse_args(argv)

    t, tg, ms = load(args.csv)
    rate = (len(t) - 1) / (t[-1] - t[0])
    print(f"{args.csv} : {len(t)} échantillons, {t[-1] - t[0]:.1f} s, ~{rate:.0f} Hz")

    set_params(1.0, 1.0)
    sim = simulate(t, tg, ms[0])
    report(t, tg, ms, sim, "Simulation avec les réglages actuels (so101_dynamics.py)")
    sims = [("simulation (réglages actuels)", sim)]

    if args.fit:
        best = fit(t, tg, ms, args.fit_seconds)
        set_params(best["kp_scale"], best["damping_scale"])
        sim_fit = simulate(t, tg, ms[0], best["delay"])
        set_params(1.0, 1.0)
        report(t, tg, ms, sim_fit,
               f"Simulation ajustée (raideur x{best['kp_scale']:.2f}, frottement x{best['damping_scale']:.2f}, "
               f"retard {best['delay'] * 1000:.0f} ms)")
        sims.append(("simulation ajustée", sim_fit))
        print("\nPour garder ces réglages, dans so101_dynamics.py :")
        print(f"    SERVO_KP = {DEFAULTS['kp'] * best['kp_scale']:.1f}")
        print(f"    SERVO_KV = {DEFAULTS['kv'] * math.sqrt(best['kp_scale']):.3f}")
        print(f"    DAMPING = {DEFAULTS['damping'] * best['damping_scale']:.3f}")
        if best["delay"] > 0:
            print(f"  (+ un retard de {best['delay'] * 1000:.0f} ms entre consigne et servo, non modélisé en direct)")

    if not args.no_plot:
        out = os.path.splitext(args.csv)[0] + "_comparaison.png"
        err_path = plot(t, tg, ms, sims, out)
        print(f"\nGraphiques : {out}\n             {err_path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
