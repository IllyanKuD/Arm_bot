"""
Moteur physique articulaire du SO-ARM101 (indépendant de SOFA, numpy uniquement).

Équation résolue à chaque sous-pas :
    (M(q) + armature) q'' = tau_moteur + tau_servo - h(q, q') - frottements + tau_butées + tau_sol

  * M(q)  : matrice de masse, construite à partir des inerties réelles du URDF
  * h     : gravité + Coriolis/centrifuge (calculés exactement)
  * armature, frottements visqueux et secs, gains du servo : paramètres STS3215
    issus du modèle MuJoCo officiel (SO101/joints_properties.xml)

Deux façons de piloter le bras (combinables) :
  * `targets` : angles de consigne (rad) -> simule l'asservissement en position du servo,
                comme le vrai robot (c'est le mode à utiliser pour le voir "fonctionner").
  * `torques` : couples moteurs directs (N.m).
"""
import numpy as np

from so101_kinematics import JOINTS, JOINT_ORDER, INERTIALS, forward_kinematics

N = len(JOINT_ORDER)
CHAIN = [j["child"] for j in JOINTS]

# --- Butées mécaniques (rad), lues dans le URDF ---
JOINT_LIMITS = {j["name"]: dict(lower=j["lower"], upper=j["upper"], effort=j["effort"]) for j in JOINTS}
LOWER = np.array([JOINT_LIMITS[n]["lower"] for n in JOINT_ORDER])
UPPER = np.array([JOINT_LIMITS[n]["upper"] for n in JOINT_ORDER])

# --- Servo Feetech STS3215 (valeurs du modèle MuJoCo so101_new_calib.xml) ---
ARMATURE = 0.028        # inertie rotor ramenée à l'articulation (kg.m^2)
DAMPING = 0.60          # frottement visqueux (N.m.s/rad)
FRICTION = 0.052        # frottement sec (N.m)
SERVO_KP = 998.22       # gain proportionnel de l'asservissement (N.m/rad)
SERVO_KV = 2.731        # gain dérivé (N.m.s/rad)
MAX_TORQUE = 2.94       # couple max du servo (N.m)

LIMIT_K = 300.0         # raideur de butée (N.m/rad)
LIMIT_C = 2.0           # amortissement de butée (N.m.s/rad)

# Données d'inertie pré-calculées
_INERT = [(INERTIALS[l]["mass"], INERTIALS[l]["com"], INERTIALS[l]["I"]) for l in CHAIN]


def _jacobians(angles):
    """Jacobiennes (linéaire au centre de masse, angulaire) de chaque lien mobile."""
    pivots, axes, links = forward_kinematics(angles)
    out = []
    for k, link in enumerate(CHAIN):
        m, c, Ibody = _INERT[k]
        T0 = links[link]
        R0 = T0[:3, :3]
        com = T0[:3, 3] + R0 @ c
        kk = k + 1                       # les articulations 0..k font bouger le lien k
        Jv = np.zeros((3, N))
        Jw = np.zeros((3, N))
        Jw[:, :kk] = axes[:kk].T
        Jv[:, :kk] = np.cross(axes[:kk], com - pivots[:kk]).T
        out.append((Jv, Jw, R0 @ Ibody @ R0.T, com))
    return out


def mass_and_bias(angles, angvels, g=9.81):
    """Renvoie M(q) (sans armature), h(q,q') = Coriolis + gravité, et les jacobiennes."""
    qd = np.asarray(angvels, dtype=float)
    J = _jacobians(angles)
    # dérivée temporelle des jacobiennes par différence finie le long de q'
    eps = 1e-6
    speed = np.linalg.norm(qd)
    J2 = _jacobians(np.asarray(angles) + eps * qd / speed) if speed > 1e-9 else None

    M = np.zeros((N, N))
    h = np.zeros(N)
    for k, (Jv, Jw, Iw, com) in enumerate(J):
        m = _INERT[k][0]
        M += m * (Jv.T @ Jv) + Jw.T @ Iw @ Jw
        h -= Jv.T @ np.array([0.0, 0.0, -m * g])          # gravité
        if J2 is not None:
            Jv2, Jw2, _, _ = J2[k]
            Jv_dot = (Jv2 - Jv) / eps * speed
            Jw_dot = (Jw2 - Jw) / eps * speed
            w = Jw @ qd
            h += m * Jv.T @ (Jv_dot @ qd)
            h += Jw.T @ (Iw @ (Jw_dot @ qd) + np.cross(w, Iw @ w))
    return M, h, J


def servo_torque(angles, angvels, targets):
    """Couple produit par l'asservissement en position (saturé)."""
    targets = np.clip(np.asarray(targets, dtype=float), LOWER, UPPER)
    tau = SERVO_KP * (targets - angles) - SERVO_KV * np.asarray(angvels)
    return np.clip(tau, -MAX_TORQUE, MAX_TORQUE)


def _substep(q, qd, torques, targets, dt, g, ground_k, ground_c, ground_z, friction=True):
    M, h, J = mass_and_bias(q, qd, g)
    M += ARMATURE * np.eye(N)

    tau = np.array(torques, dtype=float)
    if targets is not None:
        tau += servo_torque(q, qd, targets)
    tau = np.clip(tau, -MAX_TORQUE, MAX_TORQUE)          # un seul moteur par articulation
    tau -= h

    if friction:
        tau -= DAMPING * qd + FRICTION * np.tanh(qd / 0.01)

    # Butées mécaniques : ressort-amortisseur unilatéral
    over = q > UPPER
    under = q < LOWER
    tau[over] -= LIMIT_K * (q[over] - UPPER[over]) + LIMIT_C * np.maximum(qd[over], 0)
    tau[under] -= LIMIT_K * (q[under] - LOWER[under]) + LIMIT_C * np.minimum(qd[under], 0)

    # Contact simple avec le sol (sur le centre de masse de chaque lien)
    if ground_k > 0:
        for Jv, _, _, com in J:
            if com[2] < ground_z:
                vz = (Jv @ qd)[2]
                fz = max(ground_k * (ground_z - com[2]) - ground_c * vz, 0.0)
                tau += Jv.T @ np.array([0.0, 0.0, fz])

    qdd = np.linalg.solve(M, tau)
    qd_new = qd + qdd * dt                 # Euler semi-implicite (symplectique)
    q_new = q + qd_new * dt
    return q_new, qd_new


def dynamics_step(angles, angvels, torques=None, dt_frame=0.02, n_substeps=10, targets=None,
                  g=9.81, ground_k=800.0, ground_c=40.0, ground_z=0.0, friction=True):
    """Avance la simulation de dt_frame secondes (un pas SOFA), découpé en n_substeps.

    angles, angvels : état courant (6 valeurs, rad et rad/s)
    torques         : couples moteurs directs (N.m), ou None
    targets         : consignes de position (rad) pour le servo, ou None
    Renvoie (angles, angvels) sous forme de listes.
    """
    q = np.asarray(angles, dtype=float).copy()
    qd = np.asarray(angvels, dtype=float).copy()
    if torques is None:
        torques = np.zeros(N)
    dt = dt_frame / n_substeps
    for _ in range(n_substeps):
        q, qd = _substep(q, qd, torques, targets, dt, g, ground_k, ground_c, ground_z, friction)
    if not (np.all(np.isfinite(q)) and np.all(np.isfinite(qd))):
        raise FloatingPointError("La simulation a divergé (NaN/inf) : réduire dt ou augmenter n_substeps.")
    return q.tolist(), qd.tolist()


def total_energy(angles, angvels, g=9.81):
    """Énergie cinétique + potentielle (sert aux tests)."""
    M, _, J = mass_and_bias(angles, np.zeros(N), g)
    qd = np.asarray(angvels)
    ke = 0.5 * qd @ (M + ARMATURE * np.eye(N)) @ qd
    pe = sum(_INERT[k][0] * g * J[k][3][2] for k in range(N))
    return ke + pe
