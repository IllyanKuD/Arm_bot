# Journal de bord — SO-ARM101 — jeudi 24 décembre 2026

## Résumé de la journée

Bras SO-ARM101 monté (leader + follower), téléopération LeRobot fonctionnelle sous Fedora 44.
Objectif du jour : un **jumeau numérique**, où le vrai bras et sa simulation SOFA tournent côte à côte.

**Résultat en fin de journée :**
- SOFA s'ouvre sous Fedora, dans une fenêtre Xwayland privée lancée automatiquement.
- Le bras **jaune** (simulation) suit le leader en temps réel.
- Après calibration du jumeau, la simulation correspond au vrai bras, y compris bras replié.
- En téléopération, le vrai follower bouge et le bras **bleu transparent** (follower mesuré)
  s'affiche dans SOFA.
- Les calibrations LeRobot des deux bras ont été restaurées.
- La pince n'est plus ralentie depuis l'abandon de l'option `--max-step`.

---

## Configuration de référence

| Élément | Valeur |
|---|---|
| PC | `Venom`, Fedora 44, GNOME 50 (Wayland) |
| Environnement Python | `conda activate lerobot312` (Python 3.12.16) |
| Projet | `~/Documents/Arm_bot/mon_projet_sofa_v3/mon_projet_sofa` |
| SOFA | `~/Documents/SOFA_v26.06.00_Linux_Python3.12/SOFA_v26.06.00_Linux` |
| LeRobot | `~/lerobot` (degrés, `use_degrees=True` par défaut) |

| Bras | ID LeRobot | Numéro de série USB | Port aujourd'hui |
|---|---|---|---|
| **Leader** | `my_awesome_leader_arm` | `5C94084275` | `/dev/ttyACM0` |
| **Follower** | `my_awesome_follower_arm` | `5C93131519` | `/dev/ttyACM1` |

> **Attention :** ces numéros de série sont **l'inverse** de l'ancien guide LeRobot. Vérification
> faite aujourd'hui : le port `5C93131519` réagit quand on bouge le follower. Les numéros
> `ttyACM0` / `ttyACM1` peuvent changer après un redémarrage, contrairement aux numéros de série.

Moteurs (chaîne 1 → 6) : `shoulder_pan`, `shoulder_lift`, `elbow_flex`, `wrist_flex`, `wrist_roll`, `gripper`.

---

## Chronologie

### 1. Choix du projet (13 h 30)

Sans caméra, l'apprentissage par imitation à partir d'images n'est pas encore possible. Projet
retenu : **relier le vrai bras à la simulation**, pour visualiser le bras réel dans SOFA et
comparer simulation et réel. C'est aussi la base pour vérifier les mouvements en virtuel avant
de les envoyer au robot.

Vérifications faites dans la documentation de LeRobot :
- classes `SO101Leader` / `SO101Follower`, dans `lerobot.teleoperators.so_leader` et
  `lerobot.robots.so_follower` ;
- valeurs nommées `shoulder_pan.pos`, etc., en **degrés**, où 0° = milieu de la course
  calibrée ;
- pince de 0 à 100.

### 2. Nouveaux programmes du jumeau

- `so101_twin.py` : conversion des valeurs LeRobot vers les angles du modèle, envoi réseau UDP
  (port 5005), enregistrement CSV.
- `so101_bridge.py` : le « pont », qui tourne dans `lerobot312`. Il lit les bras, pilote le
  follower et envoie tout à SOFA.
- `so101_scene.py` : nouveau mode **`twin`**, avec le bras jaune (simulé) et le bras bleu (réel).
- `so101_compare.py` : rejoue une session dans la simulation, mesure l'écart avec le réel
  (graphiques) et, avec `--fit`, ajuste les paramètres.
- `run_simulation.sh` : lanceur Linux.

Tests faits avec un faux LeRobot :
- **Transmission :** 60 paquets par seconde, et le bras bleu suit exactement les mesures.
- **Ajustement :** sur un faux robot aux servos plus mous et avec un retard, il retrouve à peu
  près les réglages cachés (raideur ×0,35 au lieu de ×0,3).
- **Leçon :** une articulation inversée fausse complètement l'ajustement, car la gravité agit
  alors à l'envers dans la simulation. Il faut vérifier le sens de chaque articulation avant
  toute comparaison.

### 3. Problème : leader et follower inversés, calibration écrasée

- **Symptôme :** en mode `leader`, les valeurs bougeaient quand on bougeait le **follower**.
- **Cause :** les numéros de série de l'ancien guide étaient inversés. Au premier lancement,
  LeRobot a vu que le bras branché ne correspondait pas au fichier de calibration et a demandé
  « Press ENTER to use provided calibration file ». En appuyant sur Entrée, on a écrit la
  calibration du **leader** dans les moteurs du **follower**.
- **Corrections dans le pont :**
  - numéros de série corrigés et rangés dans `scripts/twin_config.json` (section `ports`) ;
  - nouvelle commande `python so101_bridge.py swap` pour les échanger ;
  - connexion **sans jamais calibrer ni écrire dans les moteurs** : si un bras ne correspond pas
    à son fichier, le pont s'arrête et explique pourquoi.
- **Réparation :** voir l'étape 8.

### 4. Problème : SOFA ne s'ouvre pas sous Fedora

- **Symptôme :** `./run_simulation.sh twin` charge les 71 plugins, puis plus rien, sans
  fenêtre ni message.
- **Première piste, écartée :** le lanceur faisait passer toutes les bibliothèques de conda avant
  celles du système. Corrigé (seule `libpython3.12` est préchargée), mais ça ne suffisait pas.
- **Indice décisif :** la trace au Ctrl+C se termine par
  `glfwInit → XOpenDisplay → xcb_connect → connect`. SOFA attend indéfiniment le serveur
  d'affichage X11.
- **Diagnostic** (`scripts/diagnose_display.py`) : le serveur Xwayland de la session ne répond
  sur aucune de ses deux sockets. La connexion « fichier » est acceptée mais ne reçoit aucune
  réponse ; la connexion « abstraite » bloque.
  - Versions installées : `xorg-x11-server-Xwayland-24.1.14`, `libxcb-1.17.0-7`, `mutter-50.6-2`.
  - Les applications Wayland natives (Firefox…) ne sont pas touchées, c'est pourquoi le problème
    passait inaperçu.
  - Un bug connu, lié à une correction de sécurité de libxcb, produit le même blocage avec GNOME.
- **Pourquoi on ne peut pas passer par Wayland :** SOFA ouvre ses fenêtres uniquement en X11, car
  sa copie de GLFW est **intégrée au plugin SofaGLFW**. Impossible de la remplacer par celle de
  Fedora, qui sait parler Wayland.
- **Solution :** `run_simulation.sh` teste le serveur X avant de lancer SOFA. S'il ne répond
  pas, il démarre **un serveur Xwayland privé dans sa propre fenêtre** (« Xwayland on :20 ») et y
  ouvre SOFA. Rien n'est modifié sur le système. ✅

### 5. Problème : la vue 3D vide, puis trop éloignée

- **Symptôme 1 :** la fenêtre s'ouvre, mais on ne voit que deux petits points.
- **Cause 1 :** le bras bleu « caché » 50 m sous le sol était pris en compte par le cadrage
  automatique de SOFA, qui couvrait donc 50 m de haut.
- **Symptôme 2 :** une fois le bras bleu caché derrière la caméra, la vue était devenue très
  lointaine, pour la même raison.
- **Solution finale :**
  - le bras bleu n'est plus déplacé : il est **rendu invisible** (`enable=False`), superposé au
    jaune, et il apparaît dès que les mesures du follower arrivent ;
  - la caméra est fixe, à 0,67 m du bras ; le calcul montre que toutes les poses restent dans le
    cadre ;
  - la plaque du sol a été réduite. ✅

### 6. Problème : un axe « à moitié » entre le bras réel et la simulation

- **Symptôme :** bras réel replié au plus bas, mais la simulation n'est qu'à mi-chemin.
- **Cause :** les deux n'ont pas le même zéro. LeRobot appelle 0° le milieu de la course
  parcourue pendant sa calibration ; le modèle 3D a son propre zéro, fixé par sa conception. Le
  sens de rotation peut aussi différer.
- **Solution :** calibration guidée du jumeau, `python so101_bridge.py calibrate` :
  - pour chaque articulation, SOFA montre deux positions ;
  - on place le leader pareil, puis Entrée ;
  - le pont calcule le sens et le décalage de chaque articulation, plus l'échelle de la pince ;
  - tout est enregistré dans `twin_config.json`. ✅

### 7. Le bras bleu ne bouge pas en mode `leader`

Normal : en mode `leader`, seul le leader est lu. Le bras bleu représente le follower, il
n'apparaît qu'en mode `teleop`.

### 8. Téléopération et restauration des calibrations

- `lerobot-teleoperate` a été lancé avec les bons ports (follower `/dev/ttyACM1`, leader
  `/dev/ttyACM0`).
- LeRobot a signalé une calibration qui ne correspondait pas pour **les deux** bras. Entrée a été
  appuyé pour chacun (« Writing calibration file… to the motors ») : **les deux calibrations
  sont restaurées**. ✅
- Ensuite, `python so101_bridge.py teleop` fonctionne : le follower suit, et le bras bleu
  apparaît dans SOFA. ✅
- Écart constant d'environ −5,6° sur l'épaule, bras replié : le leader descend à −108°, mais la
  course calibrée du follower s'arrête vers −103°. Le follower est simplement en butée, c'est
  normal.

### 9. Problème : avertissements « clamped to be safe » et pince lente

- **Symptôme :** des centaines de lignes `WARNING … clamped to be safe`, et une pince lente et
  saccadée, avec environ 1 s de décalage pour une ouverture complète.
- **Cause :** l'option `--max-step 10`, conseillée par erreur. Elle plafonne l'**écart entre la
  consigne et la position actuelle** du moteur. Or le servo avance d'autant plus vite que cet
  écart est grand : il rampe. Exemple du log : le leader demande 56 %, la pince est à 11 %,
  LeRobot n'envoie que 21 %.
- **Vérification :** sans cette option, le pont tourne à 60 Hz et transmet une ouverture
  complète de la pince en un seul pas, sans retard.
- **Solution :**
  - abandon de `--max-step` ;
  - à la place, un **démarrage en douceur** : pendant 2 s, le follower glisse vers la pose du
    leader, puis il suit librement ;
  - les avertissements de LeRobot sont masqués ;
  - le pont prévient si `--max-step` est quand même utilisé. ✅

---

## Programmes créés ou modifiés aujourd'hui

| Fichier (dossier `scripts/` sauf indication) | Rôle | Modifications du jour |
|---|---|---|
| `so101_bridge.py` | Pont bras réel → SOFA | Nouveau. Modes `leader`, `teleop`, `calibrate`, `ports`, `swap`, `flip`. Ports par numéro de série, connexion sans écriture moteur, calibration guidée, démarrage en douceur, `--record`. |
| `so101_twin.py` | Outils communs | Nouveau. Conversion LeRobot → modèle, UDP, CSV. Numéros de série et réglages de calibration dans `twin_config.json`. |
| `so101_scene.py` | Scène SOFA | Mode `twin`, bras bleu invisible jusqu'aux mesures, caméra fixe rapprochée, sol réduit. |
| `so101_compare.py` | Analyse simulation / réel | Nouveau. Tableau des écarts, graphiques `_comparaison.png` et `_ecarts.png`, ajustement `--fit`. |
| `diagnose_display.py` | Diagnostic de l'affichage | Nouveau. Teste le serveur X sans jamais bloquer, version de Xwayland, conclusion. |
| `twin_config.json` | Réglages du jumeau | Créé au premier lancement. Sens et décalage de chaque articulation, échelle de la pince, numéros de série. |
| `test_headless.py` | Test de SOFA sans fenêtre | Message de fin adapté à Linux. |
| `../run_simulation.sh` | Lanceur Linux | Nouveau. Recherche de SOFA, préchargement de libpython, mode `test`, choix de l'interface, **serveur Xwayland privé automatique**, code de sortie. |
| `../run_simulation.ps1` | Lanceur Windows | Ajout du mode `twin`. |
| `../GUIDE_SO101_SOFA.md` | Guide | Nouvelle section 9 « Jumeau numérique » : procédure, calibration, dépannage. |

Archive complète à jour : `mon_projet_sofa_v3.zip`.

---

## Ce qui reste à faire

- [ ] **Enregistrer une session** de 30 à 60 s (mouvements variés, bras tendu quelques
      secondes), puis lancer `so101_compare.py --fit` pour régler la simulation sur le vrai robot.
- [ ] Vérifier que le bras jaune n'est **pas teinté de bleu** en mode `leader`. Sinon, le réglage
      d'invisibilité n'est pas accepté par SOFA et il faudra une autre méthode.
- [ ] Réparer le serveur X de la session (optionnel, le serveur privé suffit) : fermer la
      session et se reconnecter, puis `sudo dnf upgrade --refresh`.
- [ ] Ajouter une caméra fixe (webcam USB devant la table) pour l'apprentissage par imitation.
- [ ] Plus tard : enregistrer des démonstrations avec LeRobot, et vérifier dans le jumeau ce que
      produit un modèle entraîné avant de l'envoyer au vrai bras.

---

## Aide-mémoire des commandes

### Préparer un terminal

```bash
conda activate lerobot312
cd ~/Documents/Arm_bot/mon_projet_sofa_v3/mon_projet_sofa
```

### Ports et permissions

```bash
ls -la /dev/ttyACM*                        # ports présents
ls /dev/serial/by-id/                      # chemins fixes, avec les numéros de série
sudo chmod 666 /dev/ttyACM0 /dev/ttyACM1   # droits d'accès (après chaque branchement)
sudo usermod -aG dialout "$USER"           # solution définitive (se reconnecter ensuite)
python scripts/so101_bridge.py ports       # quel port est le leader, lequel est le follower
python scripts/so101_bridge.py swap        # échanger leader / follower si inversés
```

### LeRobot (calibration et téléopération classiques)

```bash
# Calibration complète (seulement si besoin)
lerobot-calibrate --teleop.type=so101_leader  --teleop.port=/dev/ttyACM0 --teleop.id=my_awesome_leader_arm
lerobot-calibrate --robot.type=so101_follower --robot.port=/dev/ttyACM1 --robot.id=my_awesome_follower_arm

# Restaurer une calibration écrasée : même commande, puis ENTRÉE à la question
# "Press ENTER to use provided calibration file..."  (ne PAS taper c)

# Téléopération sans jumeau
lerobot-teleoperate \
  --robot.type=so101_follower --robot.port=/dev/ttyACM1 --robot.id=my_awesome_follower_arm \
  --teleop.type=so101_leader  --teleop.port=/dev/ttyACM0 --teleop.id=my_awesome_leader_arm
```

Vérifiez les ports avec `so101_bridge.py ports` avant chaque commande LeRobot : `ttyACM0` et
`ttyACM1` peuvent s'échanger.

### SOFA (terminal 1)

```bash
./run_simulation.sh twin        # jumeau numérique (le plus utilisé)
./run_simulation.sh             # démo automatique
./run_simulation.sh angles      # suit scripts/angles.txt
./run_simulation.sh kinematic   # affiche angles.txt sans physique
./run_simulation.sh test        # test sans fenêtre (5 « OK » attendus)

python3 scripts/diagnose_display.py           # diagnostic de l'affichage
SO101_XWAYLAND=1 ./run_simulation.sh twin     # forcer le serveur X privé
SO101_GUI=batch ./run_simulation.sh twin      # la scène dans runSofa, sans fenêtre
```

Dans la vue : molette pour zoomer, clic gauche maintenu pour tourner, clic droit maintenu pour
déplacer ; Espace met en pause ou relance.

### Pont du jumeau (terminal 2, dossier `scripts/`)

```bash
python so101_bridge.py leader                # leader seul, aucun moteur alimenté (sans risque)
python so101_bridge.py calibrate             # calibration guidée du jumeau (SOFA ouvert)
python so101_bridge.py flip elbow_flex       # inverser le sens d'une articulation dans la simu
python so101_bridge.py teleop                # téléopération + jumeau
python so101_bridge.py teleop --record       # ... et enregistrement dans recordings/
python so101_bridge.py teleop --soft-start 4 # démarrage en douceur plus lent
python so101_bridge.py teleop --host 192.168.1.20   # SOFA sur un autre PC (Windows)
```

N'utilisez **pas** `--max-step` (follower lent et saccadé), et ne lancez jamais
`lerobot-teleoperate` en même temps que le pont.

### Analyse d'une session

```bash
python so101_compare.py recordings/session_AAAAMMJJ_HHMMSS.csv          # écarts + graphiques
python so101_compare.py recordings/session_AAAAMMJJ_HHMMSS.csv --fit    # + ajustement (2 à 5 min)
```

Les graphiques sont créés à côté du CSV : `…_comparaison.png` (les courbes) et `…_ecarts.png`
(l'écart simulation − réel).

### Envoyer des consignes à la simulation sans le robot (mode `angles`, dossier `scripts/`)

```bash
python send_angles.py 0 -45 60 30 0 20    # degrés : base épaule coude poignet rotation pince
python send_angles.py --wave              # mouvement continu
```

---

## Règles de sécurité et pièges à éviter

1. **À la question « Press ENTER to use provided calibration file »,** se demander d'abord si le
   bon bras est sur le bon port. Si on n'en est pas sûr : Ctrl+C, puis
   `so101_bridge.py ports`.
2. **Un seul programme par port série :** soit le pont, soit `lerobot-teleoperate`.
3. **Au démarrage de la téléopération,** mettre leader et follower dans une pose proche, avec de
   l'espace autour du follower.
4. **À l'arrêt (Ctrl+C),** le follower relâche ses moteurs et retombe : le tenir, ou le replier
   avant.
5. **Pas de `--max-step`.** Le démarrage en douceur suffit.
6. **Avant toute comparaison simulation / réel,** vérifier le sens de chaque articulation avec
   `calibrate` ou en mode `leader`.
