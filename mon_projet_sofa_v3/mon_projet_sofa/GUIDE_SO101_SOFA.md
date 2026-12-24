# Guide — Simulation du bras SO-ARM101 sous SOFA (Windows)

Projet : `C:\Users\ILLYA\Desktop\Arm_bot\mon_projet_sofa`
SOFA : `C:\SOFA\SOFA_v26.06.00_Win64` · Python : 3.12

---

## 1. Démarrage rapide

Ouvrir **Windows PowerShell**, puis :

```powershell
cd "C:\Users\ILLYA\Desktop\Arm_bot\mon_projet_sofa"
.\run_simulation.ps1
```

Une fenêtre SOFA s'ouvre et le bras enchaîne une démo en boucle : position repliée, prise à
gauche, transport, dépose à droite.

> Si PowerShell refuse le script, utilisez la forme longue, qui marche toujours :
> `powershell -ExecutionPolicy Bypass -File .\run_simulation.ps1`

---

## 2. Les modes de simulation

| Commande | Ce que fait le bras |
|---|---|
| `.\run_simulation.ps1` ou `.\run_simulation.ps1 demo` | Démo automatique en boucle |
| `.\run_simulation.ps1 angles` | Va aux angles demandés dans `scripts\angles.txt`, comme le vrai robot piloté en position |
| `.\run_simulation.ps1 torques` | Reçoit directement les couples moteurs de `scripts\torques.txt` (N·m) |
| `.\run_simulation.ps1 kinematic` | Prend instantanément la pose de `angles.txt`, sans physique (juste pour visualiser) |
| `.\run_simulation.ps1 twin` | Jumeau numérique : reçoit le vrai bras via `so101_bridge.py` (voir section 9) |

Sous Linux / Fedora, même chose avec `./run_simulation.sh <mode>`.

Le mode `angles` est celui à utiliser pour piloter le bras.

Dans les modes `demo`, `angles` et `torques`, la physique est complète : gravité, masses et
inerties réelles du URDF, servos Feetech STS3215 (couple max 2,94 N·m, frottements), butées
mécaniques et contact avec le sol.

---

## 3. Piloter le bras

1. **Fenêtre PowerShell n°1** : lancer la simulation en mode `angles`.
   ```powershell
   cd "C:\Users\ILLYA\Desktop\Arm_bot\mon_projet_sofa"
   .\run_simulation.ps1 angles
   ```
2. **Fenêtre PowerShell n°2** : envoyer des consignes.
   ```powershell
   cd "C:\Users\ILLYA\Desktop\Arm_bot\mon_projet_sofa\scripts"
   py312 send_angles.py 0 -45 60 30 0 20
   ```

### Ordre des 6 valeurs

| # | Articulation | Rôle | Plage (degrés) |
|---|---|---|---|
| 1 | `shoulder_pan` | rotation de la base (négatif = gauche, positif = droite) | −110 → +110 |
| 2 | `shoulder_lift` | épaule (négatif = vers l'avant/le bas) | −100 → +100 |
| 3 | `elbow_flex` | coude | −97 → +97 |
| 4 | `wrist_flex` | flexion du poignet | −95 → +95 |
| 5 | `wrist_roll` | rotation du poignet | −157 → +163 |
| 6 | `gripper` | pince (0 = fermée, ~60 = bien ouverte) | −10 → +100 |

**0 = milieu de la course** de chaque articulation (calibration « new calib »). Avec tout à 0, le
bras forme un L : bras vertical, avant-bras horizontal.

### Exemples de consignes

```powershell
py312 send_angles.py 0 0 0 0 0 0                 # pose de référence en L
py312 send_angles.py 0 -100 90 55 0 0            # position repliée (repos)
py312 send_angles.py -45 8.6 6.2 75.2 0 60       # pince ouverte, posée à gauche près de la table
py312 send_angles.py -45 8.6 6.2 75.2 0 0        # ... et fermée
py312 send_angles.py 45 7 -11 94 90 0            # à droite, poignet tourné de 90°
py312 send_angles.py --wave                      # mouvement continu (Ctrl+C pour arrêter)
py312 send_angles.py --rad 0 -0.8 1 0.5 0 0.3    # mêmes consignes, en radians
py312 send_angles.py --torques 0.3 0 0 0 0 0     # pour le mode torques (N·m)
```

Une consigne hors plage n'est pas refusée : elle est ramenée à la butée.

### Piloter depuis votre propre programme

Il suffit d'écrire le fichier `scripts\angles.txt` (ou `torques.txt`). La simulation le relit à
chaque pas de calcul, toutes les 20 ms.

- **Format** : 6 nombres séparés par des espaces.
- **Unités** : radians par défaut. Faites précéder les nombres du mot `deg` pour des degrés.
- **Exemple** : `deg 0 -45 60 30 0 20`

En Python, utilisez de préférence la fonction prévue : elle écrit le fichier sans risque que la
simulation lise un fichier à moitié écrit.

```python
import sys
sys.path.insert(0, r"C:\Users\ILLYA\Desktop\Arm_bot\mon_projet_sofa\scripts")
from so101_io import write_values

write_values(r"C:\Users\ILLYA\Desktop\Arm_bot\mon_projet_sofa\scripts\angles.txt",
             [0, -45, 60, 30, 0, 20], degrees=True)
```

Si le fichier est absent ou mal formé, la simulation garde simplement la dernière consigne valide.

---

## 4. Utiliser la fenêtre SOFA

| Zone | Rôle |
|---|---|
| **Viewport** (centre) | Vue 3D. Clic gauche + glisser pour tourner, clic droit + glisser pour déplacer, molette pour zoomer. |
| **Scene Graph** (gauche) | Arbre de la scène. Le bras est dans `SO101` → un nœud par segment → un nœud par pièce (`mesh0`, `mesh1`…). `SO101Controller` est le code Python qui calcule la physique. |
| **Selection details** (droite) | Paramètres de l'élément sélectionné. Exemple : `SO101 → gripper_link → mesh0 → dof` → `States` → `position` donne la position de la pince en temps réel. |
| **Log** (bas) | Messages de SOFA. |
| **Barre du haut** | ▶ / ⏸ lecture / pause · ⏭ avancer d'un pas · ⟳ remettre à zéro |
| **Time / FPS** (haut droite) | Temps simulé et images par seconde |

- **Console PowerShell** : les angles du bras (en degrés) s'y affichent toutes les secondes.
- **Messages sans gravité** à ignorer :
  - les triangles orange à côté des `RequiredPlugin` ;
  - les lignes `[ERROR] Cannot set window position/size from settings` ;
  - `There is no camera in this scene, I created one`.

---

## 5. Les fichiers du projet

```
mon_projet_sofa\
├─ run_simulation.ps1        lance la simulation (runSofa) sous Windows
├─ run_simulation.sh         lance la simulation (runSofa) sous Linux / Fedora
├─ setup_windows.ps1         installation complète + tests
├─ README_WINDOWS.md         notes d'installation et liste des bugs corrigés
├─ GUIDE_SO101_SOFA.md       ce guide
├─ SO101\                    modèle du robot (URDF, MuJoCo, meshes STL)
└─ scripts\
   ├─ so101_scene.py         scène SOFA : affichage, contrôleur, modes, démo
   ├─ so101_kinematics.py    cinématique lue dans SO101\so101_new_calib.urdf
   ├─ so101_dynamics.py      physique : gravité, inerties, servos, butées, sol
   ├─ so101_io.py            lecture/écriture robuste des fichiers de consignes
   ├─ send_angles.py         envoi de consignes depuis un terminal
   ├─ test_headless.py       test de SOFA sans fenêtre
   ├─ so101_bridge.py        pont bras réel (LeRobot) -> SOFA, enregistrement des sessions
   ├─ so101_twin.py          conversion LeRobot <-> simulation, envoi UDP, fichiers CSV
   ├─ so101_compare.py       comparaison simulation / réel, ajustement des paramètres
   ├─ twin_config.json       sens et décalages des articulations (créé au 1er lancement)
   ├─ recordings\            sessions enregistrées (.csv) et graphiques
   ├─ angles.txt             consignes d'angles (mode angles / kinematic)
   └─ torques.txt            consignes de couples (mode torques)
```

### Réglages utiles

| Où | Réglage | Effet |
|---|---|---|
| `so101_scene.py` → `DEMO` | liste `(durée, [6 angles en degrés])` | Modifier ou ajouter des poses à la démo |
| `so101_scene.py` → `SHOW_FRAMES` | `True` | Affiche un repère rouge/vert/bleu sur chaque pièce |
| `so101_scene.py` → `root.dt` | `0.02` | Pas de temps SOFA (s) |
| Variable `SO101_REALTIME` | `$env:SO101_REALTIME="0"` | Calcul aussi vite que possible au lieu du temps réel |
| `so101_dynamics.py` → `SERVO_KP`, `SERVO_KV`, `MAX_TORQUE` | gains et couple max du servo | Rendre le bras plus ou moins réactif / puissant |
| `so101_dynamics.py` → `ARMATURE`, `DAMPING`, `FRICTION` | inertie moteur, frottements | Paramètres STS3215 (repris du modèle MuJoCo officiel) |

Après une modification, fermez SOFA et relancez `.\run_simulation.ps1`.

---

## 6. Commandes de vérification

```powershell
cd "C:\Users\ILLYA\Desktop\Arm_bot\mon_projet_sofa\scripts"

py312 test_headless.py          # test complet de SOFA sans fenêtre (doit afficher 5 « OK »)
py312 so101_kinematics.py       # liste articulations / liens / meshes, position de la pince à 0
py312 --version                 # doit afficher Python 3.12.x
echo $env:SOFA_ROOT             # C:\SOFA\SOFA_v26.06.00_Win64
echo $env:PYTHONPATH            # ...\plugins\SofaPython3\lib\python3\site-packages
Get-MpComputerStatus | Select-Object SmartAppControlState   # doit être Off
```

Pour tout réinstaller ou réparer (sans risque, le script peut être relancé autant de fois que
nécessaire) :

```powershell
cd "C:\Users\ILLYA\Desktop\Arm_bot\mon_projet_sofa"
.\setup_windows.ps1
```

---

## 7. Problèmes rencontrés et solutions

### `py` ou `py312` n'est pas reconnu

- **`py`** : le lanceur Python officiel n'a pas été installé. On ne s'en sert pas, `py312` le remplace.
- **`py312`** : le profil PowerShell qui définit ce raccourci n'est pas chargé.
  - Dans la fenêtre actuelle : `. $PROFILE` (un point, un espace, puis `$PROFILE`).
  - Si ça ne suffit pas : `Set-ExecutionPolicy -Scope CurrentUser RemoteSigned`, puis rouvrir PowerShell.
  - Pour vérifier le contenu du profil : `Get-Content $PROFILE`.
  - Solution qui marche toujours, avec le chemin complet :
    `& "$env:LOCALAPPDATA\Programs\Python\Python312\python.exe" send_angles.py ...`
- Si le profil a été effacé, le recréer :
  ```powershell
  New-Item -ItemType File -Force $PROFILE | Out-Null
  Add-Content $PROFILE 'Set-Alias py312 "$env:LOCALAPPDATA\Programs\Python\Python312\python.exe"'
  . $PROFILE
  ```

### « l'exécution de scripts est désactivée sur ce système »

- **Correction durable** : `Set-ExecutionPolicy -Scope CurrentUser RemoteSigned`, puis rouvrir PowerShell.
- **Ponctuellement** : `powershell -ExecutionPolicy Bypass -File .\run_simulation.ps1`.
- **Fichiers téléchargés bloqués** : `Get-ChildItem -Recurse | Unblock-File` dans le dossier du projet.

### `No module named 'Sofa'`

Les variables d'environnement ne sont pas chargées dans cette fenêtre. C'est le cas d'une fenêtre
ouverte avant l'installation.

- **Le plus simple** : fermer et rouvrir PowerShell.
- **Ou, dans la fenêtre actuelle** :
  ```powershell
  $env:SOFA_ROOT  = [Environment]::GetEnvironmentVariable("SOFA_ROOT", "User")
  $env:PYTHONPATH = [Environment]::GetEnvironmentVariable("PYTHONPATH", "User")
  $env:Path = [Environment]::GetEnvironmentVariable("Path", "User") + ";" + [Environment]::GetEnvironmentVariable("Path", "Machine")
  ```

### « DLL load failed … Une stratégie de contrôle d'application a bloqué ce fichier »

C'est le **Contrôle intelligent des applications** (Smart App Control) de Windows 11 : il bloque
les fichiers de SOFA, qui n'ont pas de signature numérique.

1. Vérifier : `Get-MpComputerStatus | Select-Object SmartAppControlState` (`On` ou `Eval` = bloquant).
2. Désactiver : `start windowsdefender://appbrowser`, puis **Paramètres du Contrôle intelligent
   des applications**, puis **Désactivé**. Redémarrer le PC si l'état ne passe pas à `Off`.
3. Réactiver ce contrôle plus tard bloquera de nouveau SOFA.

### La fenêtre SOFA s'ouvre mais la vue 3D reste vide (fond damier « SOFA »)

La scène a été lancée par Python (`python so101_scene.py` ou `run_simulation.ps1 -Python`). Sous
Windows, ce mode ne dessine rien. Utilisez `.\run_simulation.ps1`, qui passe par `runSofa`.

Si la vue reste vide même avec `runSofa` :

- **Tester une démo SOFA** : `& "$env:SOFA_ROOT\bin\runSofa.exe" -g imgui`.
  - Si elle ne s'affiche pas non plus, le problème vient de la carte graphique : mettre à jour les pilotes.
- **Afficher les repères** : mettre `SHOW_FRAMES = True` dans `so101_scene.py` pour voir où sont les pièces.
- **Recadrer la vue** : molette pour dézoomer, clic gauche + glisser pour chercher le bras.

### Le bras ne bouge pas

- **Rien n'avance** :
  - Le temps (« Time », en haut à droite) avance-t-il ? Sinon, cliquez sur ▶ ou appuyez sur Espace.
- **Le temps avance mais le bras reste immobile** (en mode `angles`) :
  - Avez-vous envoyé une consigne ? Les angles s'affichent dans la console toutes les secondes.
  - `angles.txt` contient-il bien 6 nombres ? Une consigne mal formée est ignorée (la dernière valeur valide est gardée).
- **`send_angles.py` ne fait rien** :
  - La simulation est-elle en mode `demo` ? Ce mode ignore `angles.txt` : relancez-la avec `.\run_simulation.ps1 angles`.

### Le bras retombe ou s'effondre

Vous êtes probablement en mode `torques` avec des couples nuls : c'est normal, rien ne retient le
bras contre la gravité. Pour qu'il tienne sa pose, utilisez le mode `angles`.

### Le bras va trop vite ou trop lentement

- **Vitesse normale** : par défaut, la simulation est calée sur le temps réel.
- **Trop lent** : si le PC n'arrive pas à suivre, « Time » avance moins vite que l'horloge.
  - Fermez les autres programmes.
  - Ou augmentez `root.dt`, par exemple à `0.03`.
- **Trop rapide** : vérifiez que `SO101_REALTIME` ne vaut pas `0` (`echo $env:SO101_REALTIME`).

### `Mesh introuvable` ou pièces manquantes

- Le dossier `SO101` doit être à côté du dossier `scripts`, dans `mon_projet_sofa`.
- Évitez les chemins avec accents, par exemple `Téléchargements`.

### « La simulation a divergé (NaN/inf) → remise à zéro »

La physique a explosé numériquement, en général à cause de couples énormes ou de paramètres
modifiés dans `so101_dynamics.py`. Le bras repart de la pose 0. Revenez aux valeurs d'origine,
ou augmentez `n_substeps` dans `dynamics_step`.

### `run_simulation.ps1` dit « SOFA_ROOT n'est pas défini »

L'installation n'a pas enregistré les variables d'environnement. Relancez `.\setup_windows.ps1`.

---

## 8. Ce qui a été corrigé par rapport à la version Linux

1. **`so101_kinematics.py`** avait été écrasé par une copie d'un autre script : il ne contenait plus
   rien d'utile, ce qui faisait planter la scène. Il a été reconstruit à partir du URDF et vérifié
   contre le modèle MuJoCo officiel (écart < 0,02 mm).
2. **Affichage** :
   - une seule pièce par segment était affichée au lieu des 17 ;
   - les pièces étaient mal placées (`RigidMapping`).
3. **Physique** :
   - il manquait l'inertie des moteurs et les termes de Coriolis ;
   - le couple maximal était faux (10 au lieu de 2,94 N·m) ;
   - il n'y avait pas de pilotage en position, alors que le vrai robot fonctionne ainsi.
4. **Lancement** :
   - sous Linux, `runSofa` était lancé sans le plugin Python ;
   - l'ancienne interface n'avait pas de boutons et démarrait en pause ;
   - sous Windows, le lancement par Python laissait la vue vide.
5. **Fichiers de consignes** : un fichier en cours d'écriture remettait tous les couples à zéro.
6. **Orientation** : SOFA affiche avec l'axe Y vers le haut et le robot est construit avec Z vers le
   haut. L'affichage est tourné pour que le bras apparaisse debout ; la physique, elle, reste dans
   le repère du robot.

---

## 9. Jumeau numérique : le vrai bras dans SOFA

### Le principe

```
 bras leader ─┐                                        ┌─> SOFA, mode twin
              ├─> so101_bridge.py (env. lerobot312) ───┤     jaune : simulation (mêmes consignes que le vrai)
 bras follower┘     lit les angles, pilote le follower │     bleu transparent : vrai bras (mesures)
                    envoie tout en UDP (port 5005)     └─> recordings/*.csv -> so101_compare.py
```

- **Le bras jaune** est la simulation : il reçoit exactement les mêmes consignes que le vrai
  follower (celles du leader) et les suit avec la physique simulée (gravité, servos).
- **Le bras bleu transparent** est le vrai follower, affiché à partir de ses mesures.
- **Si les deux se superposent**, la simulation est fidèle. Sinon, l'écart montre ce qui manque
  au modèle (servo trop raide, frottement, retard…).

Le pont fait aussi la téléopération : **ne lancez pas `lerobot-teleoperate` en même temps**,
un port série ne peut être ouvert que par un seul programme.

### Étape 1 — Ouvrir SOFA en mode jumeau (terminal 1)

```bash
conda activate lerobot312
cd ~/chemin/vers/mon_projet_sofa
chmod +x run_simulation.sh          # une seule fois
./run_simulation.sh twin
```

La console affiche `Jumeau : en attente du pont (port UDP 5005)...`.

### Étape 2 — Brancher le leader seul (terminal 2, sans risque)

```bash
conda activate lerobot312
cd ~/chemin/vers/mon_projet_sofa/scripts
sudo chmod 666 /dev/ttyACM0 /dev/ttyACM1
python so101_bridge.py ports        # retrouve leader et follower par numéro de série
python so101_bridge.py leader
```

- **Ce qui se passe :** en mode `leader`, aucun moteur n'est alimenté. Vous bougez le leader à la
  main et le bras jaune le suit dans SOFA.
- **Les ports :** le pont trouve tout seul les ports grâce aux numéros de série, rangés dans
  `scripts/twin_config.json` : `5C94084275` pour le leader, `5C93131519` pour le follower
  (vérifié le 24/12 : c'est l'inverse de l'ancien guide LeRobot). L'inversion `ttyACM0` / `ttyACM1`
  ne pose donc plus de problème.
- **Vérifier les rôles :** bougez le **leader** à la main, les valeurs doivent changer. Si elles
  changent quand vous bougez le follower, tapez `python so101_bridge.py swap`.
- **Sécurité :** le pont ne lance jamais de calibration et n'écrit jamais dans les moteurs. Si un
  bras ne correspond pas à sa calibration, il s'arrête au lieu de poser la question
  « Press ENTER to use provided calibration file ».

### Étape 3 — Vérifier le sens de chaque articulation (indispensable)

Rien ne garantit que le sens des moteurs de LeRobot soit le même que celui du modèle 3D.

1. Toujours en mode `leader`, bougez **une seule articulation à la fois** sur le leader.
2. Comparez avec le bras jaune dans SOFA. S'il tourne dans le sens opposé, inversez cette
   articulation (dans un 3e terminal) :
   ```bash
   python so101_bridge.py flip elbow_flex     # ou shoulder_pan, shoulder_lift, wrist_flex, wrist_roll
   ```
   Le changement est pris en compte en moins d'une seconde, sans rien relancer.
3. Pour un décalage constant (le bras jaune penche toujours de quelques degrés de plus), ou une
   pince mal calée, modifiez `scripts/twin_config.json` :
   - `offset_deg` : décalage en degrés, articulation par articulation ;
   - `deg_at_0` / `deg_at_100` : angle de la pince pour 0 et 100 côté LeRobot.

   Ce fichier est relu automatiquement.

Faites cette vérification avant toute comparaison : avec une articulation inversée, la gravité
agit à l'envers dans la simulation et toutes les mesures d'écart sont faussées.

### Étape 4 — Téléopération avec le jumeau

Arrêtez le mode leader (Ctrl+C), puis :

```bash
python so101_bridge.py teleop                 # comme lerobot-teleoperate, + envoi à SOFA
python so101_bridge.py teleop --record        # ... et enregistre la session
python so101_bridge.py teleop --max-step 10   # limite les à-coups du follower (sécurité)
```

- **Dans SOFA :** le bras bleu (réel) apparaît. Toutes les secondes, la console de SOFA affiche
  l'écart maximal simulation/réel pour chaque articulation.
- **Dans le terminal du pont :** il affiche à la fois les angles du leader, ceux du follower et
  leur écart, comme un tableau de bord.
- **Attention à l'arrêt :** comme avec `lerobot-teleoperate`, à l'arrêt (Ctrl+C) le follower
  relâche ses moteurs et retombe. Tenez-le, ou posez-le en position repliée avant.

### Étape 5 — Analyser une session

```bash
python so101_compare.py recordings/session_20261224_150000.csv
python so101_compare.py recordings/session_20261224_150000.csv --fit
```

- **Sans `--fit` :** le script rejoue la session dans la simulation et affiche l'écart par
  articulation. Il produit aussi deux graphiques dans `recordings/` :
  - `..._comparaison.png` : les courbes de la consigne, du vrai bras et de la simulation ;
  - `..._ecarts.png` : l'écart simulation − réel seul, plus lisible.
- **Avec `--fit` :** le script cherche la raideur des servos, le frottement et le retard qui
  collent le mieux à votre robot (2 à 5 minutes de calcul). Il indique ensuite les valeurs à
  recopier dans `so101_dynamics.py`.

Conseils pour une session utile (30 à 60 s) :
- **Mouvements variés :** alternez des gestes rapides et des pauses.
- **Gravité :** tenez le bras tendu à l'horizontale quelques secondes, c'est ce qui la sollicite
  le plus.
- **Pince :** évitez de serrer un objet pendant l'enregistrement, sinon elle reste bloquée et
  fausse la comparaison.

Comment lire les colonnes du tableau :

| Colonne | Signification |
|---|---|
| `simu-réel` | Écart entre simulation et vrai bras. C'est le chiffre à faire baisser. |
| `consigne-réel` | De combien le vrai bras « traîne » derrière le leader. |
| `consigne-simu` | De combien la simulation traîne derrière le leader. Si elle traîne beaucoup moins que le réel, ses servos sont trop raides. |

### Restaurer une calibration écrasée

Si LeRobot a demandé « Press ENTER to use provided calibration file » alors que le mauvais bras était
branché, et que vous avez appuyé sur Entrée, la calibration de l'autre bras a été écrite dans ses
moteurs. Pour remettre la bonne :

```bash
python so101_bridge.py ports          # note le port du follower (ex. /dev/ttyACM1)
lerobot-calibrate --robot.type=so101_follower --robot.port=/dev/ttyACM1 --robot.id=my_awesome_follower_arm
```

- **Si LeRobot pose la question** « Press ENTER to use provided calibration file… » : cette fois le
  bon bras est branché, appuyez sur **Entrée**. Le fichier du follower est réécrit dans ses moteurs.
- **Si la question n'apparaît pas**, les moteurs correspondent déjà au fichier, rien à faire.

Même chose pour le leader avec `--teleop.type=so101_leader --teleop.port=... --teleop.id=my_awesome_leader_arm`.

Avec `lerobot-teleoperate`, utilisez des chemins qui ne changent jamais, au lieu de `ttyACM0` / `ttyACM1` :

```bash
ls /dev/serial/by-id/     # un nom contient 5C93131519 (follower), l'autre 5C94084275 (leader)
```

### SOFA ne s'ouvre pas sous Fedora

```bash
./run_simulation.sh test                   # 1. SOFA + la scène, sans fenêtre (5 « OK » attendus)
SO101_GUI=batch ./run_simulation.sh twin   # 2. la scène dans runSofa, sans fenêtre
SO101_GUI=glfw ./run_simulation.sh twin    # 3. autre interface graphique
env -u WAYLAND_DISPLAY ./run_simulation.sh twin   # 4. force X11 (utile sous Wayland)
```

- **Si l'étape 1 échoue**, c'est l'installation de SOFA ou de Python.
- **Si 1 et 2 marchent mais qu'aucune fenêtre n'apparaît**, c'est l'affichage : essayez les étapes 3 et 4.

### Avec deux ordinateurs (robot sur Fedora, SOFA sur le PC Windows)

1. **Trouver l'adresse IP du PC Windows :** dans PowerShell, `ipconfig`, ligne « Adresse IPv4 »,
   par exemple `192.168.1.20`.
2. **Autoriser le port UDP 5005 dans le pare-feu Windows** (PowerShell **administrateur**, une
   seule fois) :
   ```powershell
   New-NetFirewallRule -DisplayName "SO101 jumeau" -Direction Inbound -Protocol UDP -LocalPort 5005 -Action Allow
   ```
3. **Sur Windows :** `.\run_simulation.ps1 twin`.
4. **Sur Fedora :** `python so101_bridge.py teleop --host 192.168.1.20`.

### Dépannage du jumeau

| Symptôme | Solution |
|---|---|
| SOFA reste sur « en attente du pont » | Le pont tourne-t-il ? Même port des deux côtés (`--udp-port` / `SO101_UDP_PORT`) ? Avec deux PC : bonne adresse `--host` et pare-feu ouvert. |
| `Pas le droit d'accéder à /dev/ttyACM…` | `sudo chmod 666 /dev/ttyACM0 /dev/ttyACM1`, ou `sudo usermod -aG dialout $USER` puis se reconnecter. |
| Les valeurs du pont bougent quand on bouge le follower (en mode `leader`) | Rôles inversés : `python so101_bridge.py swap`. |
| `ARRÊT : le bras branché sur … ne correspond pas à la calibration` | Bras inversés (`swap`) ou calibration écrasée (« Restaurer une calibration écrasée » ci-dessus). |
| `Port du leader introuvable` | `python so101_bridge.py ports`. Si les numéros de série ne sont pas trouvés, donnez les ports à la main : `--leader-port /dev/ttyACM1 --follower-port /dev/ttyACM0`. |
| `LeRobot introuvable` | `conda activate lerobot312` avant de lancer le pont. |
| Avertissement `use_degrees` au démarrage | LeRobot trop ancien, les valeurs ne sont peut-être pas en degrés : `pip install -U lerobot`. |
| Le bras jaune tourne à l'envers | `python so101_bridge.py flip <articulation>` (étape 3). |
| Décalage constant entre bleu et jaune | `offset_deg` dans `twin_config.json`. |
| Bleu et jaune bien superposés à l'arrêt, mais le bleu en retard en mouvement | Normal : le vrai servo est plus lent. Enregistrez une session et lancez `so101_compare.py --fit`. |
| `./run_simulation.sh` : SOFA introuvable | `export SOFA_ROOT=~/Documents/SOFA_v26.06.00_Linux_Python3.12/SOFA_v26.06.00_Linux` |
| SOFA ne démarre pas sous Fedora (erreur `libpython3.12`) | Lancez `./run_simulation.sh` avec `conda activate lerobot312` fait avant : le script utilise alors le Python 3.12 de cet environnement. |
