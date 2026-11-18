# Simulation SO-ARM101 sous SOFA — Windows

## 1. Installation (une seule fois)

> **Important : placez le projet dans un chemin sans accents ni espaces**, par exemple
> `C:\Projets\mon_projet_sofa`. Un projet décompressé dans `Téléchargements` (accent !) peut
> empêcher SOFA de lire les meshes.

Ouvrez **Windows PowerShell** (pas besoin d'être administrateur) :

```powershell
# 1) Placer le projet
New-Item -ItemType Directory -Force C:\Projets | Out-Null
Expand-Archive "$env:USERPROFILE\Downloads\mon_projet_sofa.zip" -DestinationPath C:\Projets -Force
cd C:\Projets\mon_projet_sofa

# 2) Débloquer les scripts téléchargés depuis Internet
Get-ChildItem -Recurse | Unblock-File

# 3) Tout installer et tester (Python 3.12, VC++ 2022, numpy/scipy, SOFA, variables d'environnement)
powershell -ExecutionPolicy Bypass -File .\setup_windows.ps1
```

Le script se termine par un test SOFA sans fenêtre qui doit afficher :

```
1. Import de SOFA ... OK
2. Création de la scène ... OK
3. Lecture des meshes ... OK (... sommets)
4. Placement des meshes par SOFA ... OK (écart max 0.00 mm)
5. Mouvement : la pince s'est déplacée de ... cm en 2 s ... OK
```

Si vous avez déjà décompressé SOFA quelque part :
`.\setup_windows.ps1 -SofaRoot "D:\chemin\vers\SOFA_v26.06.00_Win64"`

### Ce que fait le script (si vous préférez le faire à la main)

| Étape | Commande / action |
|---|---|
| Python **3.12** 64 bits (version imposée par SOFA v26.06) | `winget install -e --id Python.Python.3.12 --scope user` |
| Visual C++ 2015-2022 Redistributable | `winget install -e --id Microsoft.VCRedist.2015+.x64` |
| numpy, scipy | `py -3.12 -m pip install numpy scipy` |
| SOFA v26.06 Windows | télécharger le `.zip` Win64 sur https://github.com/sofa-framework/sofa/releases/tag/v26.06.00, décompresser dans `C:\SOFA` |
| `SOFA_ROOT` | dossier de SOFA (celui qui contient `bin\runSofa.exe`) |
| `PYTHONPATH` | `%SOFA_ROOT%\plugins\SofaPython3\lib\python3\site-packages` |
| `Path` | ajouter `%SOFA_ROOT%\bin` |

Pour définir une variable à la main :
`[Environment]::SetEnvironmentVariable("SOFA_ROOT", "C:\SOFA\SOFA_v26.06.00_Win64", "User")`
puis **fermez et rouvrez PowerShell**.

## 2. Lancer la simulation

```powershell
cd C:\Projets\mon_projet_sofa
.\run_simulation.ps1              # démo : le bras enchaîne repos -> prise à gauche -> dépose à droite
.\run_simulation.ps1 angles       # le bras suit scripts\angles.txt
.\run_simulation.ps1 torques      # couples moteurs lus dans scripts\torques.txt
.\run_simulation.ps1 kinematic    # affiche angles.txt directement, sans physique
.\run_simulation.ps1 demo -Python   # lancement direct par Python (déconseillé : vue parfois vide)
```

Dans la fenêtre : clic gauche + glisser pour tourner, molette pour zoomer.
La simulation est lancée par `runSofa` et démarre automatiquement (sinon bouton **▶** en haut
ou touche **Espace**). Elle tourne en temps réel ; les triangles orange à côté des
`RequiredPlugin` dans le Scene Graph sont des avertissements sans gravité.
La console affiche les angles toutes les secondes.

## 3. Piloter le bras (mode `angles`)

Lancez `.\run_simulation.ps1 angles`, puis dans **un deuxième PowerShell** :

```powershell
cd C:\Projets\mon_projet_sofa\scripts
py -3.12 send_angles.py 0 -45 60 30 0 20      # degrés : pan lift elbow wrist_flex wrist_roll gripper
py -3.12 send_angles.py 0 0 0 0 0 0           # milieu des courses
py -3.12 send_angles.py --wave                # mouvement continu (Ctrl+C pour arrêter)
py -3.12 send_angles.py --torques 0.3 0 0 0 0 0   # pour le mode torques
```

Vous pouvez aussi écrire `angles.txt` depuis n'importe quel programme : 6 nombres en radians,
ou précédés de `deg` pour des degrés (ex. `deg 0 -45 60 30 0 20`). La convention d'angles est
celle du URDF « new calib » : 0 = milieu de la course de chaque articulation.

## 4. Fichiers

| Fichier | Rôle |
|---|---|
| `scripts/so101_scene.py` | scène SOFA (rendu des 17 pièces, contrôleur, modes) |
| `scripts/so101_kinematics.py` | cinématique lue directement dans `SO101/so101_new_calib.urdf` |
| `scripts/so101_dynamics.py` | physique : gravité, inerties URDF, Coriolis, servos STS3215, butées, sol |
| `scripts/so101_io.py` | lecture/écriture robuste de `angles.txt` / `torques.txt` |
| `scripts/send_angles.py` | envoi de consignes depuis un autre terminal |
| `scripts/test_headless.py` | test SOFA sans fenêtre |
| `setup_windows.ps1`, `run_simulation.ps1` | installation et lancement |

## 5. Bugs corrigés

1. **`so101_kinematics.py` était écrasé** par une copie d'un script de scène : il ne contenait plus
   `make_T`, `JOINTS`, `LINK_MESH`, etc., et s'importait lui-même → plantage immédiat de la scène.
   Il est reconstruit à partir du URDF et vérifié contre le modèle MuJoCo officiel (écart < 0,02 mm).
2. **Pièces mal placées** (visible sur votre vidéo Linux) : `RigidMapping` interprétait très probablement les sommets des STL comme des coordonnées
   monde (`globalToLocalCoords` vaut `True` par défaut). Corrigé avec `globalToLocalCoords=False`.
3. **Une seule pièce par segment** affichée au lieu des 17 du URDF (moteurs, supports, pince).
4. **Lancement** : la vue 3D reste vide quand la scène est lancée par `python` sous Windows ;
   `run_simulation.ps1` utilise donc `runSofa`. Avant : `runSofa` sans `-l SofaPython3` (« extension (py) is only supported if the plugin
   SofaPython3 is loaded »), et interface `glfw` nue sans boutons, simulation en pause.
5. **Physique** : sans inertie des moteurs (armature), le modèle était raide et instable ; pas de
   termes de Coriolis ; couple max 10 N·m au lieu de 2,94 N·m (STS3215) ; pas de mode position,
   alors que le vrai robot est piloté en position. Tout est désormais repris des paramètres officiels.
6. **Lecture des fichiers** : un fichier en cours d'écriture (fréquent sous Windows) remettait tous les
   couples à zéro → à-coups. On garde maintenant la dernière valeur valide.
7. **Caméra** : axe Y vers le haut par défaut alors que le robot est en Z vers le haut.

## 6. Dépannage

| Symptôme | Solution |
|---|---|
| `ImportError: DLL load failed` à l'import de Sofa | `SOFA_ROOT` absent ou faux, Visual C++ non installé, ou mauvaise version de Python : il faut **3.12** (`py -3.12 --version`) |
| `No module named 'Sofa'` | `PYTHONPATH` doit pointer vers `...\plugins\SofaPython3\lib\python3\site-packages` ; rouvrir PowerShell |
| « l'exécution de scripts est désactivée » | `powershell -ExecutionPolicy Bypass -File .\run_simulation.ps1` ou `Set-ExecutionPolicy -Scope CurrentUser RemoteSigned` |
| Fenêtre noire / meshes absents | projet dans un chemin avec accents → le déplacer dans `C:\Projets` |
| `python` ouvre le Microsoft Store | utilisez `py -3.12` (ou désactivez les « alias d'exécution d'application » dans les paramètres Windows) |
| Le téléchargement de SOFA échoue | télécharger le zip Win64 à la main (lien ci-dessus) puis `.\setup_windows.ps1 -SofaRoot "..."` |
