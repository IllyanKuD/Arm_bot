#!/usr/bin/env bash
# Lance la simulation SOFA du SO-ARM101 sous Linux (Fedora).
#
#   ./run_simulation.sh            # démo
#   ./run_simulation.sh twin       # jumeau numérique (avec so101_bridge.py dans un autre terminal)
#   ./run_simulation.sh angles     # suit scripts/angles.txt
#   ./run_simulation.sh test       # diagnostic : teste SOFA + la scène sans fenêtre
#
# Choix de l'interface : SO101_GUI=imgui (défaut), glfw, ou batch (sans fenêtre, 300 pas)
#   SO101_GUI=batch ./run_simulation.sh twin
# Serveur X : si celui de la session ne répond pas (Fedora/Wayland), un serveur Xwayland
# privé est lancé automatiquement dans sa propre fenêtre (SO101_XWAYLAND=auto, défaut).
#   SO101_XWAYLAND=1  : toujours utiliser le serveur privé      SO101_XWAYLAND=0 : jamais
# Lancement de secours sans runSofa (fenêtre ouverte par Python) :
#   SO101_LAUNCH=python ./run_simulation.sh twin
#
# SOFA est cherché dans $SOFA_ROOT, sinon dans ~/Documents/SOFA_v26.06.00_Linux_Python3.12/.
# Lancez-le de préférence avec l'environnement lerobot312 activé : SOFA utilise alors son
# Python 3.12 (avec numpy), la même version que les binaires SOFA.
set -euo pipefail

MODE="${1:-demo}"
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

if [[ -z "${SOFA_ROOT:-}" || ! -x "${SOFA_ROOT}/bin/runSofa" ]]; then
    SOFA_ROOT=""
    for c in "$HOME"/Documents/SOFA_*/SOFA_*/bin/runSofa "$HOME"/Documents/SOFA*/bin/runSofa \
             "$HOME"/SOFA*/bin/runSofa "$HOME"/SOFA*/SOFA*/bin/runSofa; do
        if [[ -x "$c" ]]; then SOFA_ROOT="$(dirname "$(dirname "$c")")"; break; fi
    done
fi
if [[ -z "${SOFA_ROOT:-}" || ! -x "${SOFA_ROOT}/bin/runSofa" ]]; then
    echo "SOFA introuvable. Indiquez son dossier : export SOFA_ROOT=/chemin/vers/SOFA_v26.06.00_Linux" >&2
    exit 1
fi
export SOFA_ROOT
SITE="$(find "$SOFA_ROOT/plugins" -type d -path '*SofaPython3*site-packages' 2>/dev/null | head -n1)"
export PYTHONPATH="${SITE}${PYTHONPATH:+:$PYTHONPATH}"

# Python 3.12 de l'environnement conda actif (numpy compris) pour le Python intégré à SOFA.
# On ne précharge QUE libpython : mettre tout $CONDA_PREFIX/lib dans LD_LIBRARY_PATH remplace
# des bibliothèques système (libstdc++, X11, OpenGL...) et peut empêcher la fenêtre de s'ouvrir.
PRELOAD=""
if [[ -n "${CONDA_PREFIX:-}" ]]; then
    for lib in "$CONDA_PREFIX"/lib/libpython3.12.so.1.0 "$CONDA_PREFIX"/lib/libpython3.12.so; do
        if [[ -e "$lib" ]]; then PRELOAD="$lib"; break; fi
    done
fi

export PYTHONUNBUFFERED=1            # messages Python affichés immédiatement
GUI="${SO101_GUI:-imgui}"

echo "SOFA_ROOT = $SOFA_ROOT"
echo "Mode      = $MODE   (interface : $GUI)"
cd "$HERE/scripts"

if [[ "$MODE" == "test" ]]; then
    unset PYTHONHOME
    echo "Python    = $(command -v python3) ($(python3 -c 'import sys; print(sys.version.split()[0])'))"
    exec python3 test_headless.py
fi

start_private_x() {
    local XSERVER="${SO101_XSERVER:-$(command -v Xwayland || echo /usr/bin/Xwayland)}"
    if [[ ! -x "$XSERVER" ]]; then
        echo "Xwayland introuvable. Installez-le : sudo dnf install xorg-x11-server-Xwayland" >&2
        exit 1
    fi
    local n XN=""
    for n in $(seq 20 60); do
        if [[ ! -e /tmp/.X11-unix/X$n && ! -e /tmp/.X$n-lock ]]; then XN=$n; break; fi
    done
    local variants=("-geometry 1400x900 -decorate" "-geometry 1400x900" "")
    [[ "$(basename "$XSERVER")" == "Xvfb" ]] && variants=("-screen 0 1400x900x24")
    local v i
    for v in "${variants[@]}"; do
        # shellcheck disable=SC2086
        "$XSERVER" ":$XN" $v -nolisten tcp > /tmp/so101_xserver.log 2>&1 &
        XPID=$!
        for i in $(seq 1 40); do
            sleep 0.25
            [[ -d /proc/$XPID ]] || break
            if DISPLAY=":$XN" python3 diagnose_display.py --quick; then
                export DISPLAY=":$XN"
                trap 'kill $XPID 2>/dev/null' EXIT
                echo "Serveur X privé démarré : DISPLAY=$DISPLAY ($(basename "$XSERVER") $v)"
                echo "SOFA va s'ouvrir dans la fenêtre de ce serveur."
                return 0
            fi
        done
        kill "$XPID" 2>/dev/null || true; wait "$XPID" 2>/dev/null || true
    done
    echo "Impossible de démarrer un serveur X privé. Journal :" >&2
    tail -n 15 /tmp/so101_xserver.log >&2
    exit 1
}

XMODE="${SO101_XWAYLAND:-auto}"
if [[ "$GUI" != "batch" && "$XMODE" != "0" ]]; then
    if [[ "$XMODE" == "1" ]]; then
        start_private_x
    elif ! python3 diagnose_display.py --quick; then
        echo "Le serveur X de la session ne répond pas (diagnostic : python3 scripts/diagnose_display.py)"
        start_private_x
    fi
fi

if [[ "${SO101_LAUNCH:-runsofa}" == "python" ]]; then
    unset PYTHONHOME
    echo "Lancement par Python ($(command -v python3))"
    set +e
    python3 so101_scene.py "$MODE"
    CODE=$?
else
    EXTRA=()
    [[ "$GUI" == "batch" ]] && EXTRA=(-n 300)
    set +e
    if [[ -n "$PRELOAD" ]]; then
        echo "Python    = $PRELOAD"
        PYTHONHOME="$CONDA_PREFIX" LD_PRELOAD="$PRELOAD" SO101_MODE="$MODE" \
            "$SOFA_ROOT/bin/runSofa" -l SofaPython3 -g "$GUI" "${EXTRA[@]}" so101_scene.py
    else
        SO101_MODE="$MODE" "$SOFA_ROOT/bin/runSofa" -l SofaPython3 -g "$GUI" "${EXTRA[@]}" so101_scene.py
    fi
    CODE=$?
fi

echo
echo "SOFA s'est arrêté (code de sortie : $CODE)"
if [[ $CODE -ne 0 && "$GUI" != "batch" ]]; then
    echo "Pistes : SO101_GUI=batch ./run_simulation.sh $MODE        (la scène sans fenêtre)"
    echo "         env -u WAYLAND_DISPLAY ./run_simulation.sh $MODE (forcer X11)"
    echo "         SO101_LAUNCH=python ./run_simulation.sh $MODE    (sans runSofa)"
fi
exit $CODE
