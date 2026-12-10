#!/bin/bash
# Baut den TIAGo-Pro-Workspace auf: Repos holen, Gazebo/MuJoCo ausklammern, Abhängigkeiten
# prüfen, bauen. Befehle mit sudo werden nur ausgegeben, nie selbst ausgeführt.
#
# Aufruf:  setup_workspace.sh <workspace> [--no-build] [--jobs N]
#   <workspace>  z. B. ~/tiago_pro_ws (wird angelegt, falls nötig)
#   --no-build   alles außer colcon build
#   --jobs N     colcon --parallel-workers (Standard 2, mehr braucht mehr RAM)
#
# Üblicher Ablauf auf einem neuen Rechner:
#   git clone https://github.com/Tunaccino/tiago_pro_isaac.git ~/tiago_pro_ws/src/tiago_pro_isaac
#   ~/tiago_pro_ws/src/tiago_pro_isaac/scripts/setup_workspace.sh ~/tiago_pro_ws

set -euo pipefail

usage() { sed -n '5,8p' "$0" | sed 's/^# \{0,1\}//'; exit 1; }

WS=""
BUILD=1
JOBS=2
while [ $# -gt 0 ]; do
  case "$1" in
    --no-build) BUILD=0 ;;
    --jobs) shift; [[ "${1:-}" =~ ^[0-9]+$ ]] || usage; JOBS=$1 ;;
    -h|--help) usage ;;
    -*) echo "Unbekannte Option: $1"; usage ;;
    *) [ -z "$WS" ] || usage; WS=$1 ;;
  esac
  shift
done
[ -n "$WS" ] || usage

PKG_DIR=$(cd "$(dirname "$0")/.." && pwd)
REPOS=$PKG_DIR/tiago_pro_jazzy.repos
mkdir -p "$WS/src"
WS=$(cd "$WS" && pwd)
SUDO_STEPS=()

echo "== 1/6 ROS 2 Jazzy"
if [ ! -f /opt/ros/jazzy/setup.bash ]; then
  echo "FEHLER: /opt/ros/jazzy/setup.bash fehlt. ROS 2 Jazzy installieren:"
  echo "  https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html"
  exit 1
fi
set +u; source /opt/ros/jazzy/setup.bash; set -u
echo "   ROS_DISTRO=$ROS_DISTRO"

echo "== 2/6 Werkzeuge"
MISSING=()
command -v vcs >/dev/null || MISSING+=(python3-vcstool)
command -v rosdep >/dev/null || MISSING+=(python3-rosdep)
command -v colcon >/dev/null || MISSING+=(python3-colcon-common-extensions)
if [ ${#MISSING[@]} -gt 0 ]; then
  echo "FEHLER: Es fehlen Werkzeuge. Bitte ausführen und das Skript erneut starten:"
  echo "  sudo apt install ${MISSING[*]}"
  exit 1
fi
echo "   vcs, rosdep, colcon vorhanden"

echo "== 3/6 Repos nach $WS/src ($REPOS)"
# --skip-existing: schon vorhandene Repos (z. B. dieses hier) bleiben unangetastet.
# Gits Hinweis "detached HEAD" (feste Commits) für diesen Aufruf abschalten.
GIT_CONFIG_COUNT=1 GIT_CONFIG_KEY_0=advice.detachedHead GIT_CONFIG_VALUE_0=false \
  vcs import --skip-existing --input "$REPOS" "$WS/src"

echo "== 4/6 COLCON_IGNORE (Gazebo- und MuJoCo-Teile werden nicht gebraucht)"
for d in tiago_pro_simulation pal_pro_gripper/pal_pro_gripper_simulation; do
  if [ -d "$WS/src/$d" ]; then
    touch "$WS/src/$d/COLCON_IGNORE"
    echo "   $d/COLCON_IGNORE"
  else
    echo "   WARNUNG: $WS/src/$d fehlt"
  fi
done

echo "== 5/6 rosdep"
if [ ! -d /etc/ros/rosdep/sources.list.d ]; then
  SUDO_STEPS+=("sudo rosdep init")
  echo "   rosdep ist nicht initialisiert (sudo rosdep init, siehe unten)"
else
  [ -d "$HOME/.ros/rosdep/sources.cache" ] || rosdep update --rosdistro jazzy
  # --simulate: nur anzeigen, was fehlt. Die Installation braucht sudo und bleibt beim Benutzer.
  MISSING_DEPS=$(cd "$WS" && rosdep install --from-paths src --ignore-src --rosdistro jazzy -y --simulate 2>&1 || true)
  if [ -n "$MISSING_DEPS" ]; then
    echo "$MISSING_DEPS" | sed 's/^/   /'
    SUDO_STEPS+=("cd $WS && rosdep install --from-paths src --ignore-src --rosdistro jazzy -y")
  else
    echo "   alle Abhängigkeiten installiert"
  fi
fi

echo "== 6/6 colcon build"
if [ ${#SUDO_STEPS[@]} -gt 0 ]; then
  echo "   übersprungen: erst die sudo-Schritte unten ausführen, dann das Skript erneut starten"
  BUILD=0
elif [ $BUILD -eq 1 ]; then
  (cd "$WS" && colcon build --symlink-install --parallel-workers "$JOBS")
else
  echo "   übersprungen (--no-build)"
fi

echo
echo "================ Zusammenfassung ================"
if [ ${#SUDO_STEPS[@]} -gt 0 ]; then
  echo "Bitte selbst ausführen (sudo), danach dieses Skript erneut starten:"
  for s in "${SUDO_STEPS[@]}"; do echo "  $s"; done
  [[ " ${SUDO_STEPS[*]} " == *"rosdep init"* ]] && echo "  rosdep update"
  exit 2
fi
if [ $BUILD -eq 0 ]; then
  echo "Bauen:"
  echo "  cd $WS && colcon build --symlink-install --parallel-workers $JOBS"
fi
cat <<EOF
Nächste Schritte:
  source $WS/install/setup.bash
  ros2 launch tiago_pro_isaac bringup.launch.py                    # lokal: Mock + Loopback-Simulator
  ros2 launch tiago_pro_isaac bringup.launch.py hardware:=isaac    # mit Isaac Sim
  cd $WS/src/tiago_pro_isaac && ros2 run tiago_pro_isaac export_urdf.py   # URDF für Isaac
Import in Isaac:  $PKG_DIR/docs/isaac_import_checklist.md
Ablauf im Lab:    $PKG_DIR/docs/lab_runbook.md
EOF
