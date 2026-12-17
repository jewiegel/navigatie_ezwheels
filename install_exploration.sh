#!/usr/bin/env bash
# Installeert en bouwt alles voor frontier-exploratie op de echte robot.
# Draai IN de robot-container (ez-way-v2-ros2-iron-amr), vanuit elke map:
#   bash <workspace>/src/navigatie_ezwheels/install_exploration.sh
# Vereist internet (apt + git clone). Daarna: zie de tekst aan het eind.
set -euo pipefail

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="$(cd "$REPO/../.." && pwd)"
FRONTIER_URL=https://github.com/mertgulerx/frontier-exploration-ros2.git
FRONTIER_COMMIT=11864e4ac6789dc81fd71bad51e43339c01deca2   # getest in de sim
FRONTIER_DIR="$WS/src/frontier-exploration-ros2"
# In containers is de repo vaak van een andere gebruiker; git 2.34 accepteert safe.directory
# alleen uit de globale config, dus tijdelijk een eigen globale config (de echte blijft onaangeroerd).
GITCFG="$(mktemp)"; trap 'rm -f "$GITCFG"' EXIT
printf '[safe]\n\tdirectory = %s\n' "$FRONTIER_DIR" > "$GITCFG"
fgit() { GIT_CONFIG_GLOBAL="$GITCFG" git -C "$FRONTIER_DIR" "$@"; }

[ -d "$WS/src" ] || { echo "FOUT: $REPO staat niet in <workspace>/src/" >&2; exit 1; }
# shellcheck disable=SC1091
[ -n "${ROS_DISTRO:-}" ] || source /opt/ros/iron/setup.bash
[ "$ROS_DISTRO" = iron ] || { echo "FOUT: ROS_DISTRO=$ROS_DISTRO, verwacht iron" >&2; exit 1; }

echo "== 1/3 ROS-pakketten (apt)"
SUDO=""; [ "$(id -u)" -eq 0 ] || SUDO=sudo
missing=()
for p in ros-iron-slam-toolbox ros-iron-nav2-map-server ros-iron-navigation2; do
    dpkg -s "$p" >/dev/null 2>&1 || missing+=("$p")
done
if [ ${#missing[@]} -gt 0 ]; then
    $SUDO apt-get update
    $SUDO apt-get install -y "${missing[@]}"
else
    echo "al geinstalleerd"
fi

echo "== 2/3 frontier_exploration_ros2 ($FRONTIER_COMMIT)"
if [ ! -d "$FRONTIER_DIR/.git" ]; then
    git clone "$FRONTIER_URL" "$FRONTIER_DIR"
fi
head="$(fgit rev-parse HEAD)"   # los, zodat set -e een git-fout opvangt
if [ "$head" != "$FRONTIER_COMMIT" ]; then
    # Niet stilletjes eigen wijzigingen overschrijven.
    [ -z "$(fgit status --porcelain)" ] || {
        echo "FOUT: $FRONTIER_DIR heeft lokale wijzigingen; eerst opruimen" >&2; exit 1; }
    fgit fetch origin
    fgit checkout --detach "$FRONTIER_COMMIT"
fi

echo "== 3/3 bouwen in $WS"
cd "$WS"
# Eigen base-paths: de hospital_robot_*-pakketten staan in de map van my_bot.
colcon build \
    --base-paths "$REPO" "$REPO"/my_bot_interfaces "$REPO"/hospital_robot_* "$FRONTIER_DIR" \
    --packages-up-to my_bot hospital_robot_bringup frontier_exploration_ros2

cat <<EOF

Klaar. Starten (elke shell):
  export CYCLONEDDS_URI=file:///home/ezway/.config/ez-way/ez_way_bringup/cyclonedds_config.xml
  source $WS/install/setup.bash
  supervisorctl stop hospital-robot        # en EZ-Way automatic mode uit
  ros2 launch hospital_robot_bringup explore_robot.launch.py
  ros2 run frontier_exploration_ros2 frontier_exploration_ctl start   # tweede shell
  ros2 run nav2_map_server map_saver_cli -f /maps/<locatie>/map       # kaart opslaan
  supervisorctl start hospital-robot       # daarna terug naar normaal
EOF
