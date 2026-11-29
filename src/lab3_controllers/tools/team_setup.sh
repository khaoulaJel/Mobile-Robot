#!/bin/bash
# Set up a teammate's computer (WSL, Ubuntu 22.04, ROS 2 Humble) to run the robot exactly the same way. Run from the clone:
#
#     bash src/lab3_controllers/tools/team_setup.sh <ROBOT_IP>
#
# It builds the controllers (this repository) and the laptop programs (laptop_ws, copied to ~/ros2_lab_ws if that is not
# there yet), makes ~/controller_ws (only our controller package, as a link), writes the network settings for ROS domain 12,
# creates a login key for the robot, and creates the one command  ~/robot.sh . Nothing is sent to the robot.
set -e
ROBOT_IP="${1:?usage: bash team_setup.sh <ROBOT_IP>   (on the robot: hostname -I)}"
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
PATH=$(printf '%s' "$PATH" | tr ':' '\n' | grep -vi conda | paste -sd: -)        # ROS needs the system Python
export PATH
unset PYTHONHOME CONDA_PREFIX CONDA_DEFAULT_ENV
[ -f /opt/ros/humble/setup.bash ] || { echo "ROS 2 Humble is not installed (/opt/ros/humble)" >&2; exit 1; }
source /opt/ros/humble/setup.bash

echo "== 1. our controllers"
( cd "$REPO" && colcon build --symlink-install --base-paths src --packages-select lab3_controllers )

echo "== 2. laptop programs (course workspace)"
if [ -x "$HOME/ros2_lab_ws/run_desktop.sh" ]; then
    echo "~/ros2_lab_ws is already there: left as it is"
else
    mkdir -p "$HOME/ros2_lab_ws"
    cp -r "$REPO/laptop_ws/." "$HOME/ros2_lab_ws/"
    sed -i 's/\r$//' "$HOME/ros2_lab_ws/"*.sh
    chmod +x "$HOME/ros2_lab_ws/"*.sh
fi
if [ -f "$HOME/ros2_lab_ws/install/local_setup.bash" ]; then
    echo "already built"
else
    ( cd "$HOME/ros2_lab_ws" && ./build.sh ) || {
        echo "The laptop programs did not build. Run  cd ~/ros2_lab_ws && ./install_dependencies.sh  then this script again." >&2
        exit 1
    }
fi

echo "== 3. ~/controller_ws (only our controller, linked)"
mkdir -p "$HOME/controller_ws/src"
[ -e "$HOME/controller_ws/src/lab3_controllers" ] || ln -s "$REPO/src/lab3_controllers" "$HOME/controller_ws/src/lab3_controllers"
( cd "$HOME/controller_ws" && colcon build --symlink-install )

echo "== 4. network settings (domain 12) and login key"
bash "$REPO/src/lab3_controllers/tools/laptop_setup.sh" "$ROBOT_IP" 12 | grep -E "address|stack|written"
mkdir -p "$HOME/.ssh"
[ -f "$HOME/.ssh/robot_key" ] || ssh-keygen -q -t ed25519 -f "$HOME/.ssh/robot_key" -N "" -C robot-team-key

echo "== 5. the one command: ~/robot.sh"
cat > "$HOME/robot.sh" <<EOF
#!/bin/bash
# ONE COMMAND for the robot:  bash ~/robot.sh guide
export ROBOT_LOGBOOK="\${ROBOT_LOGBOOK:-\$HOME/robot_logbook}"
exec bash "$REPO/src/lab3_controllers/tools/robot.sh" "\$@"
EOF
chmod +x "$HOME/robot.sh"

echo
echo "Done. Next:"
echo "  1. Once, to allow this computer to log in to the robot (type the robot's password when asked):"
echo "       ssh-copy-id -i ~/.ssh/robot_key.pub <robot user>@$ROBOT_IP"
echo "  2. Then:  bash ~/robot.sh guide        (enter <robot user>@$ROBOT_IP at step 1)"
