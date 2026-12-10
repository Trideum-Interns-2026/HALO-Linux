#!/bin/bash
set -e

source /opt/ros/jazzy/setup.bash
if [ -f /opt/px4_ros2/install/setup.bash ]; then
    source /opt/px4_ros2/install/setup.bash
fi

mkdir -p /opt/ros2_ws/src
ln -sfn /workspace/perception_msgs /opt/ros2_ws/src/perception_msgs
ln -sfn /workspace/Perception /opt/ros2_ws/src/Perception
ln -sfn /workspace/geolocation_msgs /opt/ros2_ws/src/geolocation_msgs
ln -sfn /workspace/Geolocation /opt/ros2_ws/src/Geolocation
ln -sfn /workspace/tracking_msgs /opt/ros2_ws/src/tracking_msgs
ln -sfn /workspace/Tracking /opt/ros2_ws/src/Tracking
ln -sfn /workspace/Movement /opt/ros2_ws/src/Movement
ln -sfn /workspace/UI /opt/ros2_ws/src/UI
(cd /opt/ros2_ws && colcon build \
    --packages-select perception_msgs perception geolocation_msgs geolocation \
        tracking_msgs tracking movement ui \
    --symlink-install)

ln -sfn /workspace/Tracking/scripts/tracking /usr/local/bin/tracking
ln -sfn /workspace/Geolocation/scripts/geolocation /usr/local/bin/geolocation
ln -sfn /workspace/scripts/sim_stack /usr/local/bin/simstack
ln -sfn /workspace/scripts/groundstation /usr/local/bin/groundstation

# The bind-mounted repo is owned by the host user (uid 1000) but the container
# runs as root, so git refuses it as "dubious ownership" without this.
git config --global --get-all safe.directory | grep -qx /workspace || \
    git config --global --add safe.directory /workspace

# Worlds/my_map meshes are in Git LFS; without this a clone holds only small pointer files.
(cd /workspace && git lfs install --local && GIT_TERMINAL_PROMPT=0 git lfs pull) \
    || echo "WARNING: could not fetch Git LFS files; run 'git lfs pull' before flying Big Spring Park"

# Make `fly`, ROS 2, PX4 messages, and the workspace overlay available in
# every new terminal VS Code opens.
#
# Defaults to gz_x500_depth (X500 + OakD-Lite depth camera) rather than
# PX4's plain gz_x500, since Perception needs the camera feed to work at
# all. Still overridable by exporting PX4_SIM_MODEL before running `fly`.
#
# The base image bakes in PX4_SIM_MODEL=gz_x500, so the `:-` fallback in the
# alias alone never kicks in — export the depth model explicitly first (the
# Dockerfile does too, this covers containers built before that change).
grep -q "export PX4_SIM_MODEL=" /etc/bash.bashrc || \
    echo "export PX4_SIM_MODEL=gz_x500_depth" >> /etc/bash.bashrc
sed -i '/^alias fly=/d' /etc/bash.bashrc
echo "alias fly='/workspace/scripts/fly'" >> /etc/bash.bashrc
grep -q "source /opt/ros/jazzy/setup.bash" /etc/bash.bashrc || \
    echo "source /opt/ros/jazzy/setup.bash" >> /etc/bash.bashrc
grep -q "ros2_ws/install/setup.bash" /etc/bash.bashrc || \
    echo "[ -f /opt/ros2_ws/install/setup.bash ] && source /opt/ros2_ws/install/setup.bash" >> /etc/bash.bashrc
sed -i '\#px4_ros2/install/setup.bash#d' /etc/bash.bashrc
sed -i '/ros2_ws\/install\/setup.bash/i [ -f /opt/px4_ros2/install/setup.bash ] \&\& source /opt/px4_ros2/install/setup.bash' /etc/bash.bashrc
# ROS jazzy's setup.bash (sourced above) sets GZ_CONFIG_PATH to only the
# ROS-vendored gz_transport/gz_msgs/etc paths, which replaces rather than
# extends the CLI's built-in default of /usr/share/gz. That default is where
# the apt-installed gz-sim8/gz-gui8 packages register the "sim"/"gui" verbs,
# so once ROS's setup.bash has run, `gz sim` silently disappears from
# `gz --commands` and the Gazebo GUI never launches. Re-add it after ROS's
# setup so gz-tools can still find those verbs.
grep -q "GZ_CONFIG_PATH" /etc/bash.bashrc || \
    echo 'export GZ_CONFIG_PATH="${GZ_CONFIG_PATH}:/usr/share/gz"' >> /etc/bash.bashrc
# Make repository models (including Worlds/my_map) resolvable by `model://`
# URIs in every interactive shell. Keep existing Gazebo resource paths.
grep -qF '/workspace/Worlds' /etc/bash.bashrc || \
    echo 'case ":${GZ_SIM_RESOURCE_PATH:-}:" in *:/workspace/Worlds:*) ;; *) export GZ_SIM_RESOURCE_PATH="/workspace/Worlds${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}" ;; esac' >> /etc/bash.bashrc
grep -q "alias spawn_sphere=" /etc/bash.bashrc || \
    echo "alias spawn_sphere='/workspace/Perception/scripts/spawn_sphere.sh'" >> /etc/bash.bashrc
grep -q "alias spawn_person=" /etc/bash.bashrc || \
    echo "alias spawn_person='/workspace/Perception/scripts/spawn_person.sh'" >> /etc/bash.bashrc
grep -q "alias perceive=" /etc/bash.bashrc || \
    echo "alias perceive='/workspace/Perception/scripts/run_perception_demo.sh'" >> /etc/bash.bashrc
grep -q "alias track=" /etc/bash.bashrc || \
    echo "alias track='/workspace/scripts/track'" >> /etc/bash.bashrc
