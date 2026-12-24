#!/usr/bin/env bash

cd "$HOME/pj1" || exit 1

source /opt/ros/jazzy/setup.bash
source "$HOME/pj1/install/setup.bash"

# Jalankan seluruh sistem
ros2 launch pj1_gazebo sim.launch.py &
LAUNCH_PID=$!

# Tunggu sampai aplikasi terbuka
sleep 20

# Susun jendela untuk layar 1920 x 1080
wmctrl -r "RViz" -e 0,0,30,950,1000 || true
wmctrl -r "Gazebo Sim" -e 0,960,30,950,510 || true
wmctrl -r "rqt_image_view" -e 0,960,550,950,450 || true

# Pertahankan sistem selama launch berjalan
wait "$LAUNCH_PID"
