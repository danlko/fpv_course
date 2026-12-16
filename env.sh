# Підключення середовища: source env.sh
# Шлях до робочого простору ArduPilot можна змінити змінною ARDU_WS
ARDU_WS=${ARDU_WS:-$HOME/ros2_ws}
COURSE_WS=$(realpath "$(dirname "${BASH_SOURCE[0]}")/../..")

source /opt/ros/humble/setup.bash
source "$ARDU_WS/install/setup.bash"
if [ -f "$COURSE_WS/install/setup.bash" ]; then
    source "$COURSE_WS/install/setup.bash"
fi

export GZ_VERSION=harmonic
export GZ_SIM_RESOURCE_PATH=$GZ_SIM_RESOURCE_PATH:$ARDU_WS/install/ardupilot_gazebo/share
export QT_QPA_PLATFORM=xcb
