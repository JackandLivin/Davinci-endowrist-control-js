#!/usr/bin/env bash
# 리허설: 로봇 / Touch 없이 가짜 FR3 + 가짜 펜을 띄운다 (fake_rig.py). 실제 장치와 섞이지 않게 ROS_DOMAIN_ID=77.
#   ./run_fake_rig.sh right          (다른 터미널에서)  ./run_fake_upper.sh right
#   ./run_fake_rig.sh left --press 2   2 초에 앞 버튼을 한 번 누른다 (펜 추종 시험)
# 실제 touch_bridge 나 실제 제어기가 떠 있을 때는 쓰지 말 것 (가짜 펜은 fake_touch_<팔> 이라는 다른 이름을 쓴다).
ARM="${1:-right}"; shift || true
source /opt/ros/humble/setup.bash
source ~/Rosota-FR3-Control/ros2_ws/install/setup.bash
cd "$(dirname "$(readlink -f "$0")")"
export ROS_DOMAIN_ID=77 ENDOWRIST_ARM="$ARM"
exec /usr/bin/python3 fake_rig.py "$@"
