#!/bin/bash
# Nav2 모의 시험 띄우기: 모의 로봇(lidar_explore_mock) + 실제 pi_exec_cont + nav2_lab.launch(+nav_bridge).
#   bash start.sh amcl $MOCK_OUT/mock_rooms.yaml [mock 인자, 예: --door 0.3]
#   STATE=$MOCK_OUT/mock_slam.pbstream bash start.sh carto $MOCK_OUT/mock_slam.yaml
# 정답 지도: python3 make_mock_map.py $MOCK_OUT/mock_rooms   (env.sh source 후)
# 로그: $MOCK_OUT/{mock,pi,nav}.log.  끄기: bash stop.sh (env.sh를 source한 셸에서 부르면 그 셸도 같이 죽음)
D=$(cd "$(dirname "$0")" && pwd); source $D/env.sh
LOC=${1:-amcl}; MAP=${2:-$MOCK_OUT/mock_rooms.yaml}; shift $(( $# < 2 ? $# : 2 ))
cd $MOCK_OUT
setsid python3 $L/lidar_explore_mock.py "$@" > mock.log 2>&1 &
setsid python3 $L/pi_exec_cont.py > pi.log 2>&1 &
sleep 2
setsid ros2 launch $L/nav2_lab.launch.py loc:=$LOC map:=$MAP ${STATE:+state:=$STATE} > nav.log 2>&1 &
echo "started (domain $ROS_DOMAIN_ID, out $MOCK_OUT)"
