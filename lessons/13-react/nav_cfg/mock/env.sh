# Nav2 모의 시험 환경 (source 해서 씀). 도메인은 MOCK_DOMAIN(기본 77), 출력은 MOCK_OUT(기본 ~/nav_mock_out)
source /home/pa4/waffle-mpx-lyrical/tools/lyrical_env.bash >/dev/null 2>&1
export ROS_DOMAIN_ID=${MOCK_DOMAIN:-77} ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export MOCK_OUT=${MOCK_OUT:-$HOME/nav_mock_out}
export ROBOT_REQUESTS_DIR=$MOCK_OUT/requests WAFFLE_ENV=sim PYTHONUNBUFFERED=1
L=/home/pa4/waffle-mpx-lyrical/lessons/13-react
mkdir -p $MOCK_OUT
