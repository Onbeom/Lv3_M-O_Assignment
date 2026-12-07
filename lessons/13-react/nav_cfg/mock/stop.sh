#!/bin/bash
# 모의 도메인(MOCK_DOMAIN, 기본 77) 프로세스만 정리. 이름으로 pkill 금지(사용자 실물 Cartographer = 도메인 23)
DOM=${MOCK_DOMAIN:-77}
for sig in INT KILL; do
  for p in $(pgrep -u $USER); do
    if tr "\0" "\n" 2>/dev/null < /proc/$p/environ | grep -qx "ROS_DOMAIN_ID=$DOM"; then kill -$sig $p 2>/dev/null; fi
  done
  [ $sig = INT ] && sleep 3
done
echo "stopped domain $DOM"
