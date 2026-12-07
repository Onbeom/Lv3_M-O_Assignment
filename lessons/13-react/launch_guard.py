"""launch 시작 전 '같은 일을 하는 노드가 이미 떠 있는지' 검사 (carto_continue.launch.py, nav2_lab.launch.py가 씀).

Cartographer·AMCL이 둘 뜨면 map→odom TF가 두 개라 위치가 튀고, /map 발행자도 겹침.
`ros2 node list --no-daemon`(약 2 s)로 지금 도메인의 노드 이름을 보고, 겹치는 게 있으면 시작을 거부한다.
검사를 건너뛰려면 launch 인자 `check:=false`.
"""
import subprocess


def running_nodes(spin_s=2.0):
    try:
        r = subprocess.run(['ros2', 'node', 'list', '--no-daemon', '--spin-time', str(spin_s)],
                           capture_output=True, text=True, timeout=spin_s + 15)
    except Exception as e:  # ros2 CLI 문제로 launch를 막지는 않음
        print(f'[launch_guard] 노드 목록 확인 실패({e}) — 검사 건너뜀')
        return None
    return [ln.strip() for ln in r.stdout.splitlines() if ln.strip().startswith('/')]


def refuse_if_running(patterns, what):
    """patterns 중 하나라도 노드 이름에 들어 있으면 RuntimeError."""
    names = running_nodes()
    if names is None:
        return
    hit = [n for n in names if any(p in n.lower() for p in patterns)]
    if hit:
        raise RuntimeError(
            f'{what}: 이미 떠 있는 노드 {hit} — 먼저 끄세요(같은 도메인에 둘이면 map→odom TF·/map이 겹쳐 위치가 튐). '
            f'확인: ros2 node list | grep -iE "{"|".join(patterns)}". 일부러 같이 띄우려면 check:=false')
    print(f'[launch_guard] {what}: 겹치는 노드 없음(확인한 노드 {len(names)}개)')
