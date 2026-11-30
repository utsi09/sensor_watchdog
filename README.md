# sensor_watchdog

[![ci](https://github.com/utsi09/sensor_watchdog/actions/workflows/ci.yml/badge.svg)](https://github.com/utsi09/sensor_watchdog/actions/workflows/ci.yml)

실차에서 라이다, GPS, 카메라 드라이버가 죽으면 systemd 로 다시 띄워주는 ROS 2 Humble 노드
센서 상태는 `/diagnostics` 로 내보냄

![overview](docs/overview.png)

```
DDS 그래프, /diagnostics -> 와치독 (0.2초마다 확인)
   ├ 발행자 1개, 노드 있음, diag 정상   -> OK
   ├ 발행자 0개 / 노드 없음 / diag 끊김 -> 2초 지속되면 systemctl --user restart lidar
   └ 발행자 2개 (중복)                  -> 와치독이 띄운 유닛이면 stop, 아니면 기록만
```

## 바로 쓰기

```bash
cd ~/watchdog_ws && colcon build --packages-select sensor_watchdog && source install/setup.bash

src/sensor_watchdog/scripts/watchdog_on.sh            # 설정 파일의 dry_run 값을 따름
src/sensor_watchdog/scripts/watchdog_on.sh --live     # 실제 재시작까지
src/sensor_watchdog/scripts/watchdog_off.sh           # 센서는 그대로 둠
src/sensor_watchdog/scripts/watchdog_off.sh --all     # 와치독이 띄운 센서 유닛까지 끔

ros2 topic echo /diagnostics
tail -f ~/.local/state/sensor_watchdog/events.csv
```

센서 유닛 직접 끌 땐 와치독부터 꺼야 함. 안 그러면 2초 뒤에 다시 켜버림

설치, 설정 키, 로그 뜻은 [docs/usage.md](docs/usage.md)

## 이렇게 만든 이유

- 센서 토픽을 구독 안 함. 처음엔 토픽을 구독했는데 실차에서 구독자가 하나 더 붙으니까 라이다 발행 주기가 떨어졌음. 그래서 DDS 그래프(발행자/노드 유무)랑 드라이버 `/diagnostics` 만 보게 바꿈
- 재시작은 systemd 한테 맡김. 와치독은 `systemctl restart` 만 부름
- 서로 다른 유닛이 동시에 죽으면 재시작 안 함 (`BLOCKED_COMMON_CAUSE`). 이건 드라이버 문제가 아니라 네트워크나 호스트 문제라서 재시작해봤자 소용없음
- 같은 유닛 쓰는 센서(라이다 4대)는 한 번만 재시작
- 복구는 lifecycle -> service -> power 순서로 단계당 2번씩. 끝까지 안 되면 `EXHAUSTED` 로 두고 멈춤
- 기어 P 일 때만 재시작하게 게이트 걸 수 있음 (지금은 테스트 중이라 꺼둠)
- 판정 로직(`health.hpp`)은 ROS 없이 돌게 떼어놓음. g++ 만 있으면 테스트 가능
- 와치독 자신도 systemd `WatchdogSec=5` 로 감시받음

## 삽질한 것

- 유닛에서 `ros2 run` 으로 띄우면 무한 재시작함. ros2 CLI 가 메인 PID 가 돼서 `NotifyAccess=main` 에 막힘. 바이너리를 직접 exec 해야 됨
- `StartLimit*` 은 `[Service]` 말고 `[Unit]` 에 있어야 먹힘
- 유닛은 `.bashrc` 를 안 읽음. `env.bash` 에 RMW 설정 빼먹었더니 라이다만 Fast DDS 로 떠서 10 Hz 가 2 Hz 로 떨어지고 드라이버 메모리가 수십 GB 까지 늘어남
- `startup_grace_sec` 10초로 했다가 30초로 올림. 실차에서 라이다 재시작하고 발행자 다시 뜨는 데 23초 걸림
- `diag_names`, `power_cmd` 를 빈 리스트 `[]` 로 두면 안 됨. 안 쓰면 줄을 지워야 함

## 테스트

```bash
# 판정 로직 (ROS 없이)
g++ -std=c++17 -Wall -Wextra -I include test/test_health.cpp -o test_health && ./test_health

# 실차 로스백으로 고장 시나리오 13개 (약 12분)
python3 test/bag_fault_test.py <백_폴더>
```

`bag_fault_test.py` 는 백 재생하면서 발행자 소멸, 노드 소멸, 중복, diag ERROR 를 흉내내고 와치독이 기대한 상태가 되는지 봄. 진짜 `systemctl` 은 안 부름

## 확인한 것

- 단위 테스트 통과, Humble 에서 빌드/기동
- 실차 rosbag(라이다 4대 + GPS)으로 시나리오 13개 통과
  - 발행자/노드 소멸 후 2.5초에 행동, diag ERROR 랑 diag 끊김은 5초대
  - 와치독 유무에 따른 수신 Hz 차이 없음 (라이다 10.00 Hz, GPS 19.99 Hz)
- 실차(11/4)에서 `lidar.service` 실제로 재시작해서 23초 뒤 `HEALTHY` 복귀
- 와치독을 SIGSTOP 으로 멈추면 systemd 가 다시 띄움

## 못 잡는 것 / 할 것

- 발행자는 살아있는데 데이터만 멈추는 고장. 드라이버가 `/diagnostics` 를 내야 잡는데 지금 쓰는 rslidar, GPS 드라이버는 안 냄
- 실차 재시작 후 라이다 수신 주기가 2 Hz 대로 나오는 문제. 와치독이 아무것도 안 하는 동안 생긴 거라 원인 따로 찾는 중
- GPS 드라이버 재시작 시간 측정
- 드라이버가 SIGKILL 로 죽었을 때 DDS 가 알아채는 시간
- 카메라 토픽 (bag 에 없었음)
- `use_sim_time`
