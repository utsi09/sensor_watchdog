# sensor_watchdog

ROS 2 Humble 용 센서 감시 노드입니다.
라이다, GPS, 카메라 드라이버가 죽으면 systemd 로 재시작하고, 센서 상태를 `/diagnostics` 로 발행합니다.

센서 토픽은 구독하지 않습니다. 실차에서 구독자가 하나 더 붙으면 라이다 발행 주기가 떨어지는 문제가 있어서, DDS 그래프(발행자/노드 유무)와 드라이버의 `/diagnostics` 만 봅니다.

![overview](docs/overview.png)

## 바로 쓰기

```bash
# 빌드 (처음 한 번)
cd ~/watchdog_ws && colcon build --packages-select sensor_watchdog && source install/setup.bash

# 켜기 / 끄기
src/sensor_watchdog/scripts/watchdog_on.sh            # 설정 파일의 dry_run 값을 따름
src/sensor_watchdog/scripts/watchdog_on.sh --live     # 실제 재시작까지
src/sensor_watchdog/scripts/watchdog_off.sh           # 센서는 그대로 둠
src/sensor_watchdog/scripts/watchdog_off.sh --all     # 와치독이 띄운 센서 유닛까지 끔

# 상태 보기
ros2 topic echo /diagnostics
tail -f ~/.local/state/sensor_watchdog/events.csv
```

센서 유닛을 직접 끌 때는 와치독부터 꺼야 합니다. 안 그러면 와치독이 2초 뒤에 다시 켭니다.

## 동작 방식

```
DDS 그래프, /diagnostics -> 와치독 (0.2초마다 확인)
   ├ 발행자 1개, 노드 있음, diag 정상   -> OK
   ├ 발행자 0개 / 노드 없음 / diag 끊김 -> ERROR 보고, 2초 지속되면 systemctl --user restart lidar
   └ 발행자 2개 (중복)                  -> 와치독이 띄운 유닛이면 stop, 아니면 보고만
```

- 재시작은 systemd 에 맡깁니다. 와치독은 `systemctl restart` 만 호출합니다.
- 서로 다른 유닛이 동시에 죽으면 네트워크/호스트 문제로 보고 재시작하지 않습니다 (`BLOCKED_COMMON_CAUSE`).
- 같은 유닛을 쓰는 센서(라이다 4대)는 한 번만 재시작합니다.
- 복구는 lifecycle -> service -> power 순서로 단계당 2회씩 시도하고, 끝까지 안 되면 `EXHAUSTED` 로 두고 멈춥니다.
- 재시작 후 30초(`startup_grace_sec`)는 판정을 미룹니다. 실차에서 라이다 재시작 후 발행자가 다시 뜨는 데 23초가 걸렸습니다.
- 게이트 토픽을 설정하면 조건이 맞을 때(예: 기어 P)만 재시작합니다.
- 와치독 자신은 systemd `WatchdogSec=5` 로 감시받습니다.

와치독은 IPC 에 하나만 띄웁니다. Orin 의 카메라는 재시작할 때만 SSH 로 Orin 의 systemd 를 호출합니다. Orin 에는 빌드가 필요 없습니다.

### 한계

발행자는 살아 있는데 데이터만 멈추거나 느려지는 고장은 드라이버가 `/diagnostics` 를 내야 잡을 수 있습니다.
지금 쓰는 rslidar, GPS 드라이버는 diag 를 내지 않아서 이 경우는 잡지 못합니다. 드라이버에 `diagnostic_updater` 를 붙이면 `diag_names` 를 채워서 쓸 수 있습니다.

## 폴더

| 경로 | 내용 |
| --- | --- |
| `src/watchdog.cpp` | ROS 노드. 그래프 조회, `/diagnostics` 구독/발행, 재시작, 로그 |
| `include/sensor_watchdog/health.hpp` | 판정 로직, 복구 단계, 공통 원인 판정 (ROS 의존 없음) |
| `include/sensor_watchdog/cdr_header.hpp` | 게이트 토픽의 첫 정수 필드 읽기 |
| `config/ipc.yaml` | 기본 설정. 라이다 4대 + GPS |
| `config/orin.yaml` | Orin 에 와치독을 따로 올릴 때만 사용 |
| `systemd/` | 센서 런치와 와치독의 유닛 파일 |
| `scripts/` | 켜기/끄기 스크립트, 환경 파일 틀, 실험용 스크립트 |
| `test/` | 단위 테스트, 로스백 시나리오 테스트 |

## 설치

Ubuntu 22.04 + ROS 2 Humble 기준이고, 센서 드라이버는 이미 `ros2 launch` 로 돌아가는 상태여야 합니다.

### 1. 빌드 (IPC)

```bash
mkdir -p ~/watchdog_ws/src && cd ~/watchdog_ws/src
git clone https://github.com/utsi09/sensor_watchdog.git
cd ~/watchdog_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select sensor_watchdog
```

### 2. 설정 파일 복사

```bash
mkdir -p ~/.config/sensor_watchdog ~/.config/systemd/user
cd ~/watchdog_ws/src/sensor_watchdog

cp scripts/env.bash.example ~/.config/sensor_watchdog/env.bash
cp config/ipc.yaml          ~/.config/sensor_watchdog/watchdog.yaml
cp systemd/lidar.service systemd/rtk-gps.service systemd/sensor-watchdog.service ~/.config/systemd/user/
```

### 3. 수정할 곳

- `env.bash` : 드라이버 워크스페이스 경로, `ROS_DOMAIN_ID`, `RMW_IMPLEMENTATION`, `CYCLONEDDS_URI`
- `watchdog.yaml` : 토픽 이름, `unit`. `node_name` 을 채우면 노드가 사라지거나 중복된 것도 잡습니다.
- `lidar.service`, `rtk-gps.service` : `ExecStart` 의 `CHANGE_ME` 자리에 평소 쓰던 런치 명령

`env.bash` 의 RMW 설정은 터미널에서 쓰던 값과 반드시 같아야 합니다. 유닛은 `.bashrc` 를 읽지 않아서, 빼먹으면 라이다만 Fast DDS 로 뜹니다. 실차에서 이 상태로 포인트클라우드가 10 Hz 에서 2 Hz 로 떨어지고 드라이버 메모리가 수십 GB 까지 늘어났습니다.

`ipc.yaml` 은 실차 bag 기준으로 라이다 4대(`/front_m1p`, `/rear_m1p`, `/left_bp`, `/right_bp`)와 GPS(`/fix`)가 채워져 있습니다. 카메라는 토픽 확인 전이라 `sensors` 목록에서 빠져 있습니다.

### 4. 실행

터미널에서 띄워둔 센서가 있으면 먼저 끕니다. 안 끄면 중복으로 뜹니다.

```bash
systemctl --user daemon-reload
systemctl --user start lidar rtk-gps
systemctl --user start sensor-watchdog
journalctl --user -u sensor-watchdog -f
```

로그에 `[front_m1p] HEALTHY` 가 뜨면 정상입니다.

부팅 시 자동 시작이 필요하면 아래를 추가로 실행합니다.

```bash
loginctl enable-linger $USER
systemctl --user enable lidar rtk-gps sensor-watchdog
```

`dry_run: true` 로 두면 재시작은 하지 않고 `events.csv` 에 `DRY_RUN_WOULD_*` 만 남깁니다. 처음에는 이걸로 오탐이 없는지 확인하는 걸 권장합니다.

## Orin 카메라 (SSH 재시작)

Orin 에는 `env.bash` 와 `cam.service` 만 두면 됩니다.

```bash
# Orin
systemctl --user daemon-reload
loginctl enable-linger $USER      # SSH 로 systemctl --user 를 쓰려면 필요
systemctl --user start cam
```

IPC 에서는 비밀번호 없이 접속되도록 전용 키를 만듭니다.

```bash
# IPC
ssh-keygen -t ed25519 -f ~/.ssh/id_watchdog -N "" -C "watchdog@ipc"
ssh-copy-id -i ~/.ssh/id_watchdog.pub orin      # orin 은 ~/.ssh/config 의 Host 별칭
```

암호 없는 키라서 Orin 의 `~/.ssh/authorized_keys` 에서 해당 줄 앞에 아래를 붙여 재시작만 가능하게 제한합니다.

```
command="systemctl --user restart cam.service",no-pty,no-port-forwarding,no-agent-forwarding,no-X11-forwarding ssh-ed25519 AAAA... watchdog@ipc
```

로그에 `action done exit=255` 가 반복되면 SSH 접속 실패입니다. Orin 을 재설치했다면 `ssh-keygen -R <Orin IP>` 후 다시 접속해 호스트 키를 받아야 합니다.

## 로그

| 로그 | 의미 |
| --- | --- |
| `GRACE` | 시작/재시작 직후 유예 |
| `HEALTHY` | 정상 |
| `HOLDING: NO_PUBLISHER` | 고장 감지. 2초 더 지켜보는 중 |
| `COOLDOWN` | 직전 재시작 후 30초가 안 지남 |
| `MONITOR_ONLY` | 재시작 대상이 아닌 고장. 기록만 |
| `BLOCKED_COMMON_CAUSE` | 여러 유닛이 동시에 죽음. 네트워크/호스트 확인 필요 |
| `BLOCKED_GATE` | 게이트 조건이 안 맞아 대기 |
| `WAIT_SHARED_ACTION` | 같은 유닛을 다른 센서가 재시작 중 |
| `DUPLICATE_NOT_OURS` | 발행자가 둘인데 와치독이 띄운 게 아님. 직접 정리 필요 |
| `STOPPING_DUPLICATE` | 와치독이 띄운 유닛이 중복이라 끄는 중 |
| `DRY_RUN_WOULD_service` | 감지 전용 모드. 원래라면 재시작했을 시점 |
| `ACTION restart lidar.service` | 실제 재시작 |
| `EXHAUSTED` | 전부 시도했지만 실패. 직접 확인 필요 |

고장 코드

| 코드 | 의미 | 처리 |
| --- | --- | --- |
| `NODE_NOT_VISIBLE` | 설정한 노드가 그래프에 없음 | 2초 뒤 재시작 |
| `NO_PUBLISHER` | 토픽 발행자가 0개 | 2초 뒤 재시작 |
| `DIAG_STALE` | 드라이버 diag 보고가 끊김 | 2초 뒤 재시작 |
| `DIAG_ERROR` | 드라이버 diag 가 ERROR | 5초 지속 시 재시작 |
| `DUPLICATE` | 발행자나 같은 이름 노드가 둘 이상 | 5초 지속 시 와치독이 띄운 유닛만 stop |

`/diagnostics` 는 1초마다 센서별로 발행합니다. level 은 0 정상, 1 유예 중, 2 고장입니다.
로그는 `~/.local/state/sensor_watchdog/events.csv` 에 남습니다.

## 설정

전체 키는 `config/ipc.yaml` 에 있습니다. 자주 바꾸는 것만 적었습니다.

| 키 | ipc.yaml 값 | 의미 |
| --- | --- | --- |
| `dry_run` | `false` | true 면 판정과 기록만 하고 재시작은 안 함 |
| `log_dir` | `~/.local/state/sensor_watchdog` | `events.csv` 위치. `""` 면 끔 |
| `startup_grace_sec` | `30.0` | 시작/재시작 직후 유예. 드라이버 기동 시간보다 길어야 함 |
| `fault_hold_sec` | `2.0` | 고장이 이만큼 지속되면 재시작 |
| `slow_fault_hold_sec` | `5.0` | `DIAG_ERROR` 에 적용 |
| `duplicate_hold_sec` | `5.0` | 중복이 이만큼 지속되면 처리 |
| `cooldown_sec` | `30.0` | 재시작 사이 최소 간격 |
| `attempts_per_step` | `2` | 단계당 시도 횟수 |
| `ladder` | `[lifecycle, service]` | 복구 순서. `power` 추가 가능 |
| `common_cause_min` | `2` | 이 개수 이상의 유닛이 동시에 죽으면 재시작 안 함 |
| `gate_topic` | `""` | 재시작 허가 토픽. `""` 면 항상 허용 |
| `heartbeat_host` | `""` | MCU 주소. `""` 면 끔 |

센서별 (`<id>.` 아래)

| 키 | 의미 |
| --- | --- |
| `topic` | 필수. 발행자 수를 세는 데만 씁니다 (타입 불필요) |
| `unit` | 재시작할 systemd 유닛. 같은 값이면 한 묶음으로 처리 |
| `node_name` | 설정하면 노드가 사라지거나 중복된 것도 감지 |
| `diag_names` | `/diagnostics` 에서 이 센서로 볼 status 이름 조각 |
| `diag_timeout_sec`, `diag_error_level` | diag 판정 기준 |
| `systemctl_cmd` | 이 센서만 다른 명령으로 재시작할 때 (SSH 등) |
| `lifecycle_node`, `power_cmd` | 설정한 경우에만 해당 단계 사용 |

`diag_names`, `power_cmd` 는 빈 리스트 `[]` 로 두면 안 되고, 안 쓰면 줄을 지워야 합니다.

## 게이트

차량 쪽 토픽을 그대로 읽어서 조건이 맞을 때만 재시작하게 할 수 있습니다. 지금은 테스트 중이라 꺼 두었습니다.

```yaml
gate_topic: /vehicle/status/gear_status
gate_type: autoware_vehicle_msgs/msg/GearReport
gate_prefix: stamp       # 값 앞에 오는 것. none / stamp / header
gate_field_bytes: 1      # report 가 uint8
gate_ok_value: 22        # PARK
```

값이 메시지의 첫 필드(stamp 나 Header 제외)여야 읽을 수 있습니다.
`gate_bypass_after_sec` 를 양수로 주면 고장이 그만큼 지속될 때 게이트를 무시하고 재시작합니다.

## MCU 하트비트

`heartbeat_host` 를 설정하면 0.2초마다 UDP 로 한 줄을 보냅니다.

```
WD <틱번호> <정상수>/<센서수> <레벨>
예) WD 1234 5/5 0
```

레벨은 0 정상, 1 유예 중, 2 고장입니다. MCU 펌웨어는 이 레포에 없습니다.

## 테스트

```bash
# 판정 로직 (ROS 없이 가능)
g++ -std=c++17 -Wall -Wextra -I include test/test_health.cpp -o test_health && ./test_health

# 실차 로스백으로 고장 시나리오 13개 (약 12분)
python3 test/bag_fault_test.py <백_폴더>
python3 test/bag_fault_test.py <백_폴더> --scenario vanish
```

`bag_fault_test.py` 는 백을 재생하면서 발행자 소멸, 노드 소멸, 중복, diag ERROR 같은 고장을 흉내 내고 와치독이 기대한 상태가 되는지 확인합니다. 진짜 `systemctl` 은 호출하지 않습니다. 시나리오 목록은 파일 맨 위에 있습니다.

`scripts/` 의 실험용 스크립트

- `bag_diag_check.py` : 로스백에서 토픽 끊김과 `/diagnostics` 보고를 대조합니다. 드라이버 diag 로 끊김을 잡을 수 있는지 확인하는 용도입니다.
- `hz_ab_test.py` : 구독자가 하나 더 붙었을 때 토픽 Hz 가 떨어지는지 측정합니다.

## 확인한 것

- 단위 테스트 통과, ROS 2 Humble 에서 빌드 및 기동
- 실차 rosbag(bag1512, 라이다 4대 + GPS)으로 시나리오 13개 통과
  - 발행자/노드 소멸 후 2.5초에 행동, diag ERROR 와 diag 끊김은 5초대
  - 와치독 유무에 따른 수신 Hz 차이 없음 (라이다 10.00 Hz, GPS 19.99 Hz)
- 실차(2026-11-04)에서 `lidar.service` 를 실제로 재시작해 23초 뒤 `HEALTHY` 복귀
- 와치독을 SIGSTOP 으로 멈추면 systemd 가 다시 띄움

## 아직 못 한 것

- 실차 재시작 후 라이다 수신 주기가 2 Hz 대로 나오는 문제. 와치독이 아무것도 안 하는 동안 생긴 것이라 원인을 따로 찾는 중입니다
- GPS 드라이버 재시작 시간 측정
- 드라이버가 SIGKILL 로 죽었을 때 DDS 가 알아채는 데 걸리는 시간
- 카메라 토픽 (bag 에 없었음)
- `use_sim_time` 미지원

## 라이선스

Apache-2.0
