# 설치 / 설정

Ubuntu 22.04 + ROS 2 Humble 기준. 센서 드라이버는 이미 `ros2 launch` 로 돌아가는 상태여야 함

## 폴더

| 경로 | 내용 |
| --- | --- |
| `src/watchdog.cpp` | ROS 노드. 그래프 조회, `/diagnostics` 구독/발행, 재시작, 로그 |
| `include/sensor_watchdog/health.hpp` | 판정 로직, 복구 단계, 공통 원인 판정 (ROS 의존 없음) |
| `include/sensor_watchdog/cdr_header.hpp` | 게이트 토픽의 첫 정수 필드 읽기 |
| `config/ipc.yaml` | 기본 설정. 라이다 4대 + GPS |
| `config/orin.yaml` | Orin 에 와치독을 따로 올릴 때만 |
| `systemd/` | 센서 런치랑 와치독 유닛 파일 |
| `scripts/` | 켜기/끄기, 환경 파일 틀, 실험용 스크립트 |
| `test/` | 단위 테스트, 로스백 시나리오 테스트 |

## 설치 (IPC)

```bash
mkdir -p ~/watchdog_ws/src && cd ~/watchdog_ws/src
git clone https://github.com/utsi09/sensor_watchdog.git
cd ~/watchdog_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select sensor_watchdog

mkdir -p ~/.config/sensor_watchdog ~/.config/systemd/user
cd ~/watchdog_ws/src/sensor_watchdog
cp scripts/env.bash.example ~/.config/sensor_watchdog/env.bash
cp config/ipc.yaml          ~/.config/sensor_watchdog/watchdog.yaml
cp systemd/lidar.service systemd/rtk-gps.service systemd/sensor-watchdog.service ~/.config/systemd/user/
```

고칠 곳

- `env.bash` : 드라이버 워크스페이스 경로, `ROS_DOMAIN_ID`, `RMW_IMPLEMENTATION`, `CYCLONEDDS_URI`. 터미널에서 쓰던 값이랑 같아야 함
- `watchdog.yaml` : 토픽 이름, `unit`. `node_name` 채우면 노드 사라짐/중복도 잡음
- `lidar.service`, `rtk-gps.service` : `ExecStart` 의 `CHANGE_ME` 자리에 평소 쓰던 런치 명령

`ipc.yaml` 은 실차 bag 기준으로 라이다 4대(`/front_m1p`, `/rear_m1p`, `/left_bp`, `/right_bp`)랑 GPS(`/fix`)가 들어있음. 카메라는 토픽 확인 전이라 빠져있음

## 실행

터미널에서 띄워둔 센서 있으면 먼저 끌 것. 안 끄면 중복으로 뜸

```bash
systemctl --user daemon-reload
systemctl --user start lidar rtk-gps
systemctl --user start sensor-watchdog
journalctl --user -u sensor-watchdog -f
```

로그에 `[front_m1p] HEALTHY` 뜨면 정상

부팅 때 자동 시작

```bash
loginctl enable-linger $USER
systemctl --user enable lidar rtk-gps sensor-watchdog
```

`dry_run: true` 면 재시작은 안 하고 `events.csv` 에 `DRY_RUN_WOULD_*` 만 남김. 처음엔 이걸로 오탐 없는지 볼 것

## Orin 카메라 (SSH 재시작)

와치독은 IPC 에 하나만 띄움. Orin 카메라는 재시작할 때만 SSH 로 Orin 의 systemd 를 부름. Orin 에는 `env.bash` 랑 `cam.service` 만 두면 되고 빌드 필요 없음

```bash
# Orin
systemctl --user daemon-reload
loginctl enable-linger $USER      # SSH 로 systemctl --user 쓰려면 필요
systemctl --user start cam

# IPC
ssh-keygen -t ed25519 -f ~/.ssh/id_watchdog -N "" -C "watchdog@ipc"
ssh-copy-id -i ~/.ssh/id_watchdog.pub orin      # orin 은 ~/.ssh/config 의 Host 별칭
```

암호 없는 키라서 Orin 의 `~/.ssh/authorized_keys` 해당 줄 앞에 아래를 붙여서 재시작만 되게 막음

```
command="systemctl --user restart cam.service",no-pty,no-port-forwarding,no-agent-forwarding,no-X11-forwarding ssh-ed25519 AAAA... watchdog@ipc
```

로그에 `action done exit=255` 가 반복되면 SSH 접속 실패. Orin 재설치했으면 `ssh-keygen -R <Orin IP>` 하고 다시 접속해서 호스트 키 받을 것

## 로그

| 로그 | 뜻 |
| --- | --- |
| `GRACE` | 시작/재시작 직후 유예 |
| `HEALTHY` | 정상 |
| `HOLDING: NO_PUBLISHER` | 고장 감지. 2초 더 지켜보는 중 |
| `COOLDOWN` | 직전 재시작 후 30초 안 지남 |
| `MONITOR_ONLY` | 재시작 대상 아닌 고장. 기록만 |
| `BLOCKED_COMMON_CAUSE` | 여러 유닛이 동시에 죽음. 네트워크/호스트 확인 |
| `BLOCKED_GATE` | 게이트 조건 안 맞아서 대기 |
| `WAIT_SHARED_ACTION` | 같은 유닛을 다른 센서가 재시작 중 |
| `DUPLICATE_NOT_OURS` | 발행자가 둘인데 와치독이 띄운 게 아님. 직접 정리 |
| `STOPPING_DUPLICATE` | 와치독이 띄운 유닛이 중복이라 끄는 중 |
| `DRY_RUN_WOULD_service` | 감지 전용 모드. 원래라면 재시작했을 시점 |
| `ACTION restart lidar.service` | 실제 재시작 |
| `EXHAUSTED` | 다 해봤는데 실패. 직접 확인 |

| 고장 코드 | 뜻 | 처리 |
| --- | --- | --- |
| `NODE_NOT_VISIBLE` | 설정한 노드가 그래프에 없음 | 2초 뒤 재시작 |
| `NO_PUBLISHER` | 토픽 발행자 0개 | 2초 뒤 재시작 |
| `DIAG_STALE` | 드라이버 diag 보고 끊김 | 2초 뒤 재시작 |
| `DIAG_ERROR` | 드라이버 diag 가 ERROR | 5초 지속 시 재시작 |
| `DUPLICATE` | 발행자나 같은 이름 노드가 둘 이상 | 5초 지속 시 와치독이 띄운 유닛만 stop |

`/diagnostics` 는 1초마다 센서별로 발행. level 0 정상, 1 유예 중, 2 고장
로그 파일은 `~/.local/state/sensor_watchdog/events.csv`

## 설정 키

전체는 `config/ipc.yaml`. 자주 바꾸는 것만

| 키 | ipc.yaml 값 | 뜻 |
| --- | --- | --- |
| `dry_run` | `false` | true 면 판정/기록만 하고 재시작 안 함 |
| `log_dir` | `~/.local/state/sensor_watchdog` | `events.csv` 위치. `""` 면 끔 |
| `startup_grace_sec` | `30.0` | 시작/재시작 직후 유예. 드라이버 기동 시간보다 길어야 함 |
| `fault_hold_sec` | `2.0` | 고장이 이만큼 지속되면 재시작 |
| `slow_fault_hold_sec` | `5.0` | `DIAG_ERROR` 에 적용 |
| `duplicate_hold_sec` | `5.0` | 중복이 이만큼 지속되면 처리 |
| `cooldown_sec` | `30.0` | 재시작 사이 최소 간격 |
| `attempts_per_step` | `2` | 단계당 시도 횟수 |
| `ladder` | `[lifecycle, service]` | 복구 순서. `power` 추가 가능 |
| `common_cause_min` | `2` | 이 개수 이상 유닛이 동시에 죽으면 재시작 안 함 |
| `gate_topic` | `""` | 재시작 허가 토픽. `""` 면 항상 허용 |
| `heartbeat_host` | `""` | MCU 주소. `""` 면 끔 |

센서별 (`<id>.` 아래)

| 키 | 뜻 |
| --- | --- |
| `topic` | 필수. 발행자 수 세는 데만 씀 (타입 불필요) |
| `unit` | 재시작할 systemd 유닛. 같은 값이면 한 묶음 |
| `node_name` | 채우면 노드 사라짐/중복도 감지 |
| `diag_names` | `/diagnostics` 에서 이 센서로 볼 status 이름 조각 |
| `diag_timeout_sec`, `diag_error_level` | diag 판정 기준 (1 WARN / 2 ERROR / 3 STALE 부터 고장) |
| `systemctl_cmd` | 이 센서만 다른 명령으로 재시작할 때 (SSH 등). 시스템 유닛이면 `["sudo", "-n", "systemctl"]` |
| `lifecycle_node`, `power_cmd` | 설정한 경우에만 해당 단계 사용 |

## 게이트

차량 쪽 토픽을 읽어서 조건 맞을 때만 재시작하게 할 수 있음

```yaml
gate_topic: /vehicle/status/gear_status
gate_type: autoware_vehicle_msgs/msg/GearReport
gate_prefix: stamp       # 값 앞에 오는 것. none / stamp / header
gate_field_bytes: 1      # report 가 uint8
gate_ok_value: 22        # PARK
```

값이 메시지의 첫 필드(stamp 나 Header 제외)여야 읽을 수 있음
`gate_bypass_after_sec` 를 양수로 주면 고장이 그만큼 지속될 때 게이트 무시하고 재시작

## MCU 하트비트

`heartbeat_host` 를 주면 0.2초마다 UDP 로 한 줄 보냄. MCU 펌웨어는 이 레포에 없음

```
WD <틱번호> <정상수>/<센서수> <레벨>
예) WD 1234 5/5 0
```

## 실험용 스크립트

- `scripts/bag_diag_check.py` : 로스백에서 토픽 끊김이랑 `/diagnostics` 보고를 대조. 드라이버 diag 로 끊김을 잡을 수 있는지 보는 용도
- `scripts/hz_ab_test.py` : 구독자가 하나 더 붙었을 때 토픽 Hz 가 떨어지는지 측정
