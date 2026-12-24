# f1tenth_sym

ROS 2 Humble용 F1TENTH 시뮬레이터. 이 레포 하나로 동작하며 `f1tenth_gym`, `f1tenth_gym_ros` 설치가 필요 없다.

- 차량 동역학(single-track, RK4)은 [f1tenth_gym](https://github.com/f1tenth/f1tenth_gym)의 모델을 가져왔다. LiDAR와 충돌 판정은 정확하게 다시 만들었다
- 토픽 이름은 `f1tenth_gym_ros`와 같아서 기존 알고리즘 노드를 그대로 쓸 수 있다
- 실차 주행이나 rosbag을 같은 화면으로 보는 **관전 모드**가 있다
- 화면은 웹 GUI로 붙인다. GUI는 아직 없고, 메시지 형식은 [docs/PROTOCOL.md](docs/PROTOCOL.md)에 있다

```
알고리즘 노드 ⇄ ROS 2 토픽 ⇄ f1tenth_sym (시뮬레이터 + 웹 서버) ⇄ WebSocket ⇄ 브라우저 GUI
```

## 설치

```bash
mkdir -p ~/sim_ws/src && cd ~/sim_ws/src && git clone https://github.com/tenmeneat/f1tenth_sym.git
```

```bash
cd ~/sim_ws && rosdep install -i --from-paths src --rosdistro humble -y
```

```bash
colcon build --symlink-install && source install/setup.bash
```

## 실행

```bash
ros2 launch f1tenth_sym sim.launch.py map:=levine num_agents:=2
```

첫 실행은 코드 컴파일 때문에 10초 이상 걸릴 수 있다. 설정은 [config/sim.yaml](config/sim.yaml)에 있고, 자주 쓰는 것은 launch 인자로 덮어쓴다: `map`, `num_agents`, `host`, `port`, `web_dir`, `maps_dir`, `localization_topic`, `config`.

`host`의 기본값은 이 PC에서만 접속되는 `127.0.0.1`이다. `0.0.0.0`으로 열면 인증이 없어서 같은 네트워크의 누구나 조작할 수 있다.

## 관전 모드 (실차, rosbag)

```bash
ros2 launch f1tenth_sym watch.launch.py
```

**실차가 켜진 네트워크에서는 `sim.launch.py`를 쓰지 않는다.** 시뮬레이터는 가짜 `/scan`, `/map`, `/tf`를 발행해서 차의 알고리즘을 속인다. 다른 노드가 `/scan`을 발행하고 있으면 시뮬레이터가 시작을 거부하고, 실행 중에 나타나면 스스로 종료한다. 그래도 `ROS_DOMAIN_ID`를 차와 다르게 두는 것이 안전하다.

관전 모드는 듣기만 한다. 차를 움직이거나 멈추는 기능은 없다.

- 보는 PC의 `ROS_DOMAIN_ID`와 `RMW_IMPLEMENTATION`을 차와 똑같이 맞춘다
- 구독: `/pf/pose/odom`(위치), `/odom`(실제 속도), `/scan`, `/ackermann_cmd`(차에 들어간 명령), `/drive`, `/teleop`, `/sensors/core`(배터리, 모터 오류), `/map`, `/tf_static`. 이름이 다르면 `pose_topic`, `odom_topic`, `scan_topic`, `command_topic`, `drive_topic`, `map_topic` 인자로 바꾼다. 나머지는 [config/watch.yaml](config/watch.yaml)
- 차가 보낸 값만 보여준다. 끊긴 값은 빈칸이 되고, 재는 센서가 없는 값(실제 조향각, 미끄럼각, 충돌)은 항상 빈칸이다
- 위치 메시지에 `child_frame_id`가 없으면 라이다 위치로 본다(f1tenth `particle_filter`의 방식). 직접 만든 위치 추정 노드가 뒤축 위치를 보낸다면 `child_frame_id`를 `base_link`로 채우거나 `pose_frame:=base_link`로 실행한다
- 배터리와 모터 오류를 보려면 GUI를 켜는 PC에도 `vesc_msgs`가 빌드되어 있어야 한다
- 상대 차 검출, 레이싱 라인은 `Marker`, `Path` 토픽을 오버레이로 켜서 본다. 전용 메시지만 나오는 토픽은 볼 수 없다
- 랩타임은 위치 메시지의 시각으로 잰다. 출발선은 처음 받은 차 위치이고, GUI나 `start_line` 설정으로 바꾼다. 위치가 튀거나 1초 넘게 끊기면 그 랩은 버린다
- 조향각, 미끄럼각, 충돌은 실차에서 측정하는 토픽이 없어 표시되지 않는다
- rosbag은 `ros2 bag play <폴더>`로 틀면 된다. 녹화할 때 위 토픽들이 들어 있어야 한다

## 시뮬레이터 토픽

| 토픽 | 타입 | 방향 |
|---|---|---|
| `/scan`, `/opp_scan` | `LaserScan` | 발행 (100 Hz) |
| `/ego_racecar/odom`, `/opp_racecar/odom` | `Odometry` | 발행 (100 Hz) |
| `/ego_racecar/opp_odom`, `/opp_racecar/opp_odom` | `Odometry` (상대 차) | 발행 |
| `/ego_racecar/collision`, `/opp_racecar/collision` | `Bool` | 발행 |
| `/map`, `/tf`, `/tf_static`, `/clock` | | 발행 |
| `/drive`, `/opp_drive` | `AckermannDriveStamped` | 구독 |
| `/initialpose`, `/goal_pose` | ego / 상대 차 위치 지정 | 구독 |
| `/cmd_vel` | `Twist` (teleop_twist_keyboard) | 구독 |
| `/pause_sim` | `Bool` | 구독 |

세 번째 차부터는 번호가 붙는다: `/opp_drive2`, `/opp_scan2`, `/opp_racecar2/odom`, `/goal_pose2`.

`/clock`은 메시지 시각과 같은 값이라 `use_sim_time`을 켠 노드와 끈 노드를 섞어 써도 된다.

위치추정 노드 없이 돌리려면 `localization_topic:=/pf/pose/odom`을 준다. ego의 정답 위치가 그 토픽으로 나온다. 위치추정 노드를 함께 띄울 때는 쓰지 않는다 (같은 토픽에 두 노드가 발행하게 된다).

## 맵 추가

ROS map_server 형식의 yaml과 이미지를 `maps/`에 넣고 다시 빌드한다. 다른 폴더의 맵은 `map:=/절대/경로/map.yaml`로 바로 열 수 있다. 시작 위치를 정하려면 yaml에 `start_pose: [x, y, yaw]`를 추가한다. 없으면 (0, 0)에서 가장 가까운 빈 곳에서 시작한다.

## GUI 붙이기

- 개발 중: Vite 같은 `localhost` 개발 서버에서 `ws://localhost:8080/ws`로 바로 접속된다
- 배포: 빌드 결과를 `web/`에 넣고 `colcon build`하거나 `web_dir:=<폴더>`를 준다. `http://localhost:8080`에서 열린다

## 원본과 다른 점

- 스캔을 물리 스텝마다 한 번(100 Hz)만 발행한다. 원본은 같은 데이터를 250 Hz로 중복 발행한다
- 조향이 명령한 각도에서 멈춘다. 원본은 명령 주변에서 ±0.016 rad씩 떨리고 최대 조향각을 넘는다
- 충돌은 차체 외곽선으로 판정한다. 원본은 LiDAR로만 판정해서 뒤쪽과 옆 뒷부분이 벽을 통과한다. 차는 닿은 자리에 서고, 반대로 움직이면 빠져나온다
- LiDAR 광선은 첫 번째 벽 칸까지의 정확한 거리다. 원본은 각도를 0.18° 단위로 자르고 얇은 벽을 건너뛸 수 있다
- `/map`에서 점유된 칸과 물리 엔진의 벽이 같다
- 메시지 시각의 간격이 물리 스텝(10 ms)과 정확히 같다. PC가 밀리면 따라잡고, 0.1초 넘게 밀리면 건너뛰면서 경고를 남긴다. 이 경고가 뜬 순간의 주행은 믿지 않는다
- 충돌해도 차의 방향이 유지된다. 원본 gym은 방향각까지 0으로 초기화한다
- 위치를 옮기면 마지막 `/drive` 명령이 지워져 정지 상태로 시작한다
- RViz용 차량 모델(URDF)은 발행하지 않는다

## 모델의 한계

원본 모델에서 그대로 가져온 가정이다. 시뮬레이터에서 잘 달려도 실차에서 다를 수 있다.

- 타이어 힘에 상한이 없어서 고속 코너에서도 미끄러져 나가지 않는다
- `base_link`는 무게중심이다 (`f1tenth_gym_ros`와 같음). 실차의 `base_link`는 보통 뒤축이고, 두 점은 0.17 m 떨어져 있다
- 센서와 조향의 통신 지연은 없다

## 테스트

```bash
python3 -m pytest test
```

## 라이선스

`f1tenth_sym/engine/dynamics.py`, `lidar.py`는 f1tenth_gym(MIT, [LICENSE.f1tenth_gym](LICENSE.f1tenth_gym))에서, `maps/`는 f1tenth_gym_ros(MIT, [LICENSE.f1tenth_gym_ros](LICENSE.f1tenth_gym_ros))에서 가져왔다.
