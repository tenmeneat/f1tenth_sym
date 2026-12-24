# f1tenth_sym

원본 [f1tenth_gym_ros](https://github.com/f1tenth/f1tenth_gym_ros) 시뮬레이터에 웹 GUI를 붙이기 위한 ROS 2 Humble 백엔드.
시뮬레이터(물리, LiDAR, 토픽)는 수정하지 않고, 기존 토픽을 WebSocket/HTTP로 중계한다.

```
팀 알고리즘 노드 ⇄ f1tenth_gym_ros (원본) ⇄ f1tenth_web_bridge (이 레포) ⇄ 브라우저 GUI
```

GUI는 아직 없다. GUI가 주고받을 메시지 형식은 [docs/PROTOCOL.md](docs/PROTOCOL.md)에 있다.

## 설치

`f1tenth_gym_ros`의 `dev-humble` 브랜치와 `f1tenth_gym`이 설치된 워크스페이스에서:

```bash
cd ~/sim_ws/src && git clone https://github.com/tenmeneat/f1tenth_sym.git
```

```bash
cd ~/sim_ws && rosdep install -i --from-paths src --rosdistro humble -y
```

```bash
colcon build --symlink-install && source install/setup.bash
```

## 실행

시뮬레이터와 백엔드를 함께:

```bash
ros2 launch f1tenth_web_bridge sim.launch.py num_agent:=2
```

이미 떠 있는 시뮬레이터에 백엔드만:

```bash
ros2 launch f1tenth_web_bridge bridge.launch.py
```

| 인자 | 기본값 | 설명 |
|---|---|---|
| `host` | `127.0.0.1` | 다른 PC나 Docker 밖에서 접속하려면 `0.0.0.0`. 인증이 없어서 같은 네트워크의 누구나 조작할 수 있다 |
| `port` | `8080` | |
| `web_dir` | 패키지의 `web/` | 빌드된 GUI 폴더 (`index.html` 필요) |
| `config`, `num_agent`, `open_foxglove` | 원본과 동일 (`open_foxglove`만 `false`) | `sim.launch.py` 전용, 원본 launch로 전달 |

토픽 이름, 전송 주기(`rate_hz`), 출발선 반폭(`start_line_half_width`), 최소 랩 거리(`min_lap_m`)는 `web_bridge` 노드의 ROS 파라미터다.

## GUI 붙이기

- 개발 중: Vite 같은 `localhost` 개발 서버에서 `ws://localhost:8080/ws`로 바로 접속된다.
- 배포: 빌드 결과를 `web/`에 넣고 `colcon build`하거나 `web_dir:=<폴더>`를 준다. `http://localhost:8080`에서 열린다.

## 테스트

```bash
python3 -m pytest test
```
