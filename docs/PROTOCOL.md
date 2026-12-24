# 시뮬레이터 ↔ GUI 프로토콜 (v1)

- WebSocket: `ws://<host>:8080/ws`, 모든 메시지는 `type` 필드가 있는 JSON
- 맵 이미지: `GET /api/map.png`
- 단위: m, m/s, rad, s. 좌표는 전부 **map 프레임**으로 변환되어 나간다. x 오른쪽, y 위쪽, yaw는 반시계 방향
- pose는 항상 `[x, y, yaw]`. 유효하지 않은 숫자(NaN/Inf)는 `null`
- 접속 직후 `hello`, `map`, `topics`, `laps`의 최신 값을 받는다 (아직 없는 것은 생길 때 온다)
- 시뮬레이터와 관전 모드(실차, rosbag)가 같은 형식을 쓴다. `hello.mode`로 구분한다
- 느린 클라이언트에는 종류별 최신 메시지만 남기고 중간 프레임을 건너뛴다

## 서버 → GUI

### `hello`
```json
{"type":"hello","protocol":1,"mode":"sim","rate_hz":30.0,"ego":"ego_racecar",
 "commands":["add_obstacle","clear_laps","clear_obstacles","initial_pose","load_map","opponent","pause","place","remove_obstacle","reset","start","start_line","subscribe","teleop","unsubscribe"],
 "vehicle":{"length":0.58,"width":0.31,"wheelbase":0.3302,"center_offset":-0.0063,"max_steer":0.4189,"max_speed":20.0}}
```
- `mode`: `"sim"` 또는 `"watch"`
- `commands`: 지금 쓸 수 있는 명령. 여기 없는 버튼은 숨긴다. 관전 모드는 `start_line`, `clear_laps`, `initial_pose`, `subscribe`, `unsubscribe`만 있다
- 차체는 `pose`에서 yaw 방향으로 `center_offset`만큼 나간 점을 중심으로 `length` × `width` 사각형을 그린다. `pose`가 시뮬에서는 무게중심, 실차에서는 뒤축이라 값이 다르다

### `map` (접속 시, 맵이 바뀔 때)
```json
{"type":"map","name":"levine","available":["Spielberg","blank","levine","levine_obs"],
 "url":"/api/map.png?v=1","width":2048,"height":2048,"resolution":0.05,"origin":[-51.225,-51.225,0.0]}
```
`available`은 `load_map`으로 고를 수 있는 맵이다. 관전 모드에서는 `available`이 `[]`, `name`이 `null`이고, 차가 `/map`을 보내기 전에는 `map` 메시지 자체가 없다. `url`은 맵이 바뀔 때마다 달라진다.

이미지는 위쪽이 +y다. 흰색 255는 주행 가능, 205는 미확인, 0은 벽.
`origin`은 이미지 **왼쪽 아래** 모서리의 map 좌표다. origin의 yaw가 0일 때:
```js
px = (x - origin[0]) / resolution
py = height - (y - origin[1]) / resolution
```

### `state` (30 Hz)
```json
{
  "type":"state", "time":12.34, "paused":false, "hold":false, "sim":{"rate":1.0,"drive_hz":50}, "age":null,
  "cars":[{
    "id":"ego_racecar", "pose":[-6.48,0.1,0.0],
    "speed":2.0, "steer":0.05, "yaw_rate":0.3, "slip":0.02,
    "command":{"speed":2.0,"steer":0.1,"source":"drive"},
    "collision":false,
    "lap":{"count":2,"last":31.42,"best":30.98,"current":12.3},
    "estimate":{"pose":[-6.4,0.1,0.0],"age":0.01,"from":{"topic":"/tf","frames":["map","odom","base_link"]},
      "error":{"distance":0.08,"angle":0.01},"jumps":{"count":0,"size":null,"ago":null}}
  }],
  "from":{"pose":{"topic":"/ego_racecar/odom","frames":[]},"speed":"/ego_racecar/odom","scan":"/scan","drive":"/drive","map":null,"command":null,"joystick":null},
  "scan":{"car":"ego_racecar","pose":[-6.2,0.1,0.0],"mount":[0.1036,0.0,0.0],"angle_min":-2.356194,"angle_increment":0.00436741,"ranges_mm":[1234,null]}
}
```
- `from`: 각 값이 실제로 나온 토픽 이름. 없으면 `null`. 화면에 이름을 쓸 때는 이 값을 쓰고 고정된 이름을 쓰지 않는다. `pose.frames`는 `/tf`에서 이어진 프레임. 시뮬에서 `map`이 `null`이면 시뮬레이터가 맵을 발행하지 않는 것이고(`topics:=car`), 그때 `map` 메시지는 시뮬레이터가 쓰는 진짜 벽이다
- `estimate`: 시뮬의 ego에만. 실행 중인 위치 추정이 믿는 위치이고 `pose`가 진짜 위치다. 위치 추정이 없으면 `null`
  - `error`: 같은 시각의 진짜 위치와의 차이. `age`: 마지막 추정 후 지난 시간. `map → odom`이 멈추면 `odom`이 계속 와도 커진다
  - `jumps`: 차가 갈 수 있는 거리보다 크게 튄 횟수, 마지막 크기(m), 지난 시간(초). 관전 모드에서는 `cars[0].jumps`에 같은 형식으로 온다
- `hold`: 시뮬에서만. `true`면 Start를 기다리며 `/drive`를 무시하는 중
- `sim`: 시뮬에서만. `rate`는 실제 시간 대비 속도(1.0이 정상), `drive_hz`는 `/drive`를 받는 주기. 아직 못 쟀으면 `null`
- `scan.local`: 관전 모드에서만. `true`면 차의 위치를 몰라서 `scan.pose`가 map이 아니라 **차 기준**(x 앞, y 왼쪽)이다. 이때 `cars[0].pose`는 `null`이다. 이 스캔을 맵 위에 그리면 안 된다
- `scan.mount`: `pose` 기준 라이다의 위치
- `age`: 관전 모드에서만 `{"pose":0.02,"odom":0.01,"scan":0.03,"command":0.01,"drive":0.01,"joystick":null,"vesc":0.02}`. 마지막 수신 후 지난 시간(초)이고 한 번도 못 받았으면 `null`. 값이 커지면 신호가 끊긴 것이니 화면에 표시한다
- 관전 모드에서 일부 토픽만 0.5초 넘게 끊기면 그 토픽의 값은 `null`이 된다. `pose`만 마지막 위치를 유지한다. 전부 멈추면(rosbag 일시정지) 마지막 값이 그대로 남는다
- 관전 모드의 값은 차가 보낸 것만 쓴다
  - `pose`: 위치 추정 결과를 `base_link`로 옮긴 것
  - `speed`: `/odom`. `/odom`을 받은 적이 없을 때만 위치 토픽의 속도
  - `yaw_rate`: 추정 위치의 방향이 0.2초 동안 변한 양. `/odom`의 값은 조향 명령으로 계산한 것이라 쓰지 않는다
  - `steer`, `slip`, `collision`: 재는 센서가 없어 항상 `null`
- `command.applied`: 관전 모드에서만. `true`면 `/ackermann_cmd`, 즉 차에 실제로 들어간 명령이고, `false`면 `/drive`만 보여서 차에 들어갔는지 알 수 없다
- `vesc`: 관전 모드에서만 `{"voltage":11.8,"fault":0}`. `fault`는 VESC 오류 코드이고 0이 정상. `vesc_msgs`가 설치되지 않았거나 신호가 없으면 `null`
- `time`: 시뮬 시간. 관전 모드에서는 처음 받은 위치 메시지부터 흐른 시간. 일시정지 중에는 멈춘다. 랩타임도 이 시간 기준이다
- `cars[0]`이 ego, 이어서 `opp_racecar`, `opp_racecar2`, ... 순서
- `speed`, `steer`는 실제 값이고 `command`는 목표값. `source`는 `"drive"`(알고리즘), `"teleop"`(키보드), `"joystick"`(관전 모드에서 조이스틱이 `/drive`를 막고 있음), 아직 명령이 없으면 `null`
- `slip`: 차체 미끄럼각. 진행 방향은 `yaw + slip`
- `collision`: 순간값. 누적 기록은 `laps`에 있다
- `lap.current`: 출발선을 아직 안 지났으면 `null`
- `scan`: ego만 제공. `ranges_mm`의 `null`은 유효 범위 밖이거나 최대 거리까지 닿은 것이 없는 빔

빔 `i`의 점:
```js
a = scan.pose[2] + angle_min + i * angle_increment
x = scan.pose[0] + ranges_mm[i] / 1000 * Math.cos(a)
y = scan.pose[1] + ranges_mm[i] / 1000 * Math.sin(a)
```

### `laps` (변경 시)
```json
{"type":"laps","start_line":{"pose":[-9.0,0.0,0.0],"half_width":1.5},
 "cars":[{"id":"ego_racecar","laps":[{"n":1,"time":31.42,"collisions":0}],"collisions":[[-8.0,0.38]]}]}
```
출발선은 `pose`를 중심으로 yaw에 수직인 선이고, yaw 방향으로 지날 때 랩을 센다. 처음에는 ego의 시작 위치다. 관전 모드에서 아직 위치를 못 받았으면 `start_line`이 `null`이다.
차를 옮기면 그 차의 진행 중인 랩은 무효가 된다. 맵을 바꾸면 기록이 전부 지워진다. `collisions`는 충돌 위치 목록이다.

### `obstacles` (시뮬만, 접속 시와 변경 시)
```json
{"type":"obstacles","obstacles":[{"id":1,"pose":[3.0,0.0,0.0],"size":[0.4,0.4,0.3]}]}
```
`pose`는 상자의 중심, `size`는 x, y, z 크기(m). 라이다에 보이고 부딪히면 차가 선다. 높이는 화면 표시용이고 라이다에는 항상 보인다. 맵을 바꾸면 지워진다.

### `topics` (변경 시)
```json
{"type":"topics","topics":[{"topic":"/raceline","msg_type":"nav_msgs/msg/Path","nodes":["planner"]}]}
```
지금 발행 중인 모든 토픽과 발행하는 노드. 1초마다 확인하고, 구독자만 있는 이름은 넣지 않는다 (`/rosout`, `/parameter_events` 제외).
그릴 수 있는 타입은 `Path`, `Marker`, `MarkerArray`, `PoseArray`, `PoseStamped`, `PointStamped`, `LaserScan`, `PointCloud2`, `OccupancyGrid`이고, 나머지는 값으로 온다.

### `overlay` (구독한 토픽만, 최대 10 Hz)
공통 필드는 `topic`, `error`, `kind`다. 매번 **그 토픽의 전체 상태**가 오므로 이전 것을 지우고 다시 그리면 된다.

| `kind` | 추가 필드 |
|---|---|
| `path` | `points: [[x,y], ...]` |
| `poses` | `poses: [[x,y,yaw], ...]` |
| `point` | `point: [x,y]` |
| `points` | `points: [[x,y], ...]` (스캔, 점군, 맵의 벽). `local: true`가 있으면 `scan.local`처럼 차 기준 |
| `values` | `values: {"drive.speed": 2.0, ...}` (그릴 수 없는 타입, 최대 5 Hz) |
| `markers` | `markers: [...]` (삭제와 수명은 서버가 처리) |
| `null` | 표시할 데이터 없음. `error` 확인 |

```json
{"ns":"","id":0,"shape":"sphere","pose":[1.0,0.0,0.0],"scale":[0.2,0.2,0.2],"color":[1,0,0,1],"points":[],"colors":[],"text":""}
```
- `shape`: `arrow` `cube` `sphere` `cylinder` `line_strip` `line_list` `cube_list` `sphere_list` `points` `text` `mesh` `triangle_list` `unknown`
- `color`는 0~1 범위의 RGBA. `points`는 이미 map 좌표이므로 `pose`를 다시 적용하지 않는다
- `error`: 알 수 없는 프레임이면 이유가 들어온다. 시뮬(`topics:=gym`)의 지원 프레임은 `map`, `<차 id>/base_link`, `<차 id>/laser`. `topics:=car`와 관전 모드는 `/tf`, `/tf_static`으로 `map`에 이어진 프레임이고, 위치는 위치 추정이 믿는 대로 그려진다

### `error`
```json
{"type":"error","command":"place","message":"missing field 'y'"}
```
잘못된 명령을 보낸 클라이언트에만 간다. JSON이나 형식 자체가 잘못됐으면 `command`가 없다.

## GUI → 서버

`hello.commands`에 없는 명령을 보내면 `error`가 온다.

| 메시지 | 동작 |
|---|---|
| `{"type":"place","car":"ego_racecar","x":0,"y":0,"yaw":0}` | 차를 옮기고, 그 위치를 `reset` 위치로 저장. 벽이나 맵 밖이면 에러 |
| `{"type":"reset"}` | 모든 차를 마지막 `place` 위치(없으면 시작 위치)로 옮기고 `start`를 기다린다 |
| `{"type":"start"}` | `hold`를 풀고 `/drive`를 따른다 |
| `{"type":"initial_pose","x":0,"y":0,"yaw":0}` | 시뮬: ego를 옮기고 위치 추정에도 알린다. 관전 모드: 위치 추정에만 알린다. MCL에는 `/initialpose`로, Cartographer에는 서비스로 보낸다. 받을 노드가 없거나 Cartographer가 거절하면 에러 |
| `{"type":"opponent","on":true}` | 상대 차를 넣거나 모두 뺀다 |
| `{"type":"add_obstacle","x":0,"y":0,"yaw":0,"size":[0.3,0.3,0.3]}` | 장애물 추가. 크기는 0.05~5 m. 벽이나 차 위면 에러 |
| `{"type":"remove_obstacle","id":1}` / `clear_obstacles` | 장애물 하나 / 전부 삭제 |
| `{"type":"pause","paused":true}` | 일시정지/재개 |
| `{"type":"load_map","name":"Spielberg"}` | 맵 교체. 모든 차와 기록이 초기화된다. 1~2초 걸릴 수 있다 |
| `{"type":"teleop","speed":2.0,"steer":0.2}` | 직접 조종. `steer`는 rad, +가 좌회전. `car`를 넣으면 다른 차도 조종 |
| `{"type":"start_line","x":0,"y":0,"yaw":0}` | 출발선 변경 |
| `{"type":"clear_laps"}` | 랩과 충돌 기록 삭제 |
| `{"type":"subscribe","topic":"/raceline"}` / `unsubscribe` | 오버레이 켜기/끄기 (클라이언트별) |

## 동작 규칙

- `teleop`은 누르는 동안 0.1초마다 보낸다. 0.4초 동안 안 오거나 연결이 끊기면 자동 정지한다. 그동안 그 차로 오는 `/drive`는 무시된다.
- 처음, `reset`, `load_map` 뒤에는 `start`를 기다린다 (`autostart`를 켜면 기다리지 않는다). `teleop`은 기다리는 중에도 된다.
- `place` 뒤에는 정지 상태에서 시작한다. 알고리즘이 `/drive`를 계속 보내고 있으면 바로 다시 달린다.
- `/drive`가 끊겨도 마지막 명령은 유지된다 (`f1tenth_gym_ros`와 같다).
- 일시정지 중에도 `place`, `reset`, `load_map`이 동작한다.
