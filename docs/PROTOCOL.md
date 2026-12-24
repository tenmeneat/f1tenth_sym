# 백엔드 ↔ GUI 프로토콜 (v1)

- WebSocket: `ws://<host>:8080/ws`, 모든 메시지는 `type` 필드가 있는 JSON
- 맵 이미지: `GET /api/map.png`
- 단위: m, m/s, rad, s. 좌표는 전부 **map 프레임**으로 변환되어 나간다. x 오른쪽, y 위쪽, yaw는 반시계 방향
- pose는 항상 `[x, y, yaw]`. 유효하지 않은 숫자(NaN/Inf)는 `null`
- 접속 직후 `hello`, `map`, `topics`, `laps`의 최신 값을 받는다 (아직 없는 것은 생길 때 온다)
- 느린 클라이언트에는 종류별 최신 메시지만 남기고 중간 프레임을 건너뛴다

## 서버 → GUI

### `hello`
```json
{"type":"hello","protocol":1,"rate_hz":30.0,"ego":"ego_racecar"}
```

### `map` (맵을 받을 때마다)
```json
{"type":"map","url":"/api/map.png?v=1","width":2048,"height":2048,"resolution":0.05,"origin":[-51.225,-51.225,0.0]}
```
이미지는 위쪽이 +y다. 흰색 255는 주행 가능, 205는 미확인, 0은 벽.
`origin`은 이미지 **왼쪽 아래** 모서리의 map 좌표다. origin의 yaw가 0일 때:
```js
px = (x - origin[0]) / resolution
py = height - (y - origin[1]) / resolution
```

### `state` (30 Hz)
```json
{
  "type":"state", "paused":false, "can_pause":true, "can_teleop":true,
  "cars":[{
    "id":"ego_racecar", "pose":[-6.48,0.1,0.0],
    "speed":2.0, "speed_lateral":0.0, "yaw_rate":0.0,
    "command":{"speed":2.0,"steer":0.0,"source":"drive"},
    "collision":false, "age":0.004,
    "lap":{"count":2,"last":31.42,"best":30.98,"current":12.3}
  }],
  "scan":{"car":"ego_racecar","pose":[-6.2,0.1,0.0],"angle_min":-2.356194,"angle_increment":0.00575383,"ranges_mm":[1234,null]}
}
```
- `cars[0]`이 ego. 상대는 `opp_racecar`, `opp_racecar2`, ... 순서대로 발견되는 즉시 추가된다
- `command`: 마지막 명령. 받은 적이 없으면 `null`. `source`는 `drive`(알고리즘) 또는 `cmd_vel`(키보드 조종)
- `age`: 마지막 odom을 받은 뒤 지난 시간. 일시정지가 아닌데 계속 커지면 시뮬이 멈춘 것
- `collision`: 순간값. 누적 기록은 `laps`에 있다
- `lap.current`: 출발선을 아직 안 지났으면 `null`
- `scan`: ego만 제공. 스캔이 오기 전에는 `null`. `ranges_mm`의 `null`은 유효 범위 밖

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
출발선은 `pose`를 중심으로 yaw에 수직인 선이고, yaw 방향으로 지날 때 랩을 센다. 처음에는 ego의 시작 위치다.
차를 옮기면 진행 중인 랩은 무효가 된다. `collisions`는 충돌 위치 목록이다.

### `topics` (변경 시)
```json
{"type":"topics","topics":[{"topic":"/raceline","msg_type":"nav_msgs/msg/Path"}]}
```
화면에 겹쳐 그릴 수 있는 토픽. 지원 타입: `Path`, `Marker`, `MarkerArray`, `PoseArray`, `PoseStamped`, `PointStamped`.

### `overlay` (구독한 토픽만, 최대 10 Hz)
공통 필드는 `topic`, `error`, `kind`다. 매번 **그 토픽의 전체 상태**가 오므로 이전 것을 지우고 다시 그리면 된다.

| `kind` | 추가 필드 |
|---|---|
| `path` | `points: [[x,y], ...]` |
| `poses` | `poses: [[x,y,yaw], ...]` |
| `point` | `point: [x,y]` |
| `markers` | `markers: [...]` (삭제와 수명은 백엔드가 처리) |
| `null` | 표시할 데이터 없음. `error` 확인 |

```json
{"ns":"","id":0,"shape":"sphere","pose":[1.0,0.0,0.0],"scale":[0.2,0.2,0.2],"color":[1,0,0,1],"points":[],"colors":[],"text":""}
```
- `shape`: `arrow` `cube` `sphere` `cylinder` `line_strip` `line_list` `cube_list` `sphere_list` `points` `text` `mesh` `triangle_list` `unknown`
- `color`는 0~1 범위의 RGBA. `points`는 이미 map 좌표이므로 `pose`를 다시 적용하지 않는다
- `error`: 알 수 없는 프레임이면 이유가 들어온다. 지원 프레임은 `map`, `<차 id>/base_link`, `<차 id>/laser`

### `error`
```json
{"type":"error","command":"place","message":"missing field 'y'"}
```
잘못된 명령을 보낸 클라이언트에만 간다. JSON이나 형식 자체가 잘못됐으면 `command`가 없다.

## GUI → 서버

| 메시지 | 동작 |
|---|---|
| `{"type":"place","car":"ego_racecar","x":0,"y":0,"yaw":0}` | 차를 옮기고, 그 위치를 `reset` 위치로 저장 |
| `{"type":"reset"}` | 모든 차를 마지막 `place` 위치(없으면 시작 위치)로 |
| `{"type":"pause","paused":true}` | 일시정지/재개. `can_pause`가 `false`면 에러 |
| `{"type":"teleop","speed":2.0,"steer":1}` | 키보드 조종. 누르는 동안 0.1초마다 보낸다 |
| `{"type":"start_line","x":0,"y":0,"yaw":0}` | 출발선 변경 |
| `{"type":"clear_laps"}` | 랩과 충돌 기록 삭제 |
| `{"type":"subscribe","topic":"/raceline"}` / `unsubscribe` | 오버레이 켜기/끄기 (클라이언트별) |

## 원본 시뮬레이터에서 오는 제약

- `teleop`은 0.4초 동안 안 오거나 연결이 끊기면 자동 정지한다. `steer`는 부호만 쓰이고 조향각은 ±0.3 rad 고정이다 (+가 좌회전).
- 원본은 마지막 `/drive` 명령을 계속 유지한다. `place`나 `reset` 뒤에도 차는 그 명령대로 계속 달린다. 세우려면 `teleop`을 `speed: 0`으로 보낸다. 알고리즘이 `/drive`를 계속 보내면 다시 움직인다.
- 원본은 일시정지 중에 위치 변경을 무시한다. 그래서 백엔드가 잠깐 재개했다가 옮긴 뒤 다시 멈춘다(약 0.1초).
- 차 한 대를 옮기면 원본이 모든 차를 리셋해서 다른 차의 속도도 0이 된다.
- 랩타임은 odom 타임스탬프 기준이다. PC가 느려 시뮬이 실시간보다 늦으면 랩타임도 길게 나온다. 정확한 비교에는 `sim.yaml`의 `use_sim_time: True`를 쓴다.
- 맵 교체는 원본이 지원하지 않는다. `sim.yaml`을 바꾸고 시뮬을 재시작해야 한다.
