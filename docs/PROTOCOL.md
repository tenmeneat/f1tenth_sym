# 시뮬레이터 ↔ GUI 프로토콜 (v1)

- WebSocket: `ws://<host>:8080/ws`, 모든 메시지는 `type` 필드가 있는 JSON
- 맵 이미지: `GET /api/map.png`
- 단위: m, m/s, rad, s. 좌표는 전부 **map 프레임**으로 변환되어 나간다. x 오른쪽, y 위쪽, yaw는 반시계 방향
- pose는 항상 `[x, y, yaw]`. 유효하지 않은 숫자(NaN/Inf)는 `null`
- 접속 직후 `hello`, `map`, `topics`, `laps`의 최신 값을 받는다 (아직 없는 것은 생길 때 온다)
- 느린 클라이언트에는 종류별 최신 메시지만 남기고 중간 프레임을 건너뛴다

## 서버 → GUI

### `hello`
```json
{"type":"hello","protocol":1,"rate_hz":30.0,"ego":"ego_racecar",
 "vehicle":{"length":0.58,"width":0.31,"wheelbase":0.3302,"max_steer":0.4189,"max_speed":20.0}}
```
차의 `pose`는 무게중심이다. 차체 중심도 거의 같은 위치(6 mm 차이)라서 `pose`를 중심으로 `length` × `width` 사각형을 그리면 된다.

### `map` (접속 시, 맵이 바뀔 때)
```json
{"type":"map","name":"levine","available":["Spielberg","blank","levine","levine_obs"],
 "url":"/api/map.png?v=1","width":2048,"height":2048,"resolution":0.05,"origin":[-51.225,-51.225,0.0]}
```
`available`은 `load_map`으로 고를 수 있는 맵이다. `url`은 맵이 바뀔 때마다 달라진다.

이미지는 위쪽이 +y다. 흰색 255는 주행 가능, 205는 미확인, 0은 벽.
`origin`은 이미지 **왼쪽 아래** 모서리의 map 좌표다. origin의 yaw가 0일 때:
```js
px = (x - origin[0]) / resolution
py = height - (y - origin[1]) / resolution
```

### `state` (30 Hz)
```json
{
  "type":"state", "time":12.34, "paused":false,
  "cars":[{
    "id":"ego_racecar", "pose":[-6.48,0.1,0.0],
    "speed":2.0, "steer":0.05, "yaw_rate":0.3, "slip":0.02,
    "command":{"speed":2.0,"steer":0.1,"source":"drive"},
    "collision":false,
    "lap":{"count":2,"last":31.42,"best":30.98,"current":12.3}
  }],
  "scan":{"car":"ego_racecar","pose":[-6.2,0.1,0.0],"angle_min":-2.356194,"angle_increment":0.00436741,"ranges_mm":[1234,null]}
}
```
- `time`: 시뮬 시간. 일시정지 중에는 멈춘다. 랩타임도 이 시간 기준이다
- `cars[0]`이 ego, 이어서 `opp_racecar`, `opp_racecar2`, ... 순서
- `speed`, `steer`는 실제 값이고 `command`는 목표값. `source`는 `"drive"`(알고리즘), `"teleop"`(키보드), 아직 명령이 없으면 `null`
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
출발선은 `pose`를 중심으로 yaw에 수직인 선이고, yaw 방향으로 지날 때 랩을 센다. 처음에는 ego의 시작 위치다.
차를 옮기면 그 차의 진행 중인 랩은 무효가 된다. 맵을 바꾸면 기록이 전부 지워진다. `collisions`는 충돌 위치 목록이다.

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
| `markers` | `markers: [...]` (삭제와 수명은 서버가 처리) |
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
| `{"type":"place","car":"ego_racecar","x":0,"y":0,"yaw":0}` | 차를 옮기고, 그 위치를 `reset` 위치로 저장. 벽이나 맵 밖이면 에러 |
| `{"type":"reset"}` | 모든 차를 마지막 `place` 위치(없으면 시작 위치)로 |
| `{"type":"pause","paused":true}` | 일시정지/재개 |
| `{"type":"load_map","name":"Spielberg"}` | 맵 교체. 모든 차와 기록이 초기화된다. 1~2초 걸릴 수 있다 |
| `{"type":"teleop","speed":2.0,"steer":0.2}` | 직접 조종. `steer`는 rad, +가 좌회전. `car`를 넣으면 다른 차도 조종 |
| `{"type":"start_line","x":0,"y":0,"yaw":0}` | 출발선 변경 |
| `{"type":"clear_laps"}` | 랩과 충돌 기록 삭제 |
| `{"type":"subscribe","topic":"/raceline"}` / `unsubscribe` | 오버레이 켜기/끄기 (클라이언트별) |

## 동작 규칙

- `teleop`은 누르는 동안 0.1초마다 보낸다. 0.4초 동안 안 오거나 연결이 끊기면 자동 정지한다. 그동안 그 차로 오는 `/drive`는 무시된다.
- `place`, `reset` 뒤에는 정지 상태로 시작한다. 알고리즘이 `/drive`를 계속 보내고 있으면 바로 다시 달린다.
- `/drive`가 끊겨도 마지막 명령은 유지된다 (`f1tenth_gym_ros`와 같다).
- 일시정지 중에도 `place`, `reset`, `load_map`이 동작한다.
