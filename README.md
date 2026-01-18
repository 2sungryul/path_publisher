# Path Publisher

ROS2 Jazzy용 원형 경로 발행 패키지입니다. nav_msgs/msg/Path 메시지 형식으로 원형 경로를 발행합니다.

## 기능

- 원형 경로(circular path) 생성 및 발행
- nav_msgs/msg/Path 인터페이스 사용
- 파라미터를 통한 경로 커스터마이징
- 각 포즈의 방향(orientation)은 접선 방향으로 설정

## 발행 토픽

- `/desired_path` (nav_msgs/msg/Path): 원형 경로

## 파라미터

| 파라미터 | 타입 | 기본값 | 설명 |
|---------|------|--------|------|
| center_x | double | 250.0 | 원의 중심 X 좌표 |
| center_y | double | 250.0 | 원의 중심 Y 좌표 |
| radius | double | 50.0 | 원의 반지름 |
| num_points | int | 100 | 경로를 구성하는 점의 개수 |
| frame_id | string | "map" | 좌표계 프레임 ID |
| publish_rate | double | 1.0 | 발행 주기 (Hz) |

## 빌드 방법

```bash
cd ~/turtle_tracker_ws
colcon build --packages-select path_publisher
source install/setup.bash
```

## 실행 방법

### 방법 1: 기본 파라미터로 실행

```bash
ros2 run path_publisher circular_path_publisher_node
```

### 방법 2: Launch 파일 사용 (기본 파라미터)

```bash
ros2 launch path_publisher circular_path_publisher.launch.py
```

### 방법 3: 커스텀 파라미터로 실행

```bash
ros2 launch path_publisher circular_path_publisher.launch.py \
    center_x:=300.0 \
    center_y:=300.0 \
    radius:=75.0 \
    num_points:=200 \
    frame_id:=odom \
    publish_rate:=2.0
```

### 방법 4: 실행 중 파라미터 변경

```bash
ros2 param set /circular_path_publisher center_x 300.0
ros2 param set /circular_path_publisher radius 75.0
```

참고: 실행 중 파라미터를 변경해도 이미 생성된 경로는 변경되지 않습니다. 
경로를 재생성하려면 노드를 재시작해야 합니다.

## 토픽 확인

```bash
# 토픽 리스트 확인
ros2 topic list

# 발행되는 경로 데이터 확인
ros2 topic echo /desired_path

# 발행 주기 확인
ros2 topic hz /desired_path

# 메시지 정보 확인
ros2 topic info /desired_path
```

## Path 메시지 구조

```
nav_msgs/msg/Path:
  header:
    stamp: 현재 시간
    frame_id: "map" (또는 설정된 frame_id)
  poses: [PoseStamped 배열]
    - header:
        stamp: 현재 시간
        frame_id: "map"
      pose:
        position:
          x: 원 위의 점 X 좌표
          y: 원 위의 점 Y 좌표
          z: 0.0
        orientation:
          x, y, z, w: 접선 방향의 quaternion
```

## 시각화

RViz2로 경로를 시각화할 수 있습니다:

```bash
ros2 run rviz2 rviz2
```

RViz2에서:
1. Fixed Frame을 "map"으로 설정
2. Add → By topic → /desired_path → Path 선택
3. 원형 경로가 표시됩니다

## turtle_tracker와 함께 사용

```bash
# 터미널 1: turtlesim과 tracker 실행
ros2 launch turtle_tracker turtle_tracker.launch.py

# 터미널 2: 경로 발행
ros2 run path_publisher circular_path_publisher_node

# 터미널 3: 거북이 조종
ros2 run turtlesim turtle_teleop_key
```

## 의존성

- ROS2 Jazzy
- rclcpp
- nav_msgs
- geometry_msgs
- tf2
- tf2_geometry_msgs

## 예제 사용 사례

### 1. 작은 원형 경로
```bash
ros2 launch path_publisher circular_path_publisher.launch.py \
    radius:=30.0 num_points:=50
```

### 2. 큰 원형 경로
```bash
ros2 launch path_publisher circular_path_publisher.launch.py \
    radius:=100.0 num_points:=200
```

### 3. 고주파 발행
```bash
ros2 launch path_publisher circular_path_publisher.launch.py \
    publish_rate:=10.0
```

## 패키지 구조

```
path_publisher/
├── CMakeLists.txt
├── package.xml
├── README.md
├── src/
│   └── circular_path_publisher_node.cpp
├── include/
│   └── path_publisher/
└── launch/
    └── circular_path_publisher.launch.py
```

## 참고사항

- 경로는 반시계방향(CCW)으로 생성됩니다
- 각 포즈의 orientation은 해당 지점에서의 접선 방향을 나타냅니다
- 경로는 닫힌 원(closed loop)을 형성하도록 첫 점이 마지막에 다시 추가됩니다
- 좌표 시스템은 픽셀 단위를 사용하며, turtlesim의 좌표계와 호환됩니다
