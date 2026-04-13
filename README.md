# SmartCast Factory Gazebo Simulation

스마트 주조공장 Gazebo 시뮬레이션 — ROS2 Jazzy

## 구성
- **3x PinkyPro AMR** (diff-drive, 자율주행)
- **2x MyCobot280** (6-DOF 협동로봇팔: Manufacturing + Stacking)
- **FMS** (Fleet Management System, 8단계 주조공정 자동 실행)
- **데모 트랙**: 2m × 1m

## 실행

```bash
# 터미널 1: Gazebo 서버 + 모델 스폰
cd ~/ros2_sim
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 launch smartcast_gazebo factory_sim.launch.py

# 터미널 2: FMS + 시나리오 (All models spawned! 후)
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 launch smartcast_fms fms.launch.py

# 터미널 3: RViz 시각화
source /opt/ros/jazzy/setup.bash && source install/setup.bash
rviz2 -d install/smartcast_description/share/smartcast_description/rviz/factory_view.rviz
```

## 8단계 주조공정 시나리오

| Stage | 공정 | AMR | Cobot |
|-------|------|-----|-------|
| 1 | 용해 | AMR3 | - |
| 2 | 주형 | AMR3 | - |
| 3 | 주탕 | AMR1 | MFG (주탕동작) |
| 4 | 냉각 | AMR1 | - |
| 5 | 탈형 | AMR2 | STK (탈형동작) |
| 6 | 검사 | AMR3 | - |
| 7 | 분류 | AMR1 | - |
| 8 | 적재 | AMR2 | - |

## 패키지

| 패키지 | 설명 |
|--------|------|
| `smartcast_description` | URDF 모델 (AMR, Cobot, 공장장비) |
| `smartcast_gazebo` | Gazebo 월드, 런치 파일 |
| `smartcast_navigation` | Nav2 설정, 맵, waypoints |
| `smartcast_fms` | FMS 노드 (시나리오, 스폰, odom_to_tf) |
| `smartcast_bringup` | 통합 런치 |

## 환경 요구사항
- ROS2 Jazzy (Ubuntu 24.04)
- `ros-jazzy-ros-gz`, `ros-jazzy-xacro`, `ros-jazzy-navigation2`
- Intel iGPU: headless 모드 + RViz 시각화 (Gazebo GUI 미지원)
