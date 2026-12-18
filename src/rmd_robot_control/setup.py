from setuptools import setup
import os
from glob import glob

package_name = 'rmd_robot_control'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    # ui_bridge 가 __file__ 옆에서 찾는다. 빠지면 UI 가 500 을 낸다
    package_data={package_name: ['ui_page.html', 'ui_page_v2.html']},
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='user',
    maintainer_email='user@todo.todo',
    description='ROS2 control package for 7-motor robot with RMD-X4 actuators',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'position_control_node = rmd_robot_control.position_control_node:main',
            'lateral_node = rmd_robot_control.lateral_node:main',
            'remote_teleop_node = rmd_robot_control.remote_teleop_node:main',
            'homing_node = rmd_robot_control.homing_node:main',
            # 보조 — Z 가 엔코더 데이터 오류(0x4000)에 빠지면 0x76 리셋으로
            # 자동 복구한다. 리셋은 멀티턴을 날리므로 단회전으로 '축이 안
            # 움직였다' 를 검증한 뒤 원점 보정량을 발행한다.
            'z_watchdog = rmd_robot_control.z_watchdog:main',
            # L3 — 상부 스테이지를 mm 목표로 보낸다 (검출점 이동용)
            'stage_node = rmd_robot_control.stage_node:main',
            # L4 — 결속 지점 하나를 자세 선택 → 회전 → 이동으로 묶는다.
            # axis_config(단일 소스)를 읽어야 해서 이 패키지에 둔다. 축·CAN 은
            # 건드리지 않고 /stage/* 로만 명령하므로 계층은 지켜진다.
            'tying_sequence = rmd_robot_control.tying_sequence:main',
            # L5 — 자율 주행 고리. 정차지 **사이**만 책임진다 (정차지 안의
            # 결속은 tying_orchestrator_node). 기본값이 드라이런이라
            # 그냥 띄우는 것만으로는 장비가 움직이지 않는다.
            'drive_autonomy_node = rmd_robot_control.drive_autonomy_node:main',
            # L5 — 검출된 교차점 전부를 순회한다. 캘리브레이션 모델로
            # 카메라 좌표를 자세별 스테이지 좌표로 바꾸고, 도달 가능한
            # 것만 골라 자세로 묶어 한 점씩 tying_sequence 에 넘긴다.
            'tying_planner = rmd_robot_control.tying_planner:main',
            # L3 — 주행부를 거리로 움직인다 (/drive/step mm). 바퀴 각도를
            # 보며 /cmd_vel 을 끊는다. axis_config(단일 소스)를 읽어야 해서
            # 이 패키지에 둔다.
            'drive_node = rmd_robot_control.drive_node:main',
            # L4 — 웨이포인트 미션을 순서대로 실행한다. 시연은 자율이 아니라
            # 미리 정한 순서로 간다 ('tie' / 'drive <mm>' / 'lateral <회전>').
            'navigator = rmd_robot_control.navigator:main',
            # L6 — 미션 한 판을 분석 가능한 형태로 남긴다 (구독만 한다)
            'mission_recorder = rmd_robot_control.mission_recorder:main',
            # UI — 노트북 브라우저에서 호밍·미션·정지. 공유기를 거치면
            # DDS 멀티캐스트 탐색이 막히는 일이 흔해서 HTTP(유니캐스트)로
            # 중계한다. 노트북에 ROS 2 를 깔 필요도 없다.
            'ui_bridge = rmd_robot_control.ui_bridge:main',
            # L5 — Marvelmind 실내측위 브릿지. 비컨의 `flags` 비트0(좌표
            # 불가)을 거부하고 — 그때 좌표가 (0,0,0) 으로 들어오므로 그냥
            # 쓰면 '맵 원점으로 순간이동' 이 된다 — 끊김을 감시해 작업
            # 좌표(mm)로 바꿔 넘긴다. 포즈 보정은 하지 않는다.
            'marvelmind_bridge = rmd_robot_control.marvelmind_bridge:main',
            # L5 — UWB(DWM1001) 측위 브릿지. 무버 시리얼 셸(apg·la)을 읽어
            # /uwb/state·/uwb/pose 로 낸다. Marvelmind 의 대체 수단 (2026-12-18).
            'uwb_bridge = rmd_robot_control.uwb_bridge:main',
        ],
    },
)
