''' 마지막 모터를 합해서 하는걸로 계산(orientation 맞출라고)
일단 이게 괜찮은듯? 근데 일부 구간에서만 바닥에 제대로 안닿음'''

import numpy as np
import time
import os
from ikpy.chain import Chain
from ikpy.link import OriginLink, DHLink
from dynamixel_sdk.controllerXC import *
from dynamixel_sdk.controllerAX import *

# ─── DH 파라미터 ──────────────────────────────────────────
D1 = 132.0
A2 = 124.5
A3 = 134.5
A4 = 0.0

# ─── 펜 오프셋 ────────────────────────────────────────────
PEN_Z   = 25.0   # 혼 기준 위로 25mm
PEN_LEN = 37.0   # 펜 길이 48mm (앞방향)

# ─── 박스 및 원 설정 (여기만 수정) ───────────────────────
BOX_DIST_FROM_BASE    = 160  # 원점 → 박스 가까운 밑변까지 거리 (mm)
CIRCLE_RADIUS         =  20.0  # 원 반지름 (mm)
CIRCLE_OFFSET_FORWARD =  80.0  # 박스 밑변 중앙 기준 앞으로 (mm)
CIRCLE_OFFSET_SIDE    =   -50.0  # 박스 밑변 중앙 기준 옆으로 (mm, +우/-좌)

# 원 중심 좌표 자동 계산 (-x가 앞방향)
CIRCLE_CENTER_X = -(BOX_DIST_FROM_BASE + CIRCLE_OFFSET_FORWARD)
CIRCLE_CENTER_Y = CIRCLE_OFFSET_SIDE
CIRCLE_CENTER_Z = 57.0   # 바닥(mm)

NUM_POINTS = 400

# ─── 포트 설정 ────────────────────────────────────────────
DEVICENAME = '/dev/ttyUSB0'
BAUDRATE   = 115200
XM1_ID, AX1_ID, AX2_ID, AX3_ID = 10, 11, 12, 13
THRESHOLD  = 15

# ─── ikpy 체인 (펜 고정 링크 포함) ───────────────────────
chain = Chain(name='robot_arm', links=[
    OriginLink(),
    DHLink(theta=0,          d=D1,    a=0,      alpha=np.pi/2),  # Joint 1 XM430
    DHLink(theta=np.pi/2,  d=0,   a=A2,    alpha=0,
       bounds=(np.radians(-150), np.radians(225-150))),  # Joint2: FK 기준 85°까지
    DHLink(theta=0,          d=0,     a=A3,     alpha=0),          # Joint 3 AX18 엘보
    DHLink(theta=0,          d=0,     a=A4,     alpha=0),          # Joint 4 AX18 리스트
    DHLink(theta=0, d=PEN_Z, a=PEN_LEN, alpha=0),        # 펜 고정 링크
], active_links_mask=[False, True, True, True, True, False])

# 펜이 바닥 수직 방향 (t2=-90, t3=90, t4=-90에서 검증된 값)
TARGET_ORIENTATION = np.array([
    [-1,  0,  0],
    [ 0,  0, -1],
    [ 0, -1,  0]
])

INIT_ANGLES = [0, 0, np.radians(75-90), np.radians(72), np.radians(-58), 0] # 초기각도를 지정,이거랑가까운 각으로 IK해 찾음
# = [0, 0, np.radians(-15), np.radians(72), np.radians(-58), 0]

# ─── 인코더 변환 ──────────────────────────────────────────
def deg_to_xm_enc(deg):
    '''xm초기각 어딘지 확인 후 수정'''
    return int((deg / 360.0) * 4095 + 2048)

def deg_to_ax_enc(deg):
    motor_deg = deg + 150.0
    return int(motor_deg / 300.0 * 1023)


# ─── IK → 인코더 변환 ─────────────────────────────────────
def ik_to_encoders(target_xyz):
    x, y, z = target_xyz

    angles = chain.inverse_kinematics(
        target_position=[x, y, z],
        target_orientation=TARGET_ORIENTATION,
        orientation_mode="all",
        initial_position=INIT_ANGLES
    )

    t1 = np.degrees(angles[1])
    t2 = np.degrees(angles[2])
    t3 = np.degrees(angles[3])
    
    # t4 수식으로 수직 유지 (ikpy 대신)
    t4 = 90.0 - t2 - t3

    xm1_enc = deg_to_xm_enc(t1)
    ax1_enc = deg_to_ax_enc(t2)
    ax2_enc = deg_to_ax_enc(t3)
    ax3_enc = deg_to_ax_enc(t4)

    return xm1_enc, ax1_enc, ax2_enc, ax3_enc, (t1, t2, t3, t4)


# ─── 원 경로 생성 ─────────────────────────────────────────
def generate_circle():
    points = []
    for i in range(NUM_POINTS + 1):
        angle = 2 * np.pi * i / NUM_POINTS
        x = CIRCLE_CENTER_X + CIRCLE_RADIUS * np.cos(angle)
        y = CIRCLE_CENTER_Y + CIRCLE_RADIUS * np.sin(angle)
        z = CIRCLE_CENTER_Z
        points.append((x, y, z))
    return points


# ─── 목표 위치로 이동 및 대기 ──────────────────────────────
def move_and_wait(XM1, AX1, AX2, AX3, xm1_t, ax1_t, ax2_t, ax3_t):
    XM1.move(xm1_t)
    AX1.move(ax1_t)
    AX2.move(ax2_t)
    AX3.move(ax3_t)

    timeout = time.time() + 5.0
    while True:
        xm1_pos = XM1.read_current_position()
        ax1_pos = AX1.read_current_position()
        ax2_pos = AX2.read_current_position()
        ax3_pos = AX3.read_current_position()

        if (abs(xm1_pos - xm1_t) < THRESHOLD and
            abs(ax1_pos - ax1_t) < THRESHOLD and
            abs(ax2_pos - ax2_t) < THRESHOLD and
            abs(ax3_pos - ax3_t) < THRESHOLD):
            break

        if time.time() > timeout:
            print(f"⚠️ 타임아웃 - 현재:({xm1_pos},{ax1_pos},{ax2_pos},{ax3_pos}) 목표:({xm1_t},{ax1_t},{ax2_t},{ax3_t})")
            break
        time.sleep(0.02)


# ─── 메인 ────────────────────────────────────────────────
if __name__ == "__main__":
    

    print("=== 원 설정 ===")
    print(f"박스 시작:  원점에서 {BOX_DIST_FROM_BASE}mm")
    print(f"원 위치:    박스 밑변 중앙 기준 앞 {CIRCLE_OFFSET_FORWARD}mm / 옆 {CIRCLE_OFFSET_SIDE}mm")
    print(f"원 반지름:  {CIRCLE_RADIUS}mm")
    print(f"원 중심 좌표: ({CIRCLE_CENTER_X:.1f}, {CIRCLE_CENTER_Y:.1f}, {CIRCLE_CENTER_Z:.1f})\n")

    portHandler = PortHandler(DEVICENAME)
    portHandler.openPort()
    portHandler.setBaudRate(BAUDRATE)

    XM1 = ControllerXC(portHandler, BAUDRATE, XM1_ID)
    AX1 = ControllerAX(portHandler, BAUDRATE, AX1_ID)
    AX2 = ControllerAX(portHandler, BAUDRATE, AX2_ID)
    AX3 = ControllerAX(portHandler, BAUDRATE, AX3_ID)

    XM1.torque_enable()
    AX1.torque_enable()
    AX2.torque_enable()
    AX3.torque_enable()

    AX1.set_moving_speed(30)
    AX2.set_moving_speed(30)
    AX3.set_moving_speed(30)
    XM1.set_position_p_gain(1000)

    # IK 사전 계산
    print("=== IK 사전 계산 중 ===")
    circle_points = generate_circle()
    encoder_path  = []
    
    

    for i, (x, y, z) in enumerate(circle_points):
        xm1_e, ax1_e, ax2_e, ax3_e, angles = ik_to_encoders((x, y, z))
        encoder_path.append((xm1_e, ax1_e, ax2_e, ax3_e))
        print(f"[{i+1:3d}/{NUM_POINTS+1}] xyz=({x:.1f},{y:.1f},{z:.1f}) "
              f"각도=({angles[0]:.1f},{angles[1]:.1f},{angles[2]:.1f},{angles[3]:.1f}) "
              f"enc=({xm1_e},{ax1_e},{ax2_e},{ax3_e})")

    input("\n준비되면 Enter 입력...")

    try:
        for i, (xm1_e, ax1_e, ax2_e, ax3_e) in enumerate(encoder_path):
            print(f"[{i+1:3d}/{NUM_POINTS+1}] 이동 중...")
            move_and_wait(XM1, AX1, AX2, AX3, xm1_e, ax1_e, ax2_e, ax3_e)

        print("원 그리기 완료")

    except KeyboardInterrupt:
        print("\n중단")
    finally:
        XM1.torque_disable()
        AX1.torque_disable()
        AX2.torque_disable()
        AX3.torque_disable()
        portHandler.closePort()