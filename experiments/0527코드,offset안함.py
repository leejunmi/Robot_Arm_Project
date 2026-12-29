'''0524
y방향 오프셋이 안맞는다
반쪽 그리고나서 두번째 반쪽처음위치로 올 때 펜으로 그려지는 경우 있음
두번째 반쪽 처음위치에서 z 낮아서 그런가 안 넘어감
작을수록 더 찌그러지는듯
'''

# 정확하진 않은데 모터 전원 켜고나서 코드 실행해야함(그리기 시작하기 전에 모터 키니깐)


#### 0525 먼저 할것
# 1. 두번째 반 원 시작할때 z 낮아서 멈추는 것 해결 -> 저때만 좀 높였다가 다시 낮춰야 하나?
# 2. y값 틀어진거 일관되는지 확인 -> x는 일관됨, R 별로 다르게 해야함, y는 멀리있는곳에서 살짝 더 틀어지는 듯

# 확인할것
# orientation제약 + 수식으로 t4 / 제약 없이 수식으로 / 제약 하고 ik로 햇을때 비교(뭐가 나은지, 오프셋 차이 얼마나 나는지) -> 수식으로 하는걸로 결정

#### 0525
# 갑자기 처져서 멈추는 현상이 너무 늘어남... ->z로 해결해야할듯, 보정중
# 그냥 ik 돌리는 걸 선택 -> stream 하니까 뭔가 정확도가 너무 떨어지는 느낌이라

#### 0526 할것
# 원을 등분해서 찌그러지는 구간 수제 보정;; 하기 -> R이 작을때 더 찌그러져서 이거 하나씩 해야할듯
# 혹여나 z 안맞을때 계속 안넘어가는거 예외처리 넣기는 해야할거같음 -> 일단 첫 점에서 + 하는거 좀 더 늘려보기
# 가끔씩 시작 전에 이상한 선 그리는 현상 있음, 
# 

# 일단 바꾼 걸로 하기로 하고,,, z값 그냥 x 별로 줬음



import numpy as np
import time
import os
from ikpy.chain import Chain
from ikpy.link import OriginLink, DHLink
from dynamixel_sdk.controllerXC import *
from dynamixel_sdk.controllerAX import *

# ─── DH 파라미터 ──────────────────────────────────────────
D1 = 127.0 
A2 = 134.5
A3 = 134.5
A4 = 0.0

# ---- 펜 오프셋 --------
PEN_Z   = 34.0
PEN_LEN = 38.0

BOX_DIST_FROM_BASE    = 50 +75 # 베이스 원점~박스 처음 부분(베이스 원점-베이스끝: 75, 베이스끝-박스시작: 72)

# ----- 원 값 ----------
CIRCLE_OFFSET_FORWARD = 70
CIRCLE_OFFSET_SIDE    = 0# 중앙기준 왼쪽이 (-), 오른쪽이 (+)
CIRCLE_RADIUS         = 40
# ----- y축 오프셋 ----------
CIRCLE_OFFSET_SIDE    = CIRCLE_OFFSET_SIDE -2

# ----- x축 오프셋 -----
if CIRCLE_RADIUS == 20:
    forward_offset = 5
else:
    forward_offset = 5.3 # 원래 4였음
CIRCLE_OFFSET_FORWARD = CIRCLE_OFFSET_FORWARD + forward_offset

# ---- 베이스로부터 거리 계산 ---
CIRCLE_CENTER_X = -(BOX_DIST_FROM_BASE + CIRCLE_OFFSET_FORWARD)
CIRCLE_CENTER_Y = CIRCLE_OFFSET_SIDE
CIRCLE_CENTER_Z = 10

NUM_POINTS = 350
##############################################3
# 70, -40, 20  기준 -6정도여야함, x는 맞음, 반지름 좀 작은듯
# 70, -40, 40 기준 z 괜찮음, x +4, y -2 



# R 20 :  x +5, y -2 
# x+5로? 뭔가 높이가 전보다 더 낮게 되는거같음
# R2-1
# XM1 목표:1992 실제:1995 오차:3
# AX1 목표:749 실제:753 오차:4
# AX2 목표:808 실제:806 오차:-2
# AX3 목표:283 실제:283 오차:0
# R2-2
# XM1 목표:1909 실제:1913 오차:4
# AX1 목표:759 실제:762 오차:3
# AX2 목표:777 실제:772 오차:-5
# AX3 목표:304 실제:304 오차:0

# ─── 포트 설정 ────────────────────────────────────────────
DEVICENAME = '/dev/ttyUSB0'
BAUDRATE   = 115200
XM1_ID, AX1_ID, AX2_ID, AX3_ID = 10, 11, 12, 13
THRESHOLD  = 7

# ─── ikpy 체인 ───────────────────────────────────────────
chain = Chain(name='robot_arm', links=[
    OriginLink(),
    DHLink(theta=0,        d=D1,    a=0,      alpha=np.pi/2),
    DHLink(theta=np.pi/2,  d=0,     a=A2,     alpha=0,
           bounds=(np.radians(-150), np.radians(225-150))),
    DHLink(theta=0,        d=0,     a=A3,     alpha=0),
    DHLink(theta=0, d=0, a=PEN_Z, alpha=0,
       bounds=(np.radians(-150), np.radians(150))),
    DHLink(theta=-np.pi/2, d=0, a=-PEN_LEN, alpha=-np.pi/2),
], active_links_mask=[False, True, True, True, True, False])

TARGET_ORIENTATION = np.array([
    [ 0,  0, -1],
    [ 0,  1,  0],
    [ 1,  0,  0]
])

INIT_ANGLES = [0, 0, np.radians(75-90), np.radians(72), np.radians(-58), 0]

# ─── 인코더 변환 ──────────────────────────────────────────
def deg_to_xm_enc(deg):
    '''xm 180도 기준'''
    return int((deg / 360.0) * 4095 + 2048)

def deg_to_ax_enc(deg):
    '''ax 150도 기준'''
    motor_deg = deg + 150.0
    return int(motor_deg / 300.0 * 1023)


# ─── IK -> 인코더 변환 ─────────────────────────────────────
def ik_to_encoders(target_xyz, prev_angles=None):
    x, y, z = target_xyz

    if prev_angles is None:
        init = INIT_ANGLES
    else:
        init = [0, prev_angles[0], prev_angles[1], prev_angles[2], prev_angles[3], 0]

    angles = chain.inverse_kinematics(
        target_position=[x, y, z],
        target_orientation=TARGET_ORIENTATION,
        # target_orientation=None,
        orientation_mode="all",
        initial_position=init
    )

    t1 = np.degrees(angles[1])
    t2 = np.degrees(angles[2])
    t3 = np.degrees(angles[3])
    # t4 = np.degrees(angles[4])
    t4 = 90.0 - t2 - t3 # 큰 차이는 없음

    xm1_enc = deg_to_xm_enc(t1)
    ax1_enc = deg_to_ax_enc(t2)
    ax2_enc = deg_to_ax_enc(t3)
    ax3_enc = deg_to_ax_enc(t4)

    return xm1_enc, ax1_enc, ax2_enc, ax3_enc, (t1, t2, t3, t4), [angles[1], angles[2], angles[3], angles[4]]


def cal_z(x, y):
    ''' x 20까지는 7
    20~ 100까지는 10 ㄱㅊ
     100 ~ 120  12?
     140일때 14 정도  '''
    
    D = abs(x) - BOX_DIST_FROM_BASE
    # print(D)

    if D < 20:
        z= 8
    elif 20 <= D < 30:
        z= 10
    elif 30 <= D < 40:
        z= 11
    elif 40 <= D < 60:
        z= 12
    elif 60 <= D < 100:
        z= 12
    elif 100<= D < 120:
        z= 17
    elif 120<= D < 130:
        z= 19
    else:
        z= 21

    # R = 40에서 보정
    if 50< abs(y) < 60 and D > 60:
        z+= 2
    
    if 60< abs(y) < 70 and D > 100:
        z+= 2
    

    return z


   



# ─── 원 경로 생성 ─────────────────────────────────────────
# def generate_circle():
#     points_1 = []
#     for i in range(NUM_POINTS // 2 + 1):
#         angle = np.pi - np.pi * i / (NUM_POINTS // 2)
#         x = CIRCLE_CENTER_X + CIRCLE_RADIUS * np.cos(angle)
#         y = CIRCLE_CENTER_Y + CIRCLE_RADIUS * np.sin(angle)
#         z = cal_z(x)
#         points_1.append((x, y, z))

#     EXTRA = 10
#     # 반지름 30이상이면 15, 
#     # 반지름 20이면 11? test 해보기

#     points_2 = []
#     for i in range(NUM_POINTS // 2 + 1 + EXTRA):
#         angle = np.pi + np.pi * i / (NUM_POINTS // 2)  #끝점 이상으로 살짝 넘어감
#         x = CIRCLE_CENTER_X + CIRCLE_RADIUS * np.cos(angle)
#         y = CIRCLE_CENTER_Y + CIRCLE_RADIUS * np.sin(angle)
#         z = cal_z(x)
#         points_2.append((x, y, z))

#     return points_1, points_2

# ─── 원 경로 생성 ───────────────────────────────────────── -> offset 각각 더하는 버전
# 순서대로 1~16번
# OFFSETS = np.array([
#     [0.0, 0],  # 1번  180°  왼쪽
#     [1, 3.5],  # 2번  157.5°
#     [0.5, 4],  # 3번  135°
#     [0, 5],  # 4번  112.5°
#     [0, 10],  # 5번  90°   상단
#     [0, 5],  # 6번  67.5°
#     [0.0, 3],  # 7번  45°
#     [3, 0],  # 8번  22.5°
#     [0, 0.0],  # 9번  0°    오른쪽

#     [2, 2.5],  # 10번 -22.5°
#     [1,5],  # 11번 -45°
#     [0, 2.5],  # 12번 -67.5°
#     [2.5, 0.0],  # 13번 -90°  하단
#     [0, 0.0],  # 14번 -112.5°
#     [0.0, 0.0],  # 15번 -135°
#     [0.0, 0.0],  # 16번 -157.5°
# ])

OFFSETS = np.array([
    [0.0, 0],  # 1번  180°  왼쪽
    [1, 3.5],  # 2번  157.5°
    [0.5, 4],  # 3번  135°
    [0, 5],  # 4번  112.5°
    [0, 10],  # 5번  90°   상단
    [0, 5],  # 6번  67.5°
    [0.0, 3],  # 7번  45°
    [3, 0],  # 8번  22.5°
    [0, 0.0],  # 9번  0°    오른쪽

    [2, 2.5],  # 10번 -22.5°
    [1,5],  # 11번 -45°
    [0, 2.5],  # 12번 -67.5°
    [2.5, 0.0],  # 13번 -90°  하단
    [0, 0.0],  # 14번 -112.5°
    [0.0, 0.0],  # 15번 -135°
    [0.0, 0.0],  # 16번 -157.5°
])

# x값만 부호 뒤집기
OFFSETS[:, 0] = -OFFSETS[:, 0]

''' 쿠빅스플라인'''
# from scipy.interpolate import CubicSpline

# # points_1: 0→π 방향으로 정의
# angles_1 = np.linspace(0, np.pi, 9)        # 증가 ✓
# cs_dx_1 = CubicSpline(angles_1, OFFSETS[0:9, 0][::-1])  # 9번→1번 순서로 뒤집기
# cs_dy_1 = CubicSpline(angles_1, OFFSETS[0:9, 1][::-1])

# # points_2: π→2π 방향으로 정의
# angles_2 = np.linspace(np.pi, 2*np.pi, 8)  # 증가 ✓
# cs_dx_2 = CubicSpline(angles_2, OFFSETS[15:7:-1, 0])
# cs_dy_2 = CubicSpline(angles_2, OFFSETS[15:7:-1, 1])


# def generate_circle():
#     points_1 = []
#     for i in range(NUM_POINTS // 2 + 1):
#         angle = np.pi - np.pi * i / (NUM_POINTS // 2)
#         x = CIRCLE_CENTER_X + CIRCLE_RADIUS * np.cos(angle)
#         y = CIRCLE_CENTER_Y + CIRCLE_RADIUS * np.sin(angle)
#         z = cal_z(x,y)
#         dx = float(cs_dx_1(angle))
#         dy = float(cs_dy_1(angle))
#         points_1.append((x + dx, y + dy, z))

#     EXTRA = 10
#     points_2 = []
#     for i in range(NUM_POINTS // 2 + 1 + EXTRA):
#         angle = np.pi + np.pi * i / (NUM_POINTS // 2)
#         x = CIRCLE_CENTER_X + CIRCLE_RADIUS * np.cos(angle)
#         y = CIRCLE_CENTER_Y + CIRCLE_RADIUS * np.sin(angle)
#         z = cal_z(x,y)
#         dx = float(cs_dx_2(angle))
#         dy = float(cs_dy_2(angle))
#         points_2.append((x + dx, y + dy, z))

#     return points_1, points_2



'''기존'''

def generate_circle():
    points_1 = []
    for i in range(NUM_POINTS // 2 + 1):
        angle = np.pi - np.pi * i / (NUM_POINTS // 2)
        x = CIRCLE_CENTER_X + CIRCLE_RADIUS * np.cos(angle)
        y = CIRCLE_CENTER_Y + CIRCLE_RADIUS * np.sin(angle)
        z = cal_z(x,y)
        idx = int(i / (NUM_POINTS // 2) * 8) + 1  # 1~9
        # dx, dy = OFFSETS[idx - 1] 
        dx, dy = 0,0
        points_1.append((x + dx, y + dy, z))

    EXTRA = 13
    points_2 = []
    for i in range(NUM_POINTS // 2 + 1 +EXTRA ):
        angle = np.pi + np.pi * i / (NUM_POINTS // 2)
        x = CIRCLE_CENTER_X + CIRCLE_RADIUS * np.cos(angle)
        y = CIRCLE_CENTER_Y + CIRCLE_RADIUS * np.sin(angle)
        z = cal_z(x,y)
        idx = 16 - int(i / (NUM_POINTS // 2) * 8)  # 16→9
        idx = max(idx, 9)
        # dx, dy = OFFSETS[idx - 1]
        dx, dy = 0,0
        points_2.append((x + dx, y + dy, z))

    return points_1, points_2

def move_xy_at_height(XM1, AX1, AX2, AX3, x, y, z_high):
    SPEED = 10
    AX1.set_moving_speed(SPEED)
    AX2.set_moving_speed(SPEED)
    AX3.set_moving_speed(SPEED)
    xm1_e, ax1_e, ax2_e, ax3_e, _, _ = ik_to_encoders((x, y, z_high))
    move_and_wait(XM1, AX1, AX2, AX3, xm1_e, ax1_e, ax2_e, ax3_e)

def move_z_down(XM1, AX1, AX2, AX3, x, y, z):
    SPEED = 5
    AX1.set_moving_speed(SPEED)
    AX2.set_moving_speed(SPEED)
    AX3.set_moving_speed(SPEED)

    xm1_s = XM1.read_current_position()
    ax1_s = AX1.read_current_position()
    ax2_s = AX2.read_current_position()
    ax3_s = AX3.read_current_position()

    xm1_e, ax1_e, ax2_e, ax3_e, _, _ = ik_to_encoders((x, y, z))

    steps = 15
    for i in range(steps + 1):
        print('step중임')
        t = i / steps
        xm1_t = int(xm1_s + t * (xm1_e - xm1_s))
        ax1_t = int(ax1_s + t * (ax1_e - ax1_s))
        ax2_t = int(ax2_s + t * (ax2_e - ax2_s))
        ax3_t = int(ax3_s + t * (ax3_e - ax3_s))
        move_and_wait(XM1, AX1, AX2, AX3, xm1_t, ax1_t, ax2_t, ax3_t)
    print('step 끝')

    AX1.set_moving_speed(5)
    AX2.set_moving_speed(5)
    AX3.set_moving_speed(5)
    print('속도 끝')

# def move_z_down(XM1, AX1, AX2, AX3, x, y, z_target, z_start_offset=60):
#     AX1.set_moving_speed(5)
#     AX2.set_moving_speed(5)
#     AX3.set_moving_speed(5)

#     z_start = z_target + z_start_offset  # 시작 z (공중)
#     steps = 20
#     prev_angles = None

#     for i in range(steps + 1):
#         t = i / steps
#         z_t = z_start + t * (z_target - z_start)  # z만 선형 보간
#         # x, y 고정, z만 바꿔서 IK 계산
#         xm1_e, ax1_e, ax2_e, ax3_e, _, prev_angles = ik_to_encoders(
#             (x, y, z_t), prev_angles
#         )
#         move_and_wait(XM1, AX1, AX2, AX3, xm1_e, ax1_e, ax2_e, ax3_e)

def move_z_up(XM1, AX1, AX2, AX3, x, y, z):
    AX1.set_moving_speed(10)
    AX2.set_moving_speed(10)
    AX3.set_moving_speed(10)

    xm1_s = XM1.read_current_position()
    ax1_s = AX1.read_current_position()
    ax2_s = AX2.read_current_position()
    ax3_s = AX3.read_current_position()

    xm1_e, ax1_e, ax2_e, ax3_e, _, _ = ik_to_encoders((x, y, z + 60))

    steps = 10
    for i in range(steps + 1):
        t = i / steps
        xm1_t = int(xm1_s + t * (xm1_e - xm1_s))
        ax1_t = int(ax1_s + t * (ax1_e - ax1_s))
        ax2_t = int(ax2_s + t * (ax2_e - ax2_s))
        ax3_t = int(ax3_s + t * (ax3_e - ax3_s))
        move_and_wait(XM1, AX1, AX2, AX3, xm1_t, ax1_t, ax2_t, ax3_t)
        


    AX1.set_moving_speed(10)
    AX2.set_moving_speed(10)
    AX3.set_moving_speed(10)

# ─── 목표 위치로 이동 및 대기 ──────────────────────────────
def move_and_wait(XM1, AX1, AX2, AX3, xm1_t, ax1_t, ax2_t, ax3_t):
    XM1.move(xm1_t)
    AX1.move(ax1_t)
    AX2.move(ax2_t)
    AX3.move(ax3_t)

    timeout = time.time() + 8.0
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
            print(f"타임아웃 - 현재:({xm1_pos},{ax1_pos},{ax2_pos},{ax3_pos}) 목표:({xm1_t},{ax1_t},{ax2_t},{ax3_t})")
            break
        time.sleep(0.02)

def move_init():
    XM1.move(0)
    AX1.move(0)
    AX2.move(0)
    AX3.move(0)

    timeout = time.time() + 8.0
    while True:
        xm1_pos = XM1.read_current_position()
        ax1_pos = AX1.read_current_position()
        ax2_pos = AX2.read_current_position()
        ax3_pos = AX3.read_current_position()

        if (abs(xm1_pos - 0) < THRESHOLD and
            abs(ax1_pos - 0) < THRESHOLD and
            abs(ax2_pos - 0) < THRESHOLD and
            abs(ax3_pos - 0) < THRESHOLD):
            break

        if time.time() > timeout:
            print(f"타임아웃 -)")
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

    def enable_torque_with_retry(controller, port, motor_id, addr_torque, max_retry=3):
        for i in range(max_retry):
            controller.torque_enable()
            time.sleep(0.05)
            val, _, _ = controller.packetHandler.read1ByteTxRx(port, motor_id, addr_torque)
            if val == 1:
                print(f"ID {motor_id} 토크 ON 성공")
                return True
        print(f"ID {motor_id} 토크 ON 실패")
        return False

    enable_torque_with_retry(XM1, portHandler, XM1_ID, 64)
    enable_torque_with_retry(AX1, portHandler, AX1_ID, 24)
    enable_torque_with_retry(AX2, portHandler, AX2_ID, 24)
    enable_torque_with_retry(AX3, portHandler, AX3_ID, 24)

    AX1.set_moving_speed(10)
    AX2.set_moving_speed(10)
    AX3.set_moving_speed(10)
    XM1.set_position_p_gain(800) # 조정하기 -> 근데 더낮추면 XM에서 타임아웃

    # IK 사전 계산
    print("=== IK 사전 계산 중 ===")
    points_1, points_2 = generate_circle()
    encoder_path_1 = []
    encoder_path_2 = []

    prev_angles = None
    i = 0
    for x, y, z in points_1:
        # if i<50: # 원래 20정도
        #     z = z+2 # 8
        #     i+=1
        xm1_e, ax1_e, ax2_e, ax3_e, angles, prev_angles = ik_to_encoders((x, y, z), prev_angles)
        encoder_path_1.append((xm1_e, ax1_e, ax2_e, ax3_e))

    j = 0
    prev_angles = None
    for x, y, z in points_2: 
        # if j<80: #  두번째 원 시작할때가 더 정체가 심함, 왠진 모르겠음 # 원래 65정도
        #     z = z +2# +12 # 이떄 훨씬 정체기가 심함
        #     j+=1
        xm1_e, ax1_e, ax2_e, ax3_e, angles, prev_angles = ik_to_encoders((x, y, z), prev_angles)
        encoder_path_2.append((xm1_e, ax1_e, ax2_e, ax3_e))


    input("\n Enter 입력하면 그리기 시작")

    try:
        x0, y0, _ = points_1[0]
        z0 = cal_z(x0, y0)

        # 1. 시작점 xy로 이동 (z+60)
        move_xy_at_height(XM1, AX1, AX2, AX3, x0, y0, z0 + 20)
        time.sleep(0.5)
        # 2. z축으로만 내려가기
        print("내려감")
        # move_z_down(XM1, AX1, AX2, AX3, x0, y0, z0)
        print("down끝남")
        # time.sleep(2.0)

        circle_speed = 8
        AX1.set_moving_speed(circle_speed)
        AX2.set_moving_speed(circle_speed)
        AX3.set_moving_speed(circle_speed)
        print('속도 조절 끝남')
        # time.sleep(2.0)

        # 3. 첫 번째 반원
        for i, (xm1_e, ax1_e, ax2_e, ax3_e) in enumerate(encoder_path_1):
            print(f"[반원1 {i+1:3d}/{len(encoder_path_1)}] 이동 중...")
            move_and_wait(XM1, AX1, AX2, AX3, xm1_e, ax1_e, ax2_e, ax3_e)
            if i == NUM_POINTS // 4 or i == NUM_POINTS // 3 or i == NUM_POINTS // 2: 
                xm1_actual = XM1.read_current_position()
                ax1_actual = AX1.read_current_position()
                ax2_actual = AX2.read_current_position()
                ax3_actual = AX3.read_current_position()
                print(f"=== 상단 점 오차 ===")
                print(f"XM1 목표:{xm1_e} 실제:{xm1_actual} 오차:{xm1_actual - xm1_e}")
                print(f"AX1 목표:{ax1_e} 실제:{ax1_actual} 오차:{ax1_actual - ax1_e}")
                print(f"AX2 목표:{ax2_e} 실제:{ax2_actual} 오차:{ax2_actual - ax2_e}")
                print(f"AX3 목표:{ax3_e} 실제:{ax3_actual} 오차:{ax3_actual - ax3_e}")

            if i == NUM_POINTS // 4 or i == NUM_POINTS // 3 or i == NUM_POINTS // 2:
                # 실제 엔코더 읽기
                xm1_actual = XM1.read_current_position()
                ax1_actual = AX1.read_current_position()
                ax2_actual = AX2.read_current_position()
                ax3_actual = AX3.read_current_position()

                # 실제 엔코더 → 각도 변환
                t1 = (xm1_actual - 2048) / 4095 * 360.0
                t2 = ax1_actual / 1023 * 300.0 - 150.0
                t3 = ax2_actual / 1023 * 300.0 - 150.0
                t4 = ax3_actual / 1023 * 300.0 - 150.0

                # FK
                fk = chain.forward_kinematics([0, np.radians(t1), np.radians(t2),
                                                np.radians(t3), np.radians(t4), 0])
                print(f"목표:  ({x:.2f}, {y:.2f}, {z:.2f})")
                print(f"실제FK: ({fk[0,3]:.2f}, {fk[1,3]:.2f}, {fk[2,3]:.2f})")
# === 상단 점 오차 === 2
# XM1 목표:1909 실제:1911 오차:2
# AX1 목표:759 실제:763 오차:4
# AX2 목표:777 실제:776 오차:-1
# AX3 목표:304 실제:305 오차:1
# 목표:  (-203.72, 33.32, 11.60)
# 실제FK: (-222.95, 47.57, 8.69)
# === 상단 점 오차 ===3
# XM1 목표:1911 실제:1912 오차:1
# AX1 목표:752 실제:757 오차:5
# AX2 목표:798 실제:796 오차:-2
# AX3 목표:290 실제:290 오차:0
# 목표:  (-203.72, 33.32, 11.60)
# 실제FK: (-212.36, 45.31, 7.64)
#                 === 상단 점 오차 ===4
# XM1 목표:1958 실제:1955 오차:-3
# AX1 목표:745 실제:749 오차:4
# AX2 목표:823 실제:822 오차:-1
# AX3 목표:272 실제:272 오차:0
# 목표:  (-203.72, 33.32, 11.60)
# 실제FK: (-203.00, 29.16, 8.96)

        time.sleep(0.5)
        # 3. 첫 번째 반원 (streaming)
        # DT = 0.1  # 제어 주기 (초) 
        # for i, (xm1_e, ax1_e, ax2_e, ax3_e) in enumerate(encoder_path_1):
        #     print(f"[반원1 {i+1:3d}/{len(encoder_path_1)}] 이동 중...")
        #     XM1.move(xm1_e)
        #     AX1.move(ax1_e)
        #     AX2.move(ax2_e)
        #     AX3.move(ax3_e)
        #     time.sleep(DT)

        # time.sleep(0.5)

        # # 4. z축으로만 올라가기
        cur_x, cur_y, _ = points_1[-1]
        cur_z = cal_z(cur_x, cur_y)
        move_z_up(XM1, AX1, AX2, AX3, cur_x, cur_y, cur_z+3)

        # 5. 다음 시작점 xy로 이동 (z+60)
        next_x, next_y, _ = points_2[0]
        next_z = cal_z(next_x,next_y)
        move_xy_at_height(XM1, AX1, AX2, AX3, next_x, next_y, next_z + 110) # 이거 낮게 하면 움직일때 그림, 낮추지 말기 
        move_xy_at_height(XM1, AX1, AX2, AX3, next_x, next_y, next_z + 20)
        # 6. z축으로만 내려가기
        time.sleep(1.0)
        print('내려감')
        # move_z_down(XM1, AX1, AX2, AX3, next_x, next_y, next_z)  # 이거 걍 삭제해봄

        circle_speed = 8
        AX1.set_moving_speed(circle_speed)
        AX2.set_moving_speed(circle_speed)
        AX3.set_moving_speed(circle_speed)

        # 7. 두 번째 반원
        for i, (xm1_e, ax1_e, ax2_e, ax3_e) in enumerate(encoder_path_2):
            print(f"[반원2 {i+1:3d}/{len(encoder_path_2)}] 이동 중...")
            move_and_wait(XM1, AX1, AX2, AX3, xm1_e, ax1_e, ax2_e, ax3_e)
        # # 7. 두 번째 반원 (streaming)
        # for i, (xm1_e, ax1_e, ax2_e, ax3_e) in enumerate(encoder_path_2):
        #     print(f"[반원2 {i+1:3d}/{len(encoder_path_2)}] 이동 중...")
        #     XM1.move(xm1_e)
        #     AX1.move(ax1_e)
        #     AX2.move(ax2_e)
        #     AX3.move(ax3_e)
        #     time.sleep(DT)

        # 8. z축으로만 올라가기
        last_x, last_y, _ = points_2[-1]
        last_z = cal_z(last_x, last_y)
        move_z_up(XM1, AX1, AX2, AX3, last_x, last_y, last_z)

        print("원 그리기 완료")

        # move_init()
        # final_speed = 15
        # AX1.set_moving_speed(final_speed)
        # AX2.set_moving_speed(final_speed)
        # AX3.set_moving_speed(final_speed)
        time.sleep(20)

    except KeyboardInterrupt:
        print("\n중단")
    finally:
        XM1.torque_disable()
        AX1.torque_disable()
        AX2.torque_disable()
        AX3.torque_disable()
        portHandler.closePort()