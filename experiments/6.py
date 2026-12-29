'''진짜 제대로 DH 해놓고 끝점도 orientation 기준으로 정의함
근데 x방향 오프셋이 좀 안 맞는 경향 있음 ㅜㅜ'''

''' 반쪽 그리고나서 두번째 반쪽처음위치로 올 때 펜으로 그려지는 경우 있음'''
# 해결해야할것 

# 정확하진 않은데 모터 전원 켜고나서 코드 실행해야함(그리기 시작하기 전에 모터 키니깐)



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

# ─── 펜 오프셋 ────────────────────────────────────────────
PEN_Z   = 34.0   # 혼 기준 위로 
PEN_LEN = 38.0  # 펜 길이(앞방향) 


# ─── 박스 및 원 설정 (여기만 수정) ───────────────────────
BOX_DIST_FROM_BASE    = 60 +75 # 원점 → 박스 가까운 밑변까지 거리 (mm)
CIRCLE_RADIUS         = 40 # 원 반지름 (mm)
CIRCLE_OFFSET_FORWARD =  80 # 박스 밑변 중앙 기준 앞으로 (mm)
CIRCLE_OFFSET_SIDE    = 20  # 박스 밑변 중앙 기준 옆으로 (mm, +우/-좌)



# 원 중심 좌표 자동 계산 (-x가 앞방향)
CIRCLE_CENTER_X = -(BOX_DIST_FROM_BASE + CIRCLE_OFFSET_FORWARD)
CIRCLE_CENTER_Y = CIRCLE_OFFSET_SIDE


CIRCLE_CENTER_Z = 10   # 바닥(mm)
# 뒤에 쯤엔 10, 앞쪽은 더 크게(13?)

# 

NUM_POINTS = 300

# ─── 포트 설정 ────────────────────────────────────────────
DEVICENAME = '/dev/ttyUSB1'
BAUDRATE   = 115200
XM1_ID, AX1_ID, AX2_ID, AX3_ID = 10, 11, 12, 13
THRESHOLD  = 6

# ─── ikpy 체인 (펜 고정 링크 포함) ───────────────────────
chain = Chain(name='robot_arm', links=[
    OriginLink(),
    DHLink(theta=0,        d=D1,    a=0,      alpha=np.pi/2),
    DHLink(theta=np.pi/2,  d=0,     a=A2,     alpha=0,
           bounds=(np.radians(-150), np.radians(225-150))),
    DHLink(theta=0,        d=0,     a=A3,     alpha=0),
    DHLink(theta=0, d=0, a=PEN_Z, alpha=0,
       bounds=(np.radians(-150), np.radians(150))),  # Joint4
    DHLink(theta=-np.pi/2,        d=0, a=-PEN_LEN, alpha=-np.pi/2),

], active_links_mask=[False, True, True, True, True, False])

TARGET_ORIENTATION = np.array([
    [ 0,  0, -1],
    [ 0,  1,  0],
    [ 1,  0,  0]
])

INIT_ANGLES = [0, 0, np.radians(75-90), np.radians(72), np.radians(-58), 0] # 초기각도를 지정,이거랑가까운 각으로 IK해 찾음
# = [0, 0, np.radians(-15), np.radians(72), np.radians(-58), 0]

# def cal_z(CIRCLE_CENTER_Z,CIRCLE_OFFSET_FORWARD):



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
    # t4 = 90.0 - t2 - t3

    # 다 ikpy로
    t4 = np.degrees(angles[4])

    xm1_enc = deg_to_xm_enc(t1)
    ax1_enc = deg_to_ax_enc(t2)
    ax2_enc = deg_to_ax_enc(t3)
    ax3_enc = deg_to_ax_enc(t4)

    return xm1_enc, ax1_enc, ax2_enc, ax3_enc, (t1, t2, t3, t4)


def cal_z(x):
        """x 절댓값이 클수록 z가 작아짐"""
        x1, y1 = 90, 12   # x 절댓값 90일 때 z=10
        x2, y2 = 40, 14   # x 절댓값 40일 때 z=13
        slope = (y2 - y1) / (x2 - x1)
        return y1 + slope * (abs(x) - x1)

# ─── 원 경로 생성 ─────────────────────────────────────────
def generate_circle():
    # def cal_z(x):
    #     """x 절댓값이 클수록 z가 작아짐"""
    #     x1, y1 = 90, 10   # x 절댓값 90일 때 z=10
    #     x2, y2 = 40, 13   # x 절댓값 40일 때 z=13
    #     slope = (y2 - y1) / (x2 - x1)
    #     return y1 + slope * (abs(x) - x1)
    
    # 오른쪽 반원: 180° → 0° (y>0, 위쪽)
    points_1 = []
    for i in range(NUM_POINTS // 2 + 1):
        angle = np.pi - np.pi * i / (NUM_POINTS // 2)
        x = CIRCLE_CENTER_X + CIRCLE_RADIUS * np.cos(angle)
        y = CIRCLE_CENTER_Y + CIRCLE_RADIUS * np.sin(angle)
        z = cal_z(x)
        points_1.append((x, y, z))

    # 왼쪽 반원: 180° → 360° (y<0, 아래쪽)
    points_2 = []
    for i in range(NUM_POINTS // 2 + 1):
        angle = np.pi + np.pi * i / (NUM_POINTS // 2)
        x = CIRCLE_CENTER_X + CIRCLE_RADIUS * np.cos(angle)
        y = CIRCLE_CENTER_Y + CIRCLE_RADIUS * np.sin(angle)
        z = cal_z(x)
        points_2.append((x, y, z))

    return points_1, points_2

def lift_and_move(XM1, AX1, AX2, AX3, cur_x, cur_y, next_x, next_y, z):
    # 현재 위치에서 천천히 z+50으로 올라가기
    AX1.set_moving_speed(10)
    AX2.set_moving_speed(10)
    AX3.set_moving_speed(10)
    xm1_e, ax1_e, ax2_e, ax3_e, _ = ik_to_encoders((cur_x, cur_y, z + 30))
    move_and_wait(XM1, AX1, AX2, AX3, xm1_e, ax1_e, ax2_e, ax3_e)

    # 다음 시작점 xy로 이동
    AX1.set_moving_speed(20)
    AX2.set_moving_speed(20)
    AX3.set_moving_speed(20)
    xm1_e, ax1_e, ax2_e, ax3_e, _ = ik_to_encoders((next_x, next_y, z + 30))
    move_and_wait(XM1, AX1, AX2, AX3, xm1_e, ax1_e, ax2_e, ax3_e)

    # 단계적으로 천천히 내려오기
    AX1.set_moving_speed(5)
    AX2.set_moving_speed(5)
    AX3.set_moving_speed(5)
    steps = [25, 20, 10, 8, 5, 3, 1]
    for dz in steps:
        xm1_e, ax1_e, ax2_e, ax3_e, _ = ik_to_encoders((next_x, next_y, z + dz))
        move_and_wait(XM1, AX1, AX2, AX3, xm1_e, ax1_e, ax2_e, ax3_e)

    # 속도 원래대로
    AX1.set_moving_speed(30)
    AX2.set_moving_speed(30)
    AX3.set_moving_speed(30)

def lift_up(XM1, AX1, AX2, AX3, x, y, z):
    """현재 위치에서 z+30으로 올라가기만"""
    AX1.set_moving_speed(10)
    AX2.set_moving_speed(10)
    AX3.set_moving_speed(10)
    xm1_e, ax1_e, ax2_e, ax3_e, _ = ik_to_encoders((x, y, z + 30))
    move_and_wait(XM1, AX1, AX2, AX3, xm1_e, ax1_e, ax2_e, ax3_e)
    AX1.set_moving_speed(20)
    AX2.set_moving_speed(20)
    AX3.set_moving_speed(20)


# # ─── 원 경로 생성 (x축 기준 반원 두 개) ──────────────────
# def generate_circle():
#     points_1 = []  # 오른쪽 반원 (위→오른쪽→아래, 90°→0°→-90° 또는 90°→180°)
#     points_2 = []  # 왼쪽 반원  (위→왼쪽→아래)

#     # 오른쪽 반원: 90° → -90° (y+ 방향)
#     for i in range(NUM_POINTS // 2 + 1):
#         angle = np.pi/2 - np.pi * i / (NUM_POINTS // 2)
#         x = CIRCLE_CENTER_X + CIRCLE_RADIUS * np.cos(angle)
#         y = CIRCLE_CENTER_Y + CIRCLE_RADIUS * np.sin(angle)
#         points_1.append((x, y, CIRCLE_CENTER_Z))

#     # 왼쪽 반원: 90° → 270° (y- 방향)
#     for i in range(NUM_POINTS // 2 + 1):
#         angle = np.pi/2 + np.pi * i / (NUM_POINTS // 2)
#         x = CIRCLE_CENTER_X + CIRCLE_RADIUS * np.cos(angle)
#         y = CIRCLE_CENTER_Y + CIRCLE_RADIUS * np.sin(angle)
#         points_2.append((x, y, CIRCLE_CENTER_Z))

#     return points_1, points_2



# def approach_point(XM1, AX1, AX2, AX3, x, y, z):
#     """z+50 위로 갔다가 천천히 내려오기"""
#     # z+50 위치로 이동
#     xm1_e, ax1_e, ax2_e, ax3_e, _ = ik_to_encoders((x, y, z + 50))
#     AX1.set_moving_speed(15)
#     AX2.set_moving_speed(15)
#     AX3.set_moving_speed(15)
#     move_and_wait(XM1, AX1, AX2, AX3, xm1_e, ax1_e, ax2_e, ax3_e)

#     # 천천히 바닥으로 내려오기
#     xm1_e, ax1_e, ax2_e, ax3_e, _ = ik_to_encoders((x, y, z))
#     AX1.set_moving_speed(10)
#     AX2.set_moving_speed(10)
#     AX3.set_moving_speed(10)
#     move_and_wait(XM1, AX1, AX2, AX3, xm1_e, ax1_e, ax2_e, ax3_e)

#     # 속도 원래대로
#     AX1.set_moving_speed(30)
#     AX2.set_moving_speed(30)
#     AX3.set_moving_speed(30)

def move_xy_at_height(XM1, AX1, AX2, AX3, x, y, z_high):
    """xy 이동 (z+30 높이 유지)"""
    AX1.set_moving_speed(10)
    AX2.set_moving_speed(10)
    AX3.set_moving_speed(10)
    xm1_e, ax1_e, ax2_e, ax3_e, _ = ik_to_encoders((x, y, z_high))
    move_and_wait(XM1, AX1, AX2, AX3, xm1_e, ax1_e, ax2_e, ax3_e)

def move_z_down(XM1, AX1, AX2, AX3, x, y, z):
    AX1.set_moving_speed(5)
    AX2.set_moving_speed(5)
    AX3.set_moving_speed(5)

    # 현재 위치 읽기
    xm1_s = XM1.read_current_position()
    ax1_s = AX1.read_current_position()
    ax2_s = AX2.read_current_position()
    ax3_s = AX3.read_current_position()

    # 목표 (z) 인코더값 계산
    xm1_e, ax1_e, ax2_e, ax3_e, _ = ik_to_encoders((x, y, z))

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


def move_z_up(XM1, AX1, AX2, AX3, x, y, z):
    AX1.set_moving_speed(10)
    AX2.set_moving_speed(10)
    AX3.set_moving_speed(10)

    # 현재 위치 읽기 (IK 재계산 X)
    xm1_s = XM1.read_current_position()
    ax1_s = AX1.read_current_position()
    ax2_s = AX2.read_current_position()
    ax3_s = AX3.read_current_position()

    # 목표 (z+60) 인코더값 계산
    xm1_e, ax1_e, ax2_e, ax3_e, _ = ik_to_encoders((x, y, z + 60))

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

    timeout = time.time() + 15.0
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



    # 교체
    def enable_torque_with_retry(controller, port, motor_id, addr_torque, max_retry=3):
        for i in range(max_retry):
            controller.torque_enable()
            time.sleep(0.05)
            val, _, _ = controller.packetHandler.read1ByteTxRx(port, motor_id, addr_torque)
            if val == 1:
                print(f"ID {motor_id} 토크 ON 성공")
                return True
            # print(f"ID {motor_id} 토크 ON 재시도 {i+1}")
        print(f"ID {motor_id} 토크 ON 실패")
        return False

    enable_torque_with_retry(XM1, portHandler, XM1_ID, 64)   # XM430 토크 주소 64
    enable_torque_with_retry(AX1, portHandler, AX1_ID, 24)   # AX18 토크 주소 24
    enable_torque_with_retry(AX2, portHandler, AX2_ID, 24)
    enable_torque_with_retry(AX3, portHandler, AX3_ID, 24)


    # 토크 확인

    AX1.set_moving_speed(10)
    AX2.set_moving_speed(10)
    AX3.set_moving_speed(10)
    XM1.set_position_p_gain(1000)

    # IK 사전 계산
    print("=== IK 사전 계산 중 ===")



    points_1, points_2 = generate_circle()
    
    
    
    encoder_path_1 = []
    encoder_path_2 = []
  
    
    # for i, (x, y, z) in enumerate(list(points_1)[:5]):
    #     xm1_e, ax1_e, ax2_e, ax3_e, angles = ik_to_encoders((x, y, z))
    #     print(f"[{i+1}] 각도: t1={angles[0]:.1f} t2={angles[1]:.1f} t3={angles[2]:.1f} t4={angles[3]:.1f}")
    #     print(f"[{i+1}] 인코더: xm1={xm1_e} ax1={ax1_e} ax2={ax2_e} ax3={ax3_e}")

    for x, y, z in points_1:
        xm1_e, ax1_e, ax2_e, ax3_e, angles = ik_to_encoders((x, y, z))
        encoder_path_1.append((xm1_e, ax1_e, ax2_e, ax3_e))

    for x, y, z in points_2:
        xm1_e, ax1_e, ax2_e, ax3_e, angles = ik_to_encoders((x, y, z))
        encoder_path_2.append((xm1_e, ax1_e, ax2_e, ax3_e))

    print("반원1 끝 인코더:", encoder_path_1[-1])
    print("반원2 시작 인코더:", encoder_path_2[0])

    
    input("\n Enter 입력하면 그리기 시작")

    # try:
    #     # 시작점 xy로 이동 (z+30 높이에서)
    #     x0, y0, _ = points_1[0]
    #     z0 = cal_z(x0)
    #     lift_and_move(XM1, AX1, AX2, AX3, x0, y0, x0, y0, z0)

    #     # 첫 번째 반원
    #     for i, (xm1_e, ax1_e, ax2_e, ax3_e) in enumerate(encoder_path_1):
    #         print(f"[반원1 {i+1:3d}/{len(encoder_path_1)}] 이동 중...")
    #         move_and_wait(XM1, AX1, AX2, AX3, xm1_e, ax1_e, ax2_e, ax3_e)

    #     # 반원1 끝 → 반
    # 원2 시작
    #     cur_x, cur_y, _ = points_1[-1]
    #     next_x, next_y, _ = points_2[0]
    #     cur_z = cal_z(cur_x)
    #     lift_and_move(XM1, AX1, AX2, AX3, cur_x, cur_y, next_x, next_y, cur_z)

    #     # 두 번째 반원
    #     for i, (xm1_e, ax1_e, ax2_e, ax3_e) in enumerate(encoder_path_2):
    #         print(f"[반원2 {i+1:3d}/{len(encoder_path_2)}] 이동 중...")
    #         move_and_wait(XM1, AX1, AX2, AX3, xm1_e, ax1_e, ax2_e, ax3_e)

    #     # 그리기 완료 후 z+30으로 올라가기
    #     last_x, last_y, _ = points_2[-1]
    #     last_z = cal_z(last_x)
    #     lift_up(XM1, AX1, AX2, AX3, last_x, last_y, last_z)

    #     print("원 그리기 완료")

    # except KeyboardInterrupt:
    #     print("\n중단")
    # finally:
    #     XM1.torque_disable()
    #     AX1.torque_disable()
    #     AX2.torque_disable()
    #     AX3.torque_disable()
    #     portHandler.closePort()

    try:
        x0, y0, _ = points_1[0]
        z0 = cal_z(x0)

        # 1. 시작점 xy로 이동 (z+30)
        move_xy_at_height(XM1, AX1, AX2, AX3, x0, y0, z0 + 60)
        # 2. z축으로만 내려가기
        move_z_down(XM1, AX1, AX2, AX3, x0, y0, z0)

        # 3. 첫 번째 반원
        for i, (xm1_e, ax1_e, ax2_e, ax3_e) in enumerate(encoder_path_1):
            print(f"[반원1 {i+1:3d}/{len(encoder_path_1)}] 이동 중...")
            move_and_wait(XM1, AX1, AX2, AX3, xm1_e, ax1_e, ax2_e, ax3_e)

        # 4. z축으로만 올라가기
        cur_x, cur_y, _ = points_1[-1]
        cur_z = cal_z(cur_x)
        move_z_up(XM1, AX1, AX2, AX3, cur_x, cur_y, cur_z+60)

        # 5. 다음 시작점 xy로 이동 (z+30)
        next_x, next_y, _ = points_2[0]
        next_z = cal_z(next_x)
        move_xy_at_height(XM1, AX1, AX2, AX3, next_x, next_y, next_z + 60)
        # 6. z축으로만 내려가기
        move_z_down(XM1, AX1, AX2, AX3, next_x, next_y, next_z)

        # 7. 두 번째 반원
        for i, (xm1_e, ax1_e, ax2_e, ax3_e) in enumerate(encoder_path_2):
            print(f"[반원2 {i+1:3d}/{len(encoder_path_2)}] 이동 중...")
            move_and_wait(XM1, AX1, AX2, AX3, xm1_e, ax1_e, ax2_e, ax3_e)

        # 8. z축으로만 올라가기
        last_x, last_y, _ = points_2[-1]
        last_z = cal_z(last_x)
        move_z_up(XM1, AX1, AX2, AX3, last_x, last_y, last_z)

        print("원 그리기 완료")

    except KeyboardInterrupt:
        print("\n중단")
    finally:
        XM1.torque_disable()
        AX1.torque_disable()
        AX2.torque_disable()
        AX3.torque_disable()
        portHandler.closePort()