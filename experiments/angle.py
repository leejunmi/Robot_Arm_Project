import os
from dynamixel_sdk.controllerXC import *
from dynamixel_sdk.controllerAX import *

if os.name == 'nt':
    import msvcrt
    def getch():
        return msvcrt.getch().decode()
else:
    import sys, tty, termios
    fd = sys.stdin.fileno()
    old_settings = termios.tcgetattr(fd)
    def getch():
        try:
            tty.setraw(sys.stdin.fileno())
            ch = sys.stdin.read(1)
        finally:
            termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
        return ch

DEVICENAME = '/dev/ttyUSB0'
BAUDRATE   = 115200
XM1_ID, AX1_ID, AX2_ID, AX3_ID = 3, 0, 1, 2

portHandler = PortHandler(DEVICENAME)
if portHandler.openPort():
    print("포트 열기 성공")
    
else:
    print("포트 열기 실패")
    getch()
    quit()

if portHandler.setBaudRate(BAUDRATE):
    print("보드레이트 설정 성공\n")
else:
    print("보드레이트 설정 실패")
    getch()
    quit()

XM1 = ControllerXC(portHandler, BAUDRATE, XM1_ID)
AX1 = ControllerAX(portHandler, BAUDRATE, AX1_ID)
AX2 = ControllerAX(portHandler, BAUDRATE, AX2_ID)
AX3 = ControllerAX(portHandler, BAUDRATE, AX3_ID)

# 토크 OFF → 손으로 자세 조정 가능하게
XM1.torque_disable()
AX1.torque_disable()
AX2.torque_disable()
AX3.torque_disable()

print("=== 초기 자세 설정 ===")
print("로봇을 0° 자세 (모든 링크 수직으로 쭉 핀 자세)로 손으로 맞춰주세요.")
print("준비되면 Enter를 누르세요...\n")
input()

# 현재 인코더 값 읽기
xm1_enc = XM1.read_current_position()
ax1_enc = AX1.read_current_position()
ax2_enc = AX2.read_current_position()
ax3_enc = AX3.read_current_position()

print("=== 현재 인코더 값 (0° 기준값) ===")
print(f"XM1 (베이스)  : {xm1_enc}")
print(f"AX1 (숄더)   : {ax1_enc}")
print(f"AX2 (엘보)   : {ax2_enc}")
print(f"AX3 (리스트) : {ax3_enc}")

print("\n=== 모터 기본 중립값과 비교 ===")
print(f"XM1 오프셋: {xm1_enc - 2048:+d}  (기준 2048)")
print(f"AX1 오프셋: {ax1_enc - 512:+d}  (기준 512)")
print(f"AX2 오프셋: {ax2_enc - 512:+d}  (기준 512)")
print(f"AX3 오프셋: {ax3_enc - 512:+d}  (기준 512)")

# 결과를 파일로 저장
with open("zero_config.py", "w") as f:
    f.write("# 초기 자세 (0°) 기준 인코더 값\n")
    f.write(f"XM1_ZERO_ENC = {xm1_enc}\n")
    f.write(f"AX1_ZERO_ENC = {ax1_enc}\n")
    f.write(f"AX2_ZERO_ENC = {ax2_enc}\n")
    f.write(f"AX3_ZERO_ENC = {ax3_enc}\n")
    f.write("\n")
    f.write("# 인코더 → 각도 변환 함수\n")
    f.write("def xm_enc_to_deg(enc):\n")
    f.write(f"    return (enc - {xm1_enc}) / 4095.0 * 360.0\n")
    f.write("\n")
    f.write("def ax_enc_to_deg(enc, zero_enc):\n")
    f.write(f"    return (enc - zero_enc) / 1023.0 * 300.0\n")

print("\nzero_config.py 저장 완료")
print("이후 FK 코드에서 'from zero_config import *' 로 불러오면 됩니다.")

portHandler.closePort()