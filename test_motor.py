# import os
# from dynamixel_sdk.controllerXC import *
# from dynamixel_sdk.controllerAX import *
# import time

# """
# Configuration for keyboard interrupt
# """
# if os.name == 'nt':
#     import msvcrt
#     def getch():
#         return msvcrt.getch().decode()
# else:
#     import sys, tty, termios
#     fd = sys.stdin.fileno()
#     old_settings = termios.tcgetattr(fd)
#     def getch():
#         try:
#             tty.setraw(sys.stdin.fileno())
#             ch = sys.stdin.read(1)
#         finally:
#             termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
#         return ch


# # Initialize parameters
# DEVICENAME                  = '/dev/ttyUSB1'    # Check which port is being used on your controller
#                                                 # ex) Windows: "COM1"   Linux: "/dev/ttyUSB0" Mac: "/dev/tty.usbserial-*"
# BAUDRATE                    = 115200
# XC1_ID                      = 14                 # ID of XC motor
# AX1_ID                      = 11                 # ID of AX motor
# AX2_ID                      = 12                 # ID of AX motor
# XC_MOVING_STATUS_THRESHOLD  = 10
# AX_MOVING_STATUS_THRESHOLD  = 10

# # Set port handler
# portHandler = PortHandler(DEVICENAME)

# # Open port
# if portHandler.openPort():
#     print("Succeeded to open the port")
# else:
#     print("Failed to open the port")
#     print("Press any key to terminate...")
#     getch()
#     quit()

# # Set port baudrate
# if portHandler.setBaudRate(BAUDRATE):
#     print("Succeeded to change the baudrate")
# else:
#     print("Failed to change the baudrate")
#     print("Press any key to terminate...")
#     getch()
#     quit()

# # Define XC motor controller
# XC1_controller = ControllerXC(portHandler, BAUDRATE, XC1_ID)
# XC1_controller.torque_enable()
# XC1_controller.set_position_p_gain(speed_value=200)
# xc1_pos = 2048                      # Set initial position of XC motor

# # Define AX motor controller
# AX1_controller = ControllerAX(portHandler, BAUDRATE, AX1_ID)
# AX1_controller.torque_enable()
# AX1_controller.set_moving_speed(speed_value=100)
# ax1_pos = 512                       # Set initial position of AX motor

# AX2_controller = ControllerAX(portHandler, BAUDRATE, AX2_ID)
# AX2_controller.torque_enable()
# AX2_controller.set_moving_speed(speed_value=100)
# ax2_pos = 512                       # Set initial position of AX motor

# prev_time = time.time()
# ax1_goal_pos = 600
# ax2_goal_pos = 820
# xc1_goal_pos = 5000

# # Rotate CCW
# while True :
#     now_time = time.time()

#     ax1_present_position = AX1_controller.read_current_position()       # Get current position
#     ax2_present_position = AX2_controller.read_current_position()       # Get current position
#     xc1_present_position = XC1_controller.read_current_position()       # Get current position

#     if (now_time - prev_time >= 0.05):      # Set control Hz to 0.05s
#         if (abs(ax1_present_position - ax1_goal_pos) < AX_MOVING_STATUS_THRESHOLD
#              and abs(ax2_present_position - ax2_goal_pos) < AX_MOVING_STATUS_THRESHOLD
#              and abs(xc1_present_position - xc1_goal_pos) < XC_MOVING_STATUS_THRESHOLD):
#             break
#         AX1_controller.move(ax1_pos)        # Move AX motor
#         AX2_controller.move(ax2_pos)        # Move AX motor
#         XC1_controller.move(xc1_pos)        # Move XC motor

#         ax1_pos += 10                       # Change goal position
#         ax2_pos += 20                       # Change goal position
#         xc1_pos += 30                       # Change goal position

#         if (ax1_pos >= ax1_goal_pos) :
#             ax1_pos = ax1_goal_pos

#         if (ax2_pos >= ax2_goal_pos) :
#             ax2_pos = ax2_goal_pos

#         if (xc1_pos >= xc1_goal_pos) :
#             xc1_pos = xc1_goal_pos

#         prev_time = now_time


# ax1_goal_pos = 512
# ax2_goal_pos = 512
# xc1_goal_pos = 2048

# # Rotate CW
# while True :
#     now_time = time.time()

#     ax1_present_position = AX1_controller.read_current_position()
#     ax2_present_position = AX2_controller.read_current_position()
#     xc1_present_position = XC1_controller.read_current_position()

#     if (now_time - prev_time >= 0.05):
#         if (abs(ax1_present_position - ax1_goal_pos) < AX_MOVING_STATUS_THRESHOLD
#              and abs(ax2_present_position - ax2_goal_pos) < AX_MOVING_STATUS_THRESHOLD
#              and abs(xc1_present_position - xc1_goal_pos) < XC_MOVING_STATUS_THRESHOLD):
#             break
#         AX1_controller.move(ax1_pos)
#         AX2_controller.move(ax2_pos)
#         XC1_controller.move(xc1_pos)

#         ax1_pos -= 10
#         ax2_pos -= 20
#         xc1_pos -= 30

#         if (ax1_pos <= ax1_goal_pos) :
#             ax1_pos = ax1_goal_pos

#         if (ax2_pos <= ax2_goal_pos) :
#             ax2_pos = ax2_goal_pos

#         if (xc1_pos <= xc1_goal_pos) :
#             xc1_pos = xc1_goal_pos

#         prev_time = now_time


# XC1_controller.torque_disable()     # Torque mode "off"
# AX1_controller.torque_disable()     # Torque mode "off"
# AX2_controller.torque_disable()     # Torque mode "off"

# portHandler.closePort()             # Close port

from dynamixel_sdk import PortHandler
from dynamixel_sdk import PacketHandler
import os
from dynamixel_sdk.controllerXC import *
from dynamixel_sdk.controllerAX import *
import time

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


DEVICENAME = '/dev/ttyUSB1'
BAUDRATE = 115200

XC1_ID = 14
XM1_ID = 10
AX1_ID = 11
AX2_ID = 12
AX3_ID = 13

XC_MOVING_STATUS_THRESHOLD = 10
XM_MOVING_STATUS_THRESHOLD = 10
AX_MOVING_STATUS_THRESHOLD = 10


portHandler = PortHandler(DEVICENAME)

if portHandler.openPort():
    print("Succeeded to open the port")
else:
    print("Failed to open the port")
    print("Press any key to terminate...")
    getch()
    quit()

if portHandler.setBaudRate(BAUDRATE):
    print("Succeeded to change the baudrate")
else:
    print("Failed to change the baudrate")
    print("Press any key to terminate...")
    getch()
    quit()


XC1_controller = ControllerXC(portHandler, BAUDRATE, XC1_ID)
XC1_controller.torque_enable()
XC1_controller.set_position_p_gain(speed_value=200)
xc1_pos = 2048


XM1_controller = ControllerXC(portHandler, BAUDRATE, XM1_ID)
XM1_controller.torque_enable()
XM1_controller.set_position_p_gain(speed_value=200)
xm1_pos = 2048


AX1_controller = ControllerAX(portHandler, BAUDRATE, AX1_ID)
AX1_controller.torque_enable()
AX1_controller.set_moving_speed(speed_value=100)
ax1_pos = 512

AX2_controller = ControllerAX(portHandler, BAUDRATE, AX2_ID)
AX2_controller.torque_enable()
AX2_controller.set_moving_speed(speed_value=100)
ax2_pos = 512

AX3_controller = ControllerAX(portHandler, BAUDRATE, AX3_ID)
AX3_controller.torque_enable()
AX3_controller.set_moving_speed(speed_value=100)
ax3_pos = 512


prev_time = time.time()

ax1_goal_pos = 600
ax2_goal_pos = 820
ax3_goal_pos = 700
xc1_goal_pos = 3000
xm1_goal_pos = 3000


while True:
    now_time = time.time()

    ax1_present_position = AX1_controller.read_current_position()
    ax2_present_position = AX2_controller.read_current_position()
    ax3_present_position = AX3_controller.read_current_position()
    xc1_present_position = XC1_controller.read_current_position()
    xm1_present_position = XM1_controller.read_current_position()

    if now_time - prev_time >= 0.05:

        if (
            abs(ax1_present_position - ax1_goal_pos) < AX_MOVING_STATUS_THRESHOLD
            and abs(ax2_present_position - ax2_goal_pos) < AX_MOVING_STATUS_THRESHOLD
            and abs(ax3_present_position - ax3_goal_pos) < AX_MOVING_STATUS_THRESHOLD
            and abs(xc1_present_position - xc1_goal_pos) < XC_MOVING_STATUS_THRESHOLD
            and abs(xm1_present_position - xm1_goal_pos) < XM_MOVING_STATUS_THRESHOLD
        ):
            break

        AX1_controller.move(ax1_pos)
        AX2_controller.move(ax2_pos)
        AX3_controller.move(ax3_pos)
        XC1_controller.move(xc1_pos)
        XM1_controller.move(xm1_pos)

        ax1_pos += 10
        ax2_pos += 20
        ax3_pos += 10
        xc1_pos += 30
        xm1_pos += 30

        if ax1_pos >= ax1_goal_pos:
            ax1_pos = ax1_goal_pos

        if ax2_pos >= ax2_goal_pos:
            ax2_pos = ax2_goal_pos

        if ax3_pos >= ax3_goal_pos:
            ax3_pos = ax3_goal_pos

        if xc1_pos >= xc1_goal_pos:
            xc1_pos = xc1_goal_pos

        if xm1_pos >= xm1_goal_pos:
            xm1_pos = xm1_goal_pos

        prev_time = now_time


ax1_goal_pos = 512
ax2_goal_pos = 512
ax3_goal_pos = 512
xc1_goal_pos = 2048
xm1_goal_pos = 2048


while True:
    now_time = time.time()

    ax1_present_position = AX1_controller.read_current_position()
    ax2_present_position = AX2_controller.read_current_position()
    ax3_present_position = AX3_controller.read_current_position()
    xc1_present_position = XC1_controller.read_current_position()
    xm1_present_position = XM1_controller.read_current_position()

    if now_time - prev_time >= 0.05:

        if (
            abs(ax1_present_position - ax1_goal_pos) < AX_MOVING_STATUS_THRESHOLD
            and abs(ax2_present_position - ax2_goal_pos) < AX_MOVING_STATUS_THRESHOLD
            and abs(ax3_present_position - ax3_goal_pos) < AX_MOVING_STATUS_THRESHOLD
            and abs(xc1_present_position - xc1_goal_pos) < XC_MOVING_STATUS_THRESHOLD
            and abs(xm1_present_position - xm1_goal_pos) < XM_MOVING_STATUS_THRESHOLD
        ):
            break

        AX1_controller.move(ax1_pos)
        AX2_controller.move(ax2_pos)
        AX3_controller.move(ax3_pos)
        XC1_controller.move(xc1_pos)
        XM1_controller.move(xm1_pos)

        ax1_pos -= 10
        ax2_pos -= 20
        ax3_pos -= 10
        xc1_pos -= 30
        xm1_pos -= 30

        if ax1_pos <= ax1_goal_pos:
            ax1_pos = ax1_goal_pos

        if ax2_pos <= ax2_goal_pos:
            ax2_pos = ax2_goal_pos

        if ax3_pos <= ax3_goal_pos:
            ax3_pos = ax3_goal_pos

        if xc1_pos <= xc1_goal_pos:
            xc1_pos = xc1_goal_pos

        if xm1_pos <= xm1_goal_pos:
            xm1_pos = xm1_goal_pos

        prev_time = now_time


XM1_controller.torque_disable()
XC1_controller.torque_disable()
AX1_controller.torque_disable()
AX2_controller.torque_disable()
AX3_controller.torque_disable()

portHandler.closePort()