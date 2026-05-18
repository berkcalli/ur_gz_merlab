"""
Testing script that runs many of the urx methods, while attempting to keep robot pose around its starting pose
"""

from math import pi
import time
import sys
import logging
import urx
from robotiq_two_finger_gripper import Robotiq_Two_Finger_Gripper

if sys.version_info[0] < 3:  # support python v2
    input = raw_input

def wait():
    if do_wait:
        print("Click enter to continue")
        input()

if __name__ == "__main__":
    logging.basicConfig(level=logging.INFO)

    do_wait = True
    if len(sys.argv) > 1:
        do_wait = False

    rob = urx.Robot("192.168.1.2")
    gripper = Robotiq_Two_Finger_Gripper(rob)
    gripper.activate_gripper()
    time.sleep(1)
    gripper.open_gripper()
    time.sleep(1)

    rob.set_tcp((0, 0, 0.12, 0, 0, 0))
    rob.set_payload(0.5, (0, 0, 0))

    try:
        l = 0.09
        v = 0.05
        a = 0.3
        r = 0.01
        m = 0.15
        
        initj = rob.getj()
        t = rob.get_pose()
        print("Transformation from base to tcp is: ", t)
    
    finally:
        rob.close()  
        
