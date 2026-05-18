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
        pose = rob.getl()

        # başlangıçta gripper açık olsun
        print("Opening gripper")
        wait()
        gripper.open_gripper()

        # referans pozisyonuna git
        target_pose_1 = [-0.558, -0.01236, 0.116, 0.041, -3.19, -0.113]
        rob.movel(target_pose_1, acc=a, vel=v, wait=True)
        print("robot tcp is at: ", rob.getl())

        # aşağı 9 cm
        print("moving in tool z - down to object")
        wait()
        rob.translate_tool((0, 0, l), vel=v, acc=a)

        # nesneyi tut
        print("Closing gripper to grasp object")
        wait()
        gripper.close_gripper()
        time.sleep(1)

        # yukarı 9 cm
        print("moving in tool z - up with object")
        wait()
        rob.translate_tool((0, 0, -l), vel=v, acc=a)

        # +x yönünde 15 cm
        print("moving in tool x with object")
        wait()
        rob.translate_tool((m, 0, 0), vel=v, acc=a)

        # +z yönünde 9 cm aşağı
        print("moving in tool z - down to place object")
        wait()
        rob.translate_tool((0, 0, l), vel=v, acc=a)

        # nesneyi bırak
        print("Opening gripper to release object")
        wait()
        gripper.open_gripper()
        time.sleep(1)

        # buradan sonrası serbest
        print("moving in tool z")
        wait()
        rob.translate_tool((0, 0, -l), vel=v, acc=a)

        print("Translating in x")
        wait()
        rob.translate((l, 0, 0), acc=a, vel=v)
        pose = rob.getl()
        print("robot tcp is at: ", pose)

        print("moving in z")
        wait()
        pose[2] += l
        rob.movel(pose, acc=a, vel=v, wait=False)
        print("Waiting 2s for end move")
        time.sleep(2)

        print("moving in tool z")
        wait()
        rob.translate_tool((0, 0, l), vel=v, acc=a)

    finally:
        rob.close()