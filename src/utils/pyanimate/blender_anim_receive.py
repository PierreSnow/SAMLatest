# -*- coding: utf-8 -*-
"""
Created on Wed Apr 2 10:07:59 2025
@author: smick
Animate human-like arm model in Blender
based on data received through UDP socket
"""
# %% IMPORTS
# - Built-in
from math import pi
import socket
# - Third-party
import bpy
from bpy.app.handlers import persistent
# - Local


# %% CONSTANTS
UDP_HOST = "0.0.0.0"
UDP_PORT = 45888

MIN_ELBOW = 0
MAX_ELBOW = 123
MIN_WRIST = -180
MAX_WRIST = 180

ARM_NAME = "GEO-arm_lower_male_primitive_realistic.R"
HAND_NAME = "GEO-hand_male_primitive_realistic.R"


# %% METHODS
def scale_from_byte(val, vmin, vmax):
    return val * (vmax - vmin) / 255 + vmin

def update_posture(elbow, wrist):
    forearm.rotation_euler.z = (-5 - elbow) * pi / 180.
    hand.rotation_euler.x = - wrist * pi / 180.

def loop():
    try:
        buf = s.recv(2)  # Receive two bytes at a time
    except TimeoutError:
        buf = ""
    if len(buf) == 2:
        msb = int.from_bytes(buf[:1], "big")
        lsb = int.from_bytes(buf[1:], "big")
        print(msb, lsb)
        # Exit condition
        if msb == 255 and lsb == 255:
            s.close()
            print("Socket closed")
            return None # Stop timer
        else:
            update_posture(scale_from_byte(msb, MIN_ELBOW, MAX_ELBOW),
                           scale_from_byte(lsb, MIN_WRIST, MAX_WRIST))

    # Keep looping even if arm posture was not updated
    return 0.005

@persistent
def register_loop(filename):
    global s, forearm, hand
    forearm = bpy.data.objects[ARM_NAME]
    if forearm is not None:
        hand = bpy.data.objects[HAND_NAME]
        addr = (UDP_HOST, UDP_PORT)
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.settimeout(0.03)
        s.bind(addr)
        print("Socket bound to", addr)
        bpy.app.timers.register(loop)
    else:
        print("Arm model not found")


# %% MAIN
if __name__ == "__main__":
    bpy.app.handlers.load_post.append(register_loop)
