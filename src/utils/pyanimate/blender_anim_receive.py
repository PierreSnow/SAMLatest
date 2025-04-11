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
from mathutils import Euler
# - Local


# %% CONSTANTS
UDP_HOST = "0.0.0.0"
UDP_PORT = 45888

ANG_LIMITS = [(0, 123),
              (-180, 180),
              (-50, 50)]
RADIAL_DEV = - 19. * pi / 180.

ARM_NAME = "GEO-arm_lower_male_primitive_realistic.R"
HAND_NAME = "GEO-hand_male_primitive_realistic.R"


# %% METHODS
def scale_from_byte(val, vmin, vmax):
    return val * (vmax - vmin) / 255 + vmin

def update_posture(ang_seq):
    forearm.rotation_euler.z = (-5 - ang_seq[0]) * pi / 180.
    wrist_rot = [- ang_seq[1] * pi / 180.,   # X
                 ang_seq[2] * pi / 180.,     # Y
                 RADIAL_DEV]                 # Z
    hand.rotation_euler = Euler(wrist_rot)

def loop():
    try:
        buf = s.recv(3)  # Receive 3 bytes at a time
    except TimeoutError:
        buf = ""
    if len(buf) == 3:
        # Exit condition
        if min(buf) == 255:
            s.close()
            print("Socket closed")
            return None # Stop timer
        else:
            angles = [scale_from_byte(int(b), *minmax)
                      for b, minmax in zip(buf, ANG_LIMITS)]
            print(angles)
            update_posture(angles)

    # Keep looping even if arm posture was not updated
    return 0.005

@persistent
def register_loop(filename):
    global s, forearm, hand
    forearm = bpy.data.objects[ARM_NAME]
    if forearm is not None:
        hand = bpy.data.objects[HAND_NAME]
        hand.rotation_mode = "YXZ"
        addr = (UDP_HOST, UDP_PORT)
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.settimeout(0.03)
        s.bind(addr)
        print("Listener socket bound to", addr)
        bpy.app.timers.register(loop)
    else:
        print("Arm model not found")


# %% MAIN
if __name__ == "__main__":
    bpy.app.handlers.load_post.append(register_loop)
