# -*- coding: utf-8 -*-
"""
Created on Fri Nov 18 10:07:59 2022
@author: smick
Send commands to SAM through UDP socket, in order to drive Taska hand
"""
# %% IMPORTS
# - Built-in
import socket
# - Third-party
# - Local


# %% CONSTANTS
HOST = "10.0.0.1"
PORT = 45458
CMD_LABELS = {0: "Stop moving",
              1: "Close thumb",
              2: "Open thumb ",
              3: "Lower thumb rotator",
              4: "Raise thumb rotator",
              5: "Close index finger",
              6: "Open index finger",
              7: "Close middle finger",
              8: "Open middle finger",
              9: "Close ring finger",
              10: "Open ring finger",
              11: "Close little finger",
              12: "Open little finger",
              13: "Close grip",
              14: "Open grip",
              20: "Reset hand position",
              30: "Turn wrist left",
              31: "Turn wrist right",
              40: "Extend elbow",
              41: "Flex elbow",
             }


# %% METHODS


# %% MAIN
if __name__ == "__main__":
    addr = (HOST, PORT)
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.connect(addr)
    print("Connected to", addr)

    cmd = 0
    while cmd != 99:
        cmd_str = input("Command: ")
        try:
            cmd = int(cmd_str)
        except ValueError:
            print("Invalid command. Enter an integer between 0 and 99")
            cmd = -1
        if cmd in CMD_LABELS.keys():
            print(CMD_LABELS[cmd])
            s.send(int.to_bytes(cmd, 1, "big"))
    print("Exited loop")
    s.shutdown(1)
    s.close()
