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
CMD_LABELS = {0: "Close index finger",
              1: "Open index finger",
              2: "Close middle finger",
              3: "Open middle finger",
              4: "Close ring finger",
              5: "Open ring finger",
              6: "Close little finger",
              7: "Open little finger",
              8: "Close thumb",
              9: "Open thumb ",
              10: "Raise thumb rotator",
              11: "Lower thumb rotator",
              20: "Close grip",
              21: "Open grip",
              30: "Turn wrist left",
              31: "Turn wrist right",
              40: "Extend elbow",
              41: "Flex elbow",
              50: "Reset hand position",
              99: "Stop moving"
             }


# %% METHODS


# %% MAIN
if __name__ == "__main__":
    addr = (HOST, PORT)
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.connect(addr)
    print("Connected to", addr)

    cmd = 0
    keep_running = True
    while keep_running:
        cmd_str = input("Command: ")
        try:
            cmd = int(cmd_str)
        except ValueError:
            print("Invalid command. Enter an integer between 0 and 100")
            cmd = -1
        if cmd == 100:
            cmd == 99
            keep_running = False

        if cmd in CMD_LABELS.keys():
            print(CMD_LABELS[cmd])
            s.send(int.to_bytes(cmd, 1, "big"))
    print("Exited loop")
    s.shutdown(1)
    s.close()
