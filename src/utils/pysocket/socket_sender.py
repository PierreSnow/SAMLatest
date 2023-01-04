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
from socket_repeat_send import HOST, PORT, CMD_LABELS


# %% CONSTANTS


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
        if cmd == 90:
            cmd == 60
            keep_running = False

        if cmd in CMD_LABELS.keys():
            print(CMD_LABELS[cmd])
            s.send(int.to_bytes(cmd, 1, "big"))
    print("Exited loop")
    s.shutdown(1)
    s.close()
