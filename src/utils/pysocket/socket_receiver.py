# -*- coding: utf-8 -*-
"""
Created on Fri Nov 18 10:07:59 2022
@author: smick
For testing and debugging purposes
Receive and print commands from UDP socket sender
"""
# %% IMPORTS
# - Built-in
import socket
# - Third-party
# - Local
from socket_repeat_send import PORT


# %% CONSTANTS
HOST = "0.0.0.0"  # Use localhost address when testing


# %% METHODS


# %% MAIN
if __name__ == "__main__":
    addr = (HOST, PORT)
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(addr)
    print("Bound to", addr)

    keep_running = True
    while keep_running:
        buf = s.recv(1)  # Should only receive single-byte messages
        if len(buf) > 0:
            cmd = int.from_bytes(buf, "big")
            print(cmd)
            if cmd == 60:
                keep_running = False
    print("Exited loop")
    s.shutdown(1)
    s.close()
