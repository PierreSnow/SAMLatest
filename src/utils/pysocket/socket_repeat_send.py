# -*- coding: utf-8 -*-
"""
Created on Tue Jan 3 10:07:59 2023
@author: smick
Continuously send commands to SAM through UDP socket in order to drive Taska hand
"""
# %% IMPORTS
# - Built-in
from time import sleep
from threading import Thread
from queue import Queue
import socket
from functools import partial
# - Third-party
from sshkeyboard import listen_keyboard, stop_listening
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
              9: "Open thumb",
              10: "Raise thumb rotator",
              11: "Lower thumb rotator",
              20: "Close grip",
              21: "Open grip",
              30: "Turn wrist left",
              31: "Turn wrist right",
              40: "Extend elbow",
              41: "Flex elbow",
              50: "Reset hand position",
              60: "Stop moving",
              90: "Close connection"
             }


# %% CLASSES
class SenderThread(Thread):
    def __init__(self, init_cmd : int, q : Queue):
        self.cmd = init_cmd  # Command to send when thread starts
        self.cmd_q = q       # FIFO queue shared with main thread

        # Connect to remote UDP socket
        addr = (HOST, PORT)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.connect(addr)
        print("Connected to", addr)

        super().__init__()

    def run(self):
        keep_running = True
        while keep_running:
            # Check if command should be updated
            if not self.cmd_q.empty():
                new_cmd = self.cmd_q.get(block=False)
                if new_cmd == 90:   # Before halting thread,
                    self.cmd = 60   # send "stop moving" command to SAM
                    keep_running = False
                else:
                    self.cmd = new_cmd
            # "Repeat send": send command at every loop cycle
            self.sock.send(int.to_bytes(self.cmd, 1, "big"))
            sleep(0.01)

    def stop(self):
        self.sock.shutdown(1)
        self.sock.close()
        Thread.join(self)


# %% METHODS
def key_press(key : str, buffer : list):
    # Fill character buffer until Enter is pressed
    if key == "enter":
        cmd = "".join(buffer)
        handle_cmd(cmd)
        buffer.clear()
    else:
        buffer.append(key)


def handle_cmd(cmd_str : str):
    # Check command format
    try:
        cmd = int(cmd_str)
    except ValueError:
        print("Invalid command. Enter an integer between 0 and 90")
        cmd = -1
    # Then check command validity before queueing it
    if cmd in CMD_LABELS.keys():
        print(cmd, "\t", CMD_LABELS[cmd])
        cmd_queue.put(cmd, block=False)
        if cmd == 90:  # Exit listening loop AFTER queueing command
            stop_listening()


# %% MAIN
if __name__ == "__main__":
    # Prepare thread for sending commands through UDP socket
    cmd_queue = Queue(maxsize=5)
    sender_thread = SenderThread(init_cmd=60, q=cmd_queue)
    sender_thread.start()

    # Prepare callback triggered by key presses
    key_buffer = []
    press_cb = partial(key_press, buffer=key_buffer)
    listen_keyboard(on_press=press_cb)

    print("Exited listening loop")
    sender_thread.stop()
    print("Stopped thread")
