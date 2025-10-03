# -*- coding: utf-8 -*-
"""
Created on Mon Apr 7 10:07:59 2025
@author: smick
Relay joint angles from SAM to animate arm model in Blender
(input through MQTT, output through UDP socket)
"""
# %% IMPORTS
# - Built-in
from sys import argv
from time import sleep
from threading import Thread
import socket
# - Third-party
import paho.mqtt.client as mqtt
# - Local


# %% CONSTANTS
UDP_HOST = "0.0.0.0"
UDP_PORT = 45888

MQTT_PORT = 1883  # Default port for anonymous, unprotected messaging

RECEIVE_ANGLES = False
MQTT_TOPIC = "sam/joints/angles3dof" if RECEIVE_ANGLES else "sam/emg/act"

INIT_POSTURE = [90., 20., 15.]
ANG_LIMITS = [(0, 123),
              (-180, 180),
              (-50, 50)]
JOINT_VELS = [0., 0.,     # Hand opening/closing
              32.,        # Elbow flexion
              -100.,      # Pronation
              -32.,       # Elbow extension
              100.,       # Supination
              20., -20.]  # Wrist flexion/extension
ANG_STEPS = [vel * 0.04              # Angular increment for one
             for vel in JOINT_VELS]  # timestep at constant speed
ACT_JOINT_SWAP = [None, None,
                  0, 1, 0, 1, 2, 2]


# %% METHODS
def scale_to_byte(val, vmin, vmax):
    return int(255 * (val - vmin) / (vmax - vmin))

def angles_to_bytes(angles):
    byte_vals = (scale_to_byte(ang, *minmax)
                 for ang, minmax in zip(angles, ANG_LIMITS))
    res = b''.join((v.to_bytes(1) for v in byte_vals))

    return res

# %% CLASSES
class MqttSubscriber(object):
    def __init__(self):
        self.is_running = False
        self.posture = INIT_POSTURE
        self.client = mqtt.Client()
        # Configure local UDP socket as sending end of bridge
        addr = (UDP_HOST, UDP_PORT)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.connect(addr)
        print("Sender socket connected to", addr)

        self.thread = Thread(target=self.client.loop_forever, daemon=True)

    def on_connect(self):
        self.client.subscribe(MQTT_TOPIC)

    def on_message(self, msg):
        if msg.topic == MQTT_TOPIC:
            data = msg.payload.decode()
            if data == "stop":
                self.stop()
            else:
                if RECEIVE_ANGLES:
                    self.posture = [float(ang) for ang in data.split(",")]
                else:
                    acts = [int(char) for char in data if int(char) > 1]  # Filter out hand activation
                    for act in acts:
                        joint = ACT_JOINT_SWAP[act]
                        minv, maxv = ANG_LIMITS[joint]
                        new_ang = self.posture[joint] + ANG_STEPS[act]
                        self.posture[joint] = max(minv, min(new_ang, maxv))
                self.sock.send(angles_to_bytes(self.posture))

    def start(self, mqtt_address):
        # Configure MQTT client
        self.client.on_connect = (lambda client,
                                         userdata,
                                         flags, r : self.on_connect())
        self.client.on_message = (lambda client,
                                         userdata,
                                         msg : self.on_message(msg))
        self.client.connect(mqtt_address, MQTT_PORT)
        self.thread.start()
        self.is_running = True

    def stop(self):
        print("Stopping subscriber")
        self.client.disconnect()
        del self.thread  # Daemon thread cannot be stopped gracefully
        self.sock.send(b'\xff\xff\xff')  # Stop code for listener
        self.sock.shutdown(2)
        self.sock.close()
        self.is_running = False


# Emulate MQTT input for testing purposes
class MqttPublisher(object):
    def __init__(self):
        self.client = mqtt.Client()
        self.thread = Thread(target=self.publish,
                             daemon=True)
        self.posture = INIT_POSTURE
        self.acts = ""
        self.keep_running = False

    def start(self, mqtt_address):
        self.keep_running = True
        self.client.connect(mqtt_address, MQTT_PORT)
        self.thread.start()
        print("Publisher ready")

    def stop(self):
        print("Stopping publisher\n>>> ", end="")
        self.client.disconnect()
        del self.thread

    def publish(self):
        while self.keep_running:
            if RECEIVE_ANGLES:
                msg = ",".join((str(ang) for ang in self.posture))
            else:
                msg = self.acts
            self.client.publish(MQTT_TOPIC, msg)
            sleep(0.04)  # Loop at same frequency as Cybathlon sub-program
        self.client.publish(MQTT_TOPIC, "stop")
        self.stop()

    def update(self, msg):
        if msg == "stop":
            self.keep_running = False
        else:
            try:
                if RECEIVE_ANGLES:
                    self.posture = [max(minv, min(float(a), maxv))
                                    for a, (minv, maxv) in zip(msg.split(" "),
                                                                ANG_LIMITS)]
                else:
                    acts = [int(char) for char in msg]
                    if len(acts) > 0:
                        assert(max(acts) < 8 and len(acts) < 4)
                    self.acts = msg
            except:
                pass



# %% MAIN
if __name__ == "__main__":
    assert(len(argv) > 2)
    # Unpack command-line arguments
    mode, address = argv[1:3]

    if mode == "sub":
        sub = MqttSubscriber()
        sub.start(address)
        keep_running = True
        while keep_running:
            try:
                keep_running = sub.is_running
                sleep(0.02)
            except KeyboardInterrupt:
                sub.stop()
    elif mode == "pub":
        pub = MqttPublisher()
        pub.start(address)
