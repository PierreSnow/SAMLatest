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
MQTT_TOPIC = "sam/joints/angles3dof"

ANG_LIMITS = [(0, 123),
              (-180, 180),
              (-50, 50)]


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
            cmd = msg.payload.decode()
            if cmd == "stop":
                self.stop()
            else:
                posture = [float(ang) for ang in cmd.split(",")]
                self.sock.send(angles_to_bytes(posture))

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
        self.posture = [90., 20., 15.]
        self.keep_running = False

    def start(self, mqtt_address):
        self.keep_running = True
        self.client.connect(mqtt_address, MQTT_PORT)
        self.thread.start()

    def stop(self):
        print("Stopping publisher\n>>> ", end="")
        self.client.disconnect()
        del self.thread

    def publish(self):
        while self.keep_running:
            msg = ",".join((str(ang) for ang in self.posture))
            self.client.publish(MQTT_TOPIC, msg)
            sleep(0.04)  # Loop at same frequency as Cybathlon sub-program
        self.client.publish(MQTT_TOPIC, "stop")
        self.stop()

    def update(self, msg):
        try:
            self.posture = [max(minv, min(float(a), maxv))
                            for a, (minv, maxv) in zip(msg.split(" "),
                                                        ANG_LIMITS)]
        except:
            if msg == "stop":
                self.keep_running = False


# %% MAIN
if __name__ == "__main__":
    assert(len(argv) > 2)
    # Unpack command-line arguments
    mode, address = argv[1:3]
    print(address)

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
