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

MQTT_ADDRESS = "127.0.0.1"#"10.0.0.1"
MQTT_PORT = 1883
MQTT_TOPIC = "sam/joints/angles3dof"

ANG_LIMITS = [(0, 123),
              (-180, 180),
              (-50, 50)]


# %% METHODS
def scale_to_byte(val, vmin, vmax):
    return int(255 * (val - vmin) / (vmax - vmin))


# %% CLASSES
class MqttSubscriber(object):
    def __init__(self):
        self.is_running = False
        self.client = mqtt.Client()
        self.posture = [0, 0, 0]  # Elbow and wrist angular positions

        # Connect to local UDP socket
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
                self.posture = [float(q) for q in cmd.split(",")]
                self.sock.send(self.posture_as_bytes())

    def posture_as_bytes(self):
        byte_vals = (scale_to_byte(ang, *minmax)
                     for ang, minmax in zip(self.posture, ANG_LIMITS))
        res = b''.join((v.to_bytes(1) for v in byte_vals))

        return res

    def start(self):
        self.client.on_connect = (lambda client,
                                         userdata,
                                         flags, r : self.on_connect())
        self.client.on_message = (lambda client,
                                         userdata,
                                         msg : self.on_message(msg))
        self.client.connect(MQTT_ADDRESS, MQTT_PORT)
        self.thread.start()
        self.is_running = True

    def stop(self):
        print("Stopping subscriber\n>>> ")
        self.client.disconnect()
        del self.thread  # Daemon thread cannot be stopped gracefully
        self.sock.send(b'\xff\xff\xff')  # Stop code for Blender-side script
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

    def start(self):
        self.keep_running = True
        self.client.connect(MQTT_ADDRESS, MQTT_PORT)
        self.thread.start()

    def stop(self):
        print("Stopping publisher")
        self.client.disconnect()
        del self.thread

    def publish(self):
        while self.keep_running:
            msg = ",".join((str(q) for q in self.posture))
            self.client.publish(MQTT_TOPIC, msg)
            sleep(0.04)
        self.client.publish(MQTT_TOPIC, "stop")
        self.stop()

    def update(self, msg):
        if msg == "stop":
            self.keep_running = False
        else:
            try:
                self.posture = [max(minv, min(float(a), maxv))
                                for a, (minv, maxv) in zip(msg.split(" "),
                                                           ANG_LIMITS)]
            except:
                pass


# %% MAIN
if __name__ == "__main__":
    if "sub" in argv:
        sub = MqttSubscriber()
        sub.start()
        keep_running = True
        while keep_running:
            try:
                keep_running = sub.is_running
                sleep(0.02)
            except KeyboardInterrupt:
                sub.stop()
    elif "pub" in argv:
        pub = MqttPublisher()
        pub.start()
