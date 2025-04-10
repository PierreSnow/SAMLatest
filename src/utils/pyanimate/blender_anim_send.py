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

MQTT_ADDRESS = "10.0.0.1"
MQTT_PORT = 1883

MIN_ELBOW = 0
MAX_ELBOW = 123
MIN_WRIST = -180
MAX_WRIST = 180

# Joint angle variation in degrees per timestep
ELBOW_STEP = 1
WRIST_STEP = 4


# %% METHODS
def scale_to_byte(val, vmin, vmax):
    return int(255 * (val - vmin) / (vmax - vmin))


# %% CLASSES
class MqttSubscriber(object):
    def __init__(self):
        self.is_running = False
        self.client = mqtt.Client()
        self.posture = [0, 0]  # Elbow and wrist angular positions

        # Connect to local UDP socket
        addr = (UDP_HOST, UDP_PORT)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.connect(addr)
        print("Socket connected to", addr)

        self.thread = Thread(target=self.client.loop_forever, daemon=True)

    def on_connect(self):
        self.client.subscribe("sam/emg/act")

    def on_message(self, msg):
        if msg.topic.split("/")[-1] == "act":
            cmd = msg.payload.decode()
            print("Msg:", cmd)
            if cmd == "stop":
                self.stop()
            else:
                self.update_posture(cmd)
                val = (self.posture[0] << 8) + self.posture[1]
                self.sock.send(self.posture_as_bytes())

    def update_posture(self, act_str):
        if "2" in act_str or "4" in act_str:  # Flexion-extension
            new_pos = self.posture[0] + ELBOW_STEP * (1 if "2" in act_str else -1)
            self.posture[0] = max(MIN_ELBOW, min(MAX_ELBOW, new_pos))
        if "3" in act_str or "5" in act_str:  # Prono-supination
            new_pos = self.posture[1] + WRIST_STEP * (1 if "5" in act_str else -1)
            # Allow continuous rotation of wrist but
            # restrict angular positions to [-180, 180]
            self.posture[1] = (new_pos + 180) % 360 - 180
    
    def posture_as_bytes(self):
        msb = scale_to_byte(self.posture[0], MIN_ELBOW, MAX_ELBOW)
        lsb = scale_to_byte(self.posture[1], MIN_WRIST, MAX_WRIST)
        val = (msb << 8) + lsb

        return val.to_bytes(2, "big")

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
        print("Stopping subscriber")
        self.client.disconnect()
        del self.thread  # Daemon thread cannot be stopped gracefully
        self.sock.send(b'\xff\xff')  # Stop code for Blender-side script
        self.sock.shutdown(2)
        self.sock.close()
        self.is_running = False


# Emulate MQTT input for testing purposes
class MqttPublisher(object):
    def __init__(self):
        self.client = mqtt.Client()
        self.thread = Thread(target=self.publish,
                             daemon=True)
        self.msg = ""

    def start(self):
        self.client.connect(MQTT_ADDRESS, MQTT_PORT)
        self.thread.start()

    def stop(self):
        print("Stopping publisher")
        self.client.disconnect()
        del self.thread

    def publish(self):
        while self.msg != "stop":
            self.client.publish("sam/emg/act", self.msg)
            sleep(0.04)
        self.client.publish("sam/emg/act", "stop")
        self.stop()

    def update(self, msg):
        self.msg = msg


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
