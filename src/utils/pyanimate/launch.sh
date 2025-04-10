#!/bin/bash

### Open Blender with option to run Python script
#   This ties a new terminal window to the Blender instance,
#   which should load the startup screen and default scene.
#   This Python script listens on a UDP socket and animates
#   accordingly the arm model by updating the relative
#   rotations of its segments.
gnome-terminal -- blender --python blender_anim_receive.py

### Wait for Blender to load
#   When Blender's GUI is ready, the Torso.blend scene must be
#   opened manually. The arm animation loop is registered after
#   the scene is loaded, when the relevant objects are ready and
#   accessible from the Python script.
sleep 10s

### Open network bridge
#   This ties a new terminal window to a Python process relaying
#   joint angles from SAM to Blender. The input is managed by an
#   MQTT client connected to SAM's broker. The output is managed
#   by sending bytes through a UDP socket.
gnome-terminal -- python3 blender_anim_send.py sub

### Emulate SAM publishing messages on MQTT
#   This ties a new terminal window to a Python process publishing
#   joint activation data on MQTT, as SAM would do when a Cybathlon
#   control is running.
gnome-terminal -- python3 -i blender_anim_send.py pub
