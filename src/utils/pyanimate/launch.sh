#!/bin/bash

### IP address of MQTT broker can be provided as parameter
if [ $# -eq 0 ]
then
    echo 1 ;
    ip="10.0.0.1"  # Default value
else
    echo 2 ;
    ip=$1
fi

### Open Blender with option to run Python script
#   This ties a new terminal window to the Blender instance,
#   which should load the startup screen and default scene.
#   This Python script listens on a UDP socket and animates
#   accordingly the arm model by updating the relative
#   rotations of its segments.
gnome-terminal -- blender --python blender_anim_receive.py

### Wait for Blender to load
#   When Blender's GUI is ready, the Torso.blend scene must be
#   opened *manually*. The arm animation loop is registered after
#   the scene is loaded (`load_post` handler), when the relevant
#   objects are ready and accessible from the Python script.
sleep 10s

### Emulate SAM publishing messages on MQTT
#   This ties a new terminal window to a Python process publishing
#   joint activation data on MQTT, as SAM would do when a Cybathlon
#   control is running.
if [ $ip = "127.0.0.1" ]  # Address of local MQTT broker
then
    echo 3 ;
    gnome-terminal -- python3 -i blender_anim_send.py pub $ip
fi

### Open network bridge from SAM to Blender
#   This script receives joint angles through an MQTT client
#   connected to SAM's broker, and sends them as bytes through
#   a UDP socket.
python3 blender_anim_send.py sub $ip