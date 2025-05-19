#!/bin/bash
### Launch network bridge from SAM to Blender
#   Convenience script for launching every component in the
#   appropriate order, with the appropriate parameters

### IP address of MQTT broker can be provided as parameter
if [ $# -eq 0 ]
then
    ip="10.0.0.1"  # Default value: SAM's broker
else
    ip=$1
fi

### Open Blender with option to run Python script
#   This ties a new terminal window to this Blender instance and
#   makes it open the blend file. The Python script listens on a
#   UDP socket and animates accordingly the arm model by updating
#   the relative rotations of its segments.
gnome-terminal -- blender Torso.blend --python bridge_receive.py

### Wait for Blender to load file
#   For the bridge to work, the listener socket must be opened
#   before the sender socket starts transmitting data. As the
#   listener script is run after the blend file is opened, it is
#   required to wait for a few seconds.
sleep 5s

### Emulate SAM publishing messages on MQTT
#   This ties a new terminal window to a Python process publishing
#   joint angles on a local MQTT broker, for testing purposes.
#   The topic and message syntax are the same as those employed by
#   SAM's control sub-programs.
if [ $ip = "127.0.0.1" ]
then
    gnome-terminal -- python3 -i bridge_send.py pub $ip
fi

### Open network relay
#   This script receives joint angles through an MQTT client
#   connected to SAM's broker, and sends them as bytes through
#   a UDP socket.
python3 bridge_send.py sub $ip
