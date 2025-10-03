# -*- coding: utf-8 -*-
"""
@author: jkulozik
"""
# %% IMPORTS
# - Built-in
import time
import math
import struct
import socket
# - Third-party
import openvr
# - Local


# %% CONSTANTS


# %% METHODS
def rotation_matrix_to_quaternion(R):
    """
    Converts a rotation matrix to a quaternion.
    
    :param R: 3x3 rotation matrix
    :return: qw, qx, qy, qz
    """
    trace = R[0][0] + R[1][1] + R[2][2]

    if trace > 0:
        S = math.sqrt(trace + 1.0) * 2  # S=4*qw
        qw = 0.25 * S
        qx = (R[2][1] - R[1][2]) / S
        qy = (R[0][2] - R[2][0]) / S
        qz = (R[1][0] - R[0][1]) / S
    elif (R[0][0] > R[1][1]) and (R[0][0] > R[2][2]):
        S = math.sqrt(1.0 + R[0][0] - R[1][1] - R[2][2]) * 2  # S=4*qx
        qw = (R[2][1] - R[1][2]) / S
        qx = 0.25 * S
        qy = (R[0][1] + R[1][0]) / S
        qz = (R[0][2] + R[2][0]) / S
    elif R[1][1] > R[2][2]:
        S = math.sqrt(1.0 + R[1][1] - R[0][0] - R[2][2]) * 2  # S=4*qy
        qw = (R[0][2] - R[2][0]) / S
        qx = (R[0][1] + R[1][0]) / S
        qy = 0.25 * S
        qz = (R[1][2] + R[2][1]) / S
    else:
        S = math.sqrt(1.0 + R[2][2] - R[0][0] - R[1][1]) * 2  # S=4*qz
        qw = (R[1][0] - R[0][1]) / S
        qx = (R[0][2] + R[2][0]) / S
        qy = (R[1][2] + R[2][1]) / S
        qz = 0.25 * S

    return qw, qx, qy, qz


def main():
    # Initialize OpenVR
    openvr.init(openvr.VRApplication_Other)
    vr_system = openvr.VRSystem()

    # Find indices of all generic trackers
    tracker_indices = []
    for device_index in range(openvr.k_unMaxTrackedDeviceCount):
        device_class = vr_system.getTrackedDeviceClass(device_index)
        if device_class == openvr.TrackedDeviceClass_GenericTracker:
            tracker_indices.append(device_index)

    if len(tracker_indices) <  1:
        print("No generic tracker found.")
        openvr.shutdown()
        return

    # Setup UDP socket
    UDP_IP = "10.0.0.1"  # Static IP of RPi on wireless access point
    UDP_PORT = 5005      # Port to bind listener to
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    # After finding tracker_indices
    print(f"Found {len(tracker_indices)} trackers: {tracker_indices}")
    frame_number = 0

    try:
        while True:
            # Get poses of all devices
            poses = vr_system.getDeviceToAbsoluteTrackingPose(
                openvr.TrackingUniverseStanding, 0, openvr.k_unMaxTrackedDeviceCount)
            # Prepare data packet
            packet = bytearray()

            # Frame number (int32)
            packet.extend(struct.pack('<i', frame_number))
            frame_number += 1

            # Number of trackers (int32)
            packet.extend(struct.pack('<i', len(tracker_indices)))

            for idx, tracker_index in enumerate(tracker_indices):
                pose = poses[tracker_index]
                if not pose.bPoseIsValid:
                    print(f"Tracker {idx} pose is invalid.")
                    continue

                # Extract position and orientation
                m = pose.mDeviceToAbsoluteTracking
                pos = [m[0][3], m[1][3], m[2][3]]
                rot_matrix = [
                    [m[0][0], m[0][1], m[0][2]],
                    [m[1][0], m[1][1], m[1][2]],
                    [m[2][0], m[2][1], m[2][2]]
                ]
                ## DEBUG CODE
                # Compute Euler angles (roll, pitch, yaw)
                r00 = rot_matrix[0][0]
                r01 = rot_matrix[0][1]
                r02 = rot_matrix[0][2]
                r10 = rot_matrix[1][0]
                r11 = rot_matrix[1][1]
                r12 = rot_matrix[1][2]
                r20 = rot_matrix[2][0]
                r21 = rot_matrix[2][1]
                r22 = rot_matrix[2][2]

                # Compute pitch (rotation around Y-axis)
                #pitch = math.asin(-r20)
                pitch = math.asin(max(-1.0, min(1.0, -r20)))
                cos_pitch = math.cos(pitch)

                # Avoid division by zero
                if abs(cos_pitch) > 1e-6:
                    # Compute roll (rotation around X-axis)
                    roll = math.atan2(r21 / cos_pitch, r22 / cos_pitch)
                    # Compute yaw (rotation around Z-axis)
                    yaw = math.atan2(r10 / cos_pitch, r00 / cos_pitch)
                else:
                    # Gimbal lock case
                    roll = 0
                    if r20 == -1:
                        pitch = math.pi / 2
                        yaw = math.atan2(-r01, -r02)
                    else:
                        pitch = -math.pi / 2
                        yaw = math.atan2(r01, r02)

                # Convert radians to degrees
                roll_deg = math.degrees(roll)
                pitch_deg = math.degrees(pitch)
                yaw_deg = math.degrees(yaw)

                # Print the Euler angles
                #print(f"Tracker {idx}: Roll (X): {roll_deg:.2f}°, Pitch (Y): {pitch_deg:.2f}°, Yaw (Z): {yaw_deg:.2f}°")

                # Convert rotation matrix to quaternion
                # qw = ((1 + rot_matrix[0][0] + rot_matrix[1][1] + rot_matrix[2][2]) ** 0.5) / 2
                # qx = (rot_matrix[2][1] - rot_matrix[1][2]) / (4 * qw)
                # qy = (rot_matrix[0][2] - rot_matrix[2][0]) / (4 * qw)
                # qz = (rot_matrix[1][0] - rot_matrix[0][1]) / (4 * qw)

                ## DEBUG CODE
                # Compute roll (X-axis rotation)
                sinr_cosp = 2 * (qw * qx + qy * qz)
                cosr_cosp = 1 - 2 * (qx * qx + qy * qy)
                roll = math.atan2(sinr_cosp, cosr_cosp)

                # Compute pitch (Y-axis rotation)
                sinp = 2 * (qw * qy - qz * qx)
                if abs(sinp) >= 1:
                    pitch = math.copysign(math.pi / 2, sinp)  # Use 90 degrees if out of range
                else:
                    pitch = math.asin(sinp)

                # Compute yaw (Z-axis rotation)
                siny_cosp = 2 * (qw * qz + qx * qy)
                cosy_cosp = 1 - 2 * (qy * qy + qz * qz)
                yaw = math.atan2(siny_cosp, cosy_cosp)

                # Convert radians to degrees
                roll_deg = math.degrees(roll)
                pitch_deg = math.degrees(pitch)
                yaw_deg = math.degrees(yaw)

                # print all angles
                #print(f"Tracker {idx}: Roll (X): {roll_deg:.1f}°, Pitch (Y): {pitch_deg:.1f}°, Yaw (Z): {yaw_deg:.1f}°")

                # Print the Euler angles
                #print(f"Tracker {idx}: Roll (X): {roll_deg:.2f}°, Pitch (Y): {pitch_deg:.2f}°, Yaw (Z): {yaw_deg:.2f}°")
                ## END OF DEBUG CODE

                # Rigid body data
                rigid_body_id = idx + 1  # Assign a unique ID to each tracker
                packet.extend(struct.pack('<i', rigid_body_id))

                # Position (3 floats)
                packet.extend(struct.pack('<fff', pos[0], pos[1], pos[2]))
                
                # Orientation (4 floats)
                [qw, qx, qy, qz] = rotation_matrix_to_quaternion(rot_matrix)
                packet.extend(struct.pack('<ffff', qx, qy, qz, qw))

            # Timestamp (double), set to current time
            timestamp = time.time()
            packet.extend(struct.pack('<d', timestamp))

            # Send the packet
            sock.sendto(packet, (UDP_IP, UDP_PORT))
            #print(f"Sent packet to {UDP_IP}:{UDP_PORT} with size {len(packet)} bytes")

            # Sleep briefly to control update rate
            time.sleep(0.01)

    except KeyboardInterrupt:
        print("Program interrupted by user.")
    finally:
        openvr.shutdown()
        sock.close()

if __name__ == "__main__":
    main()
