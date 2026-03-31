#include "optitrack_listener.h"
#include "utils/log/log.h"
#include <arpa/inet.h>
#include <inttypes.h>
#include <iostream>
#include <netinet/in.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

// ─────────────────────────────────────────────
//  Constructor / Destructor
// ─────────────────────────────────────────────
OptiListener::OptiListener()
{
}

OptiListener::~OptiListener()
{
    disconnect();
}

// ─────────────────────────────────────────────
//  begin()
//
//  Multicast setup — three steps:
//
//  1. Bind _dataSocket to 0.0.0.0:dataPort
//     Must bind to INADDR_ANY (not the multicast address) so the
//     kernel accepts multicast packets arriving on this port.
//
//  2. Join the NatNet multicast group (239.255.42.99 by default)
//     on the local NIC. This sends an IGMP membership report so
//     the network switch/router forwards multicast frames to us.
//
//  No connect packet needed — Motive streams continuously to the
//  multicast group as soon as "Broadcast Frame Data" is ON.
// ─────────────────────────────────────────────
void OptiListener::begin(const std::string& motiveIP,
                         const std::string& localIP,
                         int  dataPort,
                         const std::string& multicastGroup)
{
    (void)motiveIP; // not needed for multicast receive, kept for API consistency

    // Step 1 — bind on all interfaces, port 1511
    if (!_dataSocket.bind("0.0.0.0", dataPort)) {
        critical() << "OptiListener: Failed to bind data socket on port " << dataPort;
        return;
    }

    // Step 2 — join the NatNet multicast group on our local NIC
    // If localIP is "0.0.0.0" the kernel picks the default interface.
    // Pass the actual NIC IP (e.g. "10.0.0.1") to force the right interface.
    if (!_dataSocket.joinMulticast(multicastGroup, localIP)) {
        critical() << "OptiListener: Failed to join multicast group " << multicastGroup;
        return;
    }

    info() << "OptiListener: Listening on multicast " << multicastGroup
           << ":" << dataPort << " via " << localIP;
}

// ─────────────────────────────────────────────
//  disconnect()
// ─────────────────────────────────────────────
void OptiListener::disconnect()
{
    if (!_dataSocket.close()) {
        critical() << "OptiListener: Failed to close data socket";
    }
}

// ─────────────────────────────────────────────
//  update() — drain all pending packets
// ─────────────────────────────────────────────
void OptiListener::update()
{
    std::vector<std::byte> packet;
    while (_dataSocket.available()) {
        packet = _dataSocket.receive();
        if (!packet.empty()) {
            int16_t msgID;
            memcpy(&msgID, packet.data(), 2);
            // printf("[update] packet %zu bytes msgID=%d\n", packet.size(), (int)msgID);
            _last_data = unpack(reinterpret_cast<char*>(packet.data()));
        }
    }
}

// ─────────────────────────────────────────────
//  unpack() — parse raw NatNet binary into optitrack_data_t
// ─────────────────────────────────────────────
optitrack_data_t OptiListener::unpack(char* pData)
{
    int major = 3;
    int minor = 0;

    char* ptr = pData;
    optitrack_data_t tmpData;

    memcpy(&tmpData.messageID, ptr, 2); ptr += 2;
    memcpy(&tmpData.nBytes,    ptr, 2); ptr += 2;

    if (tmpData.messageID == 7) // FRAME OF MOCAP DATA
    {
        memcpy(&tmpData.frameNumber,  ptr, 4); ptr += 4;
        memcpy(&tmpData.nMarkerSets,  ptr, 4); ptr += 4;

        for (int i = 0; i < tmpData.nMarkerSets; i++) {
            optitrack_market_set_t tmpMarkerSet;
            strcpy(tmpMarkerSet.name, ptr);
            ptr += strlen(tmpMarkerSet.name) + 1;

            memcpy(&tmpMarkerSet.nMarkers, ptr, 4); ptr += 4;
            for (int j = 0; j < tmpMarkerSet.nMarkers; j++) {
                optitrack_marker_t m;
                memcpy(&m.posx, ptr, 4); ptr += 4;
                memcpy(&m.posy, ptr, 4); ptr += 4;
                memcpy(&m.posz, ptr, 4); ptr += 4;
                tmpMarkerSet.markers.push_back(m);
            }
            tmpData.markerSets.push_back(tmpMarkerSet);
        }

        memcpy(&tmpData.nOtherMarkers, ptr, 4); ptr += 4;
        for (int j = 0; j < tmpData.nOtherMarkers; j++) {
            optitrack_marker_t m;
            memcpy(&m.posx, ptr, 4); ptr += 4;
            memcpy(&m.posy, ptr, 4); ptr += 4;
            memcpy(&m.posz, ptr, 4); ptr += 4;
            tmpData.otherMarkers.push_back(m);
        }

        memcpy(&tmpData.nRigidBodies, ptr, 4); ptr += 4;
        for (unsigned int j = 0; j < tmpData.nRigidBodies; j++) {
            optitrack_rigibody_t rb;
            memcpy(&rb.ID, ptr, 4); ptr += 4;
            memcpy(&rb.x,  ptr, 4); ptr += 4;
            memcpy(&rb.y,  ptr, 4); ptr += 4;
            memcpy(&rb.z,  ptr, 4); ptr += 4;
            memcpy(&rb.qx, ptr, 4); ptr += 4;
            memcpy(&rb.qy, ptr, 4); ptr += 4;
            memcpy(&rb.qz, ptr, 4); ptr += 4;
            memcpy(&rb.qw, ptr, 4); ptr += 4;

            if (major >= 2) {
                memcpy(&rb.fError, ptr, 4); ptr += 4;
            }
            if (((major == 2) && (minor >= 6)) || (major > 2) || (major == 0)) {
                memcpy(&rb.params, ptr, 2); ptr += 2;
                rb.bTrackingValid = rb.params & 0x01;
            }
            tmpData.rigidBodies.push_back(rb);
        }

    } else if (tmpData.messageID == 5) {
        warning() << "OptiListener: Data Descriptions packet (ID=5) -- not parsed";
    } else if (tmpData.messageID == 2) {
        warning() << "OptiListener: Skeleton packet (ID=2) -- not parsed";
    } else if (tmpData.messageID == 1) {
        info() << "OptiListener: ServerInfo reply (ID=1)";
    } else {
        warning() << "OptiListener: Unrecognized packet type: " << tmpData.messageID;
    }

    return tmpData;
}