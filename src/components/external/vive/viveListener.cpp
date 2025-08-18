#include "viveListener.h"
#include "utils/log/log.h"
#include <inttypes.h>
#include <iostream>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

ViveListener::ViveListener()
{
}

ViveListener::~ViveListener()
{
    if(!_socket.close()) {
        critical() << "ViveListener: Failed to close socket";
    }
}

void ViveListener::begin(int port)
{
    if (!_socket.bind("0.0.0.0", port)) {
        critical() << "ViveListener: Failed to bind socket";
    }
}

void ViveListener::update()
{
    std::vector<std::byte> packet;
    while (_socket.available()) {
        packet = _socket.receive();
        _last_data = unpack(reinterpret_cast<char*>(packet.data()));
    }
}

VIVE_data_t ViveListener::unpack(char* pData)
{
    char* ptr = pData;
    VIVE_data_t tmpData;

    // Next 4 Bytes is the frame number
    tmpData.frameNumber = 0;
    memcpy(&tmpData.frameNumber, ptr, 4);
    ptr += 4;

    // Loop through rigidbodies
    tmpData.nTrackers = 0;
    memcpy(&tmpData.nTrackers, ptr, 4);
    ptr += 4;
    for (unsigned int j = 0; j < tmpData.nTrackers; j++) {
        ViveTracker_t tmpTracker;
        // Rigid body position and orientation
        tmpTracker.ID = 0;
        memcpy(&tmpTracker.ID, ptr, 4);
        ptr += 4;
        tmpTracker.x = 0.0f;
        memcpy(&tmpTracker.x, ptr, 4);
        ptr += 4;
        tmpTracker.y = 0.0f;
        memcpy(&tmpTracker.y, ptr, 4);
        ptr += 4;
        tmpTracker.z = 0.0f;
        memcpy(&tmpTracker.z, ptr, 4);
        ptr += 4;
        tmpTracker.qx = 0;
        memcpy(&tmpTracker.qx, ptr, 4);
        ptr += 4;
        tmpTracker.qy = 0;
        memcpy(&tmpTracker.qy, ptr, 4);
        ptr += 4;
        tmpTracker.qz = 0;
        memcpy(&tmpTracker.qz, ptr, 4);
        ptr += 4;
        tmpTracker.qw = 0;
        memcpy(&tmpTracker.qw, ptr, 4);
        ptr += 4;

        tmpData.trackers.push_back(tmpTracker);
    }

    tmpData.timestamp = 0.;
    memcpy(&tmpData.timestamp, ptr, 8);

    return tmpData;
}
