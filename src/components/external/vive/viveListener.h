#ifndef VIVE_LISTENER_H
#define VIVE_LISTENER_H

#include "utils/socket.h"
#include <cstdint>
#include <unistd.h>
#include <vector>

typedef struct {
    int ID;
    float x;
    float y;
    float z;
    float qx;
    float qy;
    float qz;
    float qw;
} ViveTracker_t;

typedef struct {
    int32_t frameNumber;
    unsigned int nTrackers;
    std::vector<ViveTracker_t> trackers;
    double timestamp;
} VIVE_data_t;

class ViveListener {
public:
    ViveListener();
    ~ViveListener();
    void begin(int port = 5005);

    void update();
    VIVE_data_t get_last_data() { return _last_data; }

private:
    VIVE_data_t unpack(char* pData);
    VIVE_data_t _last_data;

    Socket _socket;
};

#endif // VIVE_LISTENER_H
