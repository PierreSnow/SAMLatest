#ifndef OPTITRACK_LISTENER_H
#define OPTITRACK_LISTENER_H

#include "utils/socket.h"
#include <cstdint>
#include <string>
#include <unistd.h>
#include <vector>

// ─────────────────────────────────────────────
//  NatNet protocol constants
// ─────────────────────────────────────────────
#define NATNET_CMD_PORT         1510
#define NATNET_DATA_PORT        1511
#define NATNET_MULTICAST_ADDR   "239.255.42.99"  // NatNet default multicast group

// ─────────────────────────────────────────────
//  Data structures (unchanged)
// ─────────────────────────────────────────────
typedef struct {
    float posx, posy, posz;
} optitrack_marker_t;

typedef struct {
    char name[256];
    int nMarkers;
    std::vector<optitrack_marker_t> markers;
} optitrack_market_set_t;

typedef struct {
    int   ID;
    float x, y, z;
    float qx, qy, qz, qw;
    float fError;
    bool  bTrackingValid;
    short params;
} optitrack_rigibody_t;

typedef struct {
    int skeletonID;
    unsigned int nRigidBodies;
    std::vector<optitrack_rigibody_t> rigidBodies;
} optitrack_skeleton_t;

typedef struct {
    int   ID, modelID, markerID;
    float x, y, z, size;
    bool  bOccluded, bPCSolved, bModelSolved;
    bool  bHasModel, bUnlabeled, bActiveMarker;
    float residual;
    short params;
} optitrack_labeled_marker_t;

typedef struct {
    int ID, nChannels, nFrames;
} optitrack_force_plate_t;

typedef struct {} optitrack_device_data_t;

typedef struct {
    int16_t  messageID;
    int16_t  nBytes;
    int32_t  frameNumber;
    int32_t  nMarkerSets;
    std::vector<optitrack_market_set_t>     markerSets;
    int      nOtherMarkers;
    std::vector<optitrack_marker_t>         otherMarkers;
    unsigned int nRigidBodies;
    std::vector<optitrack_rigibody_t>       rigidBodies;
    int      nSkeletons;
    std::vector<optitrack_skeleton_t>       skeletons;
    int      nLabeledMarkers;
    std::vector<optitrack_labeled_marker_t> labeledMarkers;
    int      nForcePlates;
    std::vector<optitrack_force_plate_t>    forcePlates;
    int      nDevices;
    std::vector<optitrack_device_data_t>    devicesData;

    float        softwareLatency;
    unsigned int timecode, timecodeSub;
    char         szTimecode[128];
    double       timestamp;
    float        fTemp;

    uint64_t cameraMidExposureTimestamp;
    uint64_t cameraDataReceivedTimestamp;
    uint64_t transmitTimestamp;

    bool  bIsRecording, bTrackedModelsChanged;
    short params;
    int   eod;
} optitrack_data_t;


// ─────────────────────────────────────────────
//  OptiListener — Multicast mode
//
//  In Motive: Edit → Settings → Streaming
//    Transmission Type : Multicast
//    Multicast Interface: 239.255.42.99  (or leave default)
//    Broadcast Frame Data: ON
//
//  Usage:
//    OptiListener ot;
//    ot.begin("10.0.0.79",        // Motive PC IP (used for cmd socket)
//             "10.0.0.1");        // Local NIC IP  (used to join multicast)
//    while (true) {
//        ot.update();
//        auto data = ot.get_last_data();
//    }
//    ot.disconnect();
// ─────────────────────────────────────────────
class OptiListener {
public:
    OptiListener();
    ~OptiListener();

    // multicastGroup defaults to NatNet standard "239.255.42.99".
    // Check Motive → Streaming panel to confirm the actual address.
    void begin(const std::string& motiveIP,
               const std::string& localIP,
               int  dataPort      = NATNET_DATA_PORT,
               const std::string& multicastGroup = NATNET_MULTICAST_ADDR);

    void disconnect();
    void update();

    optitrack_data_t get_last_data() { return _last_data; }

private:
    optitrack_data_t unpack(char* pData);
    optitrack_data_t _last_data;

    Socket _dataSocket;   // joins multicast group, receives frames
};

#endif // OPTITRACK_LISTENER_H