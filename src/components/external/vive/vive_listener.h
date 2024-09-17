#ifndef VIVE_LISTENER_H
#define VIVE_LISTENER_H

#include "utils/socket.h"
#include <cstdint>
#include <unistd.h>
#include <vector>

typedef struct {
    float posx;
    float posy;
    float posz;
} VIVE_marker_t;

typedef struct {
    char name[256];
    int nMarkers;
    std::vector<VIVE_marker_t> markers;
} vive_market_set_t;

typedef struct {
    int ID;
    float x;
    float y;
    float z;
    float qx;
    float qy;
    float qz;
    float qw;
    float fError; // Version >= 2
    bool bTrackingValid; // Version >= 2.6
    short params; // Version >= 2.6
} vive_rigibody_t;

// Skeletons (NatNet version 2.1 and later)
typedef struct {
    int skeletonID;
    unsigned int nRigidBodies;
    std::vector<vive_rigibody_t> rigidBodies;
} vive_skeleton_t;

// labeled markers (NatNet version 2.3 and later)
typedef struct {
    int ID;
    int modelID, markerID;
    float x;
    float y;
    float z;
    float size;

    // Version >= 2.6
    bool bOccluded;
    bool bPCSolved;
    bool bModelSolved;

    // Version >= 3
    bool bHasModel;
    bool bUnlabeled;
    bool bActiveMarker;
    float residual;

    short params;
} vive_labeled_marker_t;

// Force Plate data (NatNet version 2.9 and later)
typedef struct {
    int ID;
    int nChannels;
    int nFrames;
} vive_force_plate_t;

// Device data (NatNet version 3.0 and later)
typedef struct {
} vive_device_data_t;

typedef struct {
    int16_t messageID;
    int16_t nBytes;
    int32_t frameNumber;
    int32_t nMarkerSets;
    std::vector<vive_market_set_t> markerSets;
    int nOtherMarkers;
    std::vector<vive_marker_t> otherMarkers;
    unsigned int nRigidBodies;
    std::vector<vive_rigibody_t> rigidBodies;
    int nSkeletons;
    std::vector<vive_skeleton_t> skeletons;
    int nLabeledMarkers;
    std::vector<vive_labeled_marker_t> labeledMarkers;
    int nForcePlates;
    std::vector<vive_force_plate_t> forcePlates;
    int nDevices;
    std::vector<vive_device_data_t> devicesData;

    float softwareLatency;

    unsigned int timecode;
    unsigned int timecodeSub;
    char szTimecode[128];
    double timestamp;
    float fTemp;

    uint64_t cameraMidExposureTimestamp;
    uint64_t cameraDataReceivedTimestamp;
    uint64_t transmitTimestamp;

    bool bIsRecording;
    bool bTrackedModelsChanged;

    short params;
    int eod;
} vive_data_t;

class VIVEListener {
public:
    VIVEListener();
    ~VIVEListener();
    void begin(int port = 1511);

    void update();
    vive_data_t get_last_data() { return _last_data; }

private:
    vive_data_t unpack(char* pData);
    vive_data_t _last_data;

    Socket _socket;
};

#endif // vive_LISTENER_H
