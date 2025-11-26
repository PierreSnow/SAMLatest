//
// Created by apolline on 1/10/25.
//

#include "ngimu_wifi.h"
#include "utils/check_ptr.h"
#include "utils/log/log.h"
#include <fcntl.h>
#include <unistd.h>

NGIMU_WIFI::NGIMU_WIFI(std::string filename, const char* DEST_IP, int PORT, int level)
    : ThreadedLoop(filename, 0.02)  // Loop period of 0.02s = 50Hz
{
    if((sockfd = socket(AF_INET, SOCK_DGRAM,0))<0){
        throw std::runtime_error("UDP server creation failed");
    }

    port_ = PORT;
    dest_ip_ = DEST_IP;

    //_menu->set_code("ngimu");
    //_menu->set_description("Example: read data from imu wireless");

    std::cout << PORT << std::endl;

    set_loglevel(level);
    init();
    start();
}

NGIMU_WIFI::~NGIMU_WIFI()
{
    shutdown(sockfd, 0);
    stop_and_join();
    close(sockfd);
}

int NGIMU_WIFI::set_loglevel(int i)
{
    loglevel = i;
    return 0;
}

void NGIMU_WIFI::init()
{
    startTime_ = clock::now();
    memset(&localAddr, 0, sizeof(localAddr));
    localAddr.sin_family = AF_INET;
    localAddr.sin_port = htons(port_);
    localAddr.sin_addr.s_addr = inet_addr(dest_ip_);

    if(bind(sockfd, (sockaddr*)&localAddr, sizeof(localAddr)) < 0){
        close(sockfd);
        throw std::runtime_error("Erreur liaison socket");
    }
}

bool NGIMU_WIFI::get_quat(float* q)
{
    std::lock_guard scoped_lock(_mutex); //will be freed on function exit
    // std::cout << "Received /quaternion: [" << imudata_quat[3] << ", " << imudata_quat[2] << ", " << imudata_quat[1] << ", " << imudata_quat[0] << "]\n";
    //access data
    q[0] = imudata_quat[0];
    q[1] = imudata_quat[1];
    q[2] = imudata_quat[2];
    q[3] = imudata_quat[3];

    return true;
}

bool NGIMU_WIFI::get_acc(float* a)
{
    std::lock_guard scoped_lock(_mutex); //will be freed on function exit

    //access data
    a[0] = imudata_acc[0];
    a[1] = imudata_acc[1];
    a[2] = imudata_acc[2];

    return true;
}

bool NGIMU_WIFI::get_acc_filtred(float* a, float fc, float dt)
{
    std::lock_guard scoped_lock(_mutex); //will be freed on function exit
    float alpha = dt / ((1/(2*3.1416*fc))+dt);
    a_f[0] = alpha * imudata_acc_l[0] + (1.0 - alpha) * a_f[0];
    a_f[1] = alpha * imudata_acc_l[1] + (1.0 - alpha) * a_f[1];
    a_f[2] = alpha * imudata_acc_l[2] + (1.0 - alpha) * a_f[2];

    //access data
    a[0] = a_f[0];
    a[1] = a_f[1];
    a[2] = a_f[2];

    return true;
}

bool NGIMU_WIFI::get_acc_filtred2(float* a)
{
    std::lock_guard scoped_lock(_mutex); //will be freed on function exit

    float x_pred = a_f[0];
	float y_pred = a_f[1];
	float z_pred = a_f[2];

	float P_pred = P + Q;
	float K = P_pred / (P_pred + R);
	P = (1 - K) * P_pred;

    a_f[0] = x_pred + K * (imudata_acc_l[0] - x_pred);
    a_f[1] = y_pred + K * (imudata_acc_l[1] - y_pred);
    a_f[2] = z_pred + K * (imudata_acc_l[2] - z_pred);

    //access data
    a[0] = a_f[0];
    a[1] = a_f[1];
    a[2] = a_f[2];

    return true;
}

void NGIMU_WIFI::set_R(float r)
{
    std::lock_guard scoped_lock(_mutex); //will be freed on function exit
    R = r;
}

void NGIMU_WIFI::set_Q(float q)
{
    std::lock_guard scoped_lock(_mutex); //will be freed on function exit
    Q = q;
}

bool NGIMU_WIFI::get_acc_l(float* a)
{
    std::lock_guard scoped_lock(_mutex); //will be freed on function exit

    //access data
    a[0] = imudata_acc_l[0];
    a[1] = imudata_acc_l[1];
    a[2] = imudata_acc_l[2];

    return true;
}

bool NGIMU_WIFI::get_gyro(float* g)
{
    std::lock_guard scoped_lock(_mutex); //will be freed on function exit

    //access data
    g[0] = imudata_gyro[0];
    g[1] = imudata_gyro[1];
    g[2] = imudata_gyro[2];

    return true;
}

bool NGIMU_WIFI::get_mag(float* m)
{
    std::lock_guard scoped_lock(_mutex); //will be freed on function exit

    //access data
    m[0] = imudata_mag[0];
    m[1] = imudata_mag[1];
    m[2] = imudata_mag[2];

    return true;
}

bool NGIMU_WIFI::get_baro(float* b)
{
    std::lock_guard scoped_lock(_mutex); //will be freed on function exit

    //access data
    b[0] = imudata_baro;

    return true;
}

bool NGIMU_WIFI::get_euler(float* e)
{
    std::lock_guard scoped_lock(_mutex); //will be freed on function exit

    //access data
    e[0] = imudata_euler[0]-euler_ref_[0];
    e[1] = imudata_euler[1]-euler_ref_[1];
    e[2] = imudata_euler[2]-euler_ref_[2];

    return true;
}

void NGIMU_WIFI::parseMessage(const osc::ReceivedMessage& message)
{
    try {
        if (std::strcmp(message.AddressPattern(), "/quaternion")==0) {
            osc::ReceivedMessageArgumentStream args = message.ArgumentStream();
            args >> imudata_quat[0] >> imudata_quat[1] >> imudata_quat[2] >> imudata_quat[3] >> osc::EndMessage;
            // std::cout <<port_<< "Received /quaternion: [" << imudata_quat[3] << ", " << imudata_quat[2] << ", " << imudata_quat[1] << ", " << imudata_quat[0] << "]\n";
        }
        else if (std::strcmp(message.AddressPattern(), "/sensors")==0) {
            osc::ReceivedMessageArgumentStream args = message.ArgumentStream();
            args >> imudata_gyro[0] >> imudata_gyro[1] >> imudata_gyro[2] >> imudata_acc[0] >> imudata_acc[1] >> imudata_acc[2] >> imudata_mag[0] >> imudata_mag[1] >> imudata_mag[2] >> imudata_baro >> osc::EndMessage;
            //std::cout << "Received /sensors: [" << imudata_gyro[0] << ", " << imudata_gyro[1] << ", " << imudata_gyro[2] << ", " << imudata_acc[0] << ", " << imudata_acc[1] << ", " << imudata_acc[2] << ", " << imudata_mag[0] << ", " << imudata_mag[1] << ", " << imudata_mag[2] << ", " << imudata_baro << "]\n";
        }
        else if (std::strcmp(message.AddressPattern(), "/linear")==0) {
            osc::ReceivedMessageArgumentStream args = message.ArgumentStream();
            args >> imudata_acc_l[0] >> imudata_acc_l[1] >> imudata_acc_l[2] >> osc::EndMessage;
            //std::cout << "Received /sensors: [" << imudata_gyro[0] << ", " << imudata_gyro[1] << ", " << imudata_gyro[2] << ", " << imudata_acc[0] << ", " << imudata_acc[1] << ", " << imudata_acc[2] << ", " << imudata_mag[0] << ", " << imudata_mag[1] << ", " << imudata_mag[2] << ", " << imudata_baro << "]\n";
        }
        else if (std::strcmp(message.AddressPattern(), "/euler")==0) {
            osc::ReceivedMessageArgumentStream args = message.ArgumentStream();
            args >> imudata_euler[0] >> imudata_euler[1] >> imudata_euler[2] >> osc::EndMessage;
            //std::cout << "Received /sensors: [" << imudata_euler[0] << ", " << imudata_euler[1] << "]\n";
        }
        else {
            //std::cout << "Received unknown OSC message: " << message.AddressPattern() << "\n";
        }
    } catch (const osc::Exception& e) {
        std::cerr << "Error processing OSC message: " << e.what() << "\n";
    }
}

void NGIMU_WIFI::loop(double dt, clock::time_point time)
{
    ssize_t bytes_received = recvfrom(sockfd, buffer, sizeof(buffer) - 1, 0, (sockaddr*)&sender_address, &sender_address_len);

    if (bytes_received > 0) {
        buffer[bytes_received] = '\0';

        try {
            // Parse the OSC packet
            osc::ReceivedPacket packet(buffer, bytes_received);
            if (packet.IsBundle()) {
                osc::ReceivedBundle bundle(packet);
                for (auto element = bundle.ElementsBegin(); element != bundle.ElementsEnd(); ++element) {
					if (element->IsBundle()) {
                    	osc::ReceivedBundle sub_bundle(*element);
                        for (auto sub_element = sub_bundle.ElementsBegin(); sub_element != sub_bundle.ElementsEnd(); ++sub_element) {
                        	osc::ReceivedMessage message(*sub_element);
                            parseMessage(message);
                        }
                    } else {
                  		parseMessage(osc::ReceivedMessage(*element));}
                	}
            } else {
                osc::ReceivedMessage message(packet);
                parseMessage(message);
            }
        } catch (const osc::Exception& e) {
            std::cerr << "Error parsing OSC message: " << e.what() << "\n";
        }
    } else {
        std::cerr << "Error receiving data\n";
    }
}


/////////////////////////////////////
///////// NEW OWN FUNCTIONS /////////
/////////////////////////////////////

static inline float rad2deg(float r){ return r * 180.0f / M_PI; }
static inline double clamp(double v, double lo, double hi){
    return v < lo ? lo : (v > hi ? hi : v);
}
static inline void quat_norm(float& w, float& x, float& y, float& z){
    float n = std::sqrt(w*w + x*x + y*y + z*z);
    if (n == 0){ w=1; x=y=z=0; return; }
    w/=n; x/=n; y/=n; z/=n;
}
static inline void quat_conj(const float q[4], float qc[4]){
    qc[0]= q[0]; qc[1]=-q[1]; qc[2]=-q[2]; qc[3]=-q[3];
}
static inline void quat_mul(const float a[4], const float b[4], float out[4]){
    out[0]=a[0]*b[0]-a[1]*b[1]-a[2]*b[2]-a[3]*b[3];
    out[1]=a[0]*b[1]+a[1]*b[0]+a[2]*b[3]-a[3]*b[2];
    out[2]=a[0]*b[2]-a[1]*b[3]+a[2]*b[0]+a[3]*b[1];
    out[3]=a[0]*b[3]+a[1]*b[2]-a[2]*b[1]+a[3]*b[0];
}

void NGIMU_WIFI::tare()
{
    float q[4]; get_quat(q);                 // (w,x,y,z)
    quat_norm(q[0], q[1], q[2], q[3]);
    quat_conj(q, q0_inv_);                   // Inverses (bei Einheitsquat = Konjugiertes)
    // Store current Euler angles as reference
    euler_ref_[0] = imudata_euler[0];
    euler_ref_[1] = imudata_euler[1]; 
    euler_ref_[2] = imudata_euler[2];
    zero_set_ = true;
}

void NGIMU_WIFI::getQuatZeroed(float* quat_rel)
{
    float q[4]; get_quat(q);
    quat_norm(q[0], q[1], q[2], q[3]);
    // if (!zero_set_) {                        // vor tare(): einfach normiertes aktuelles q
    //     quat_rel[0]=q[0]; quat_rel[1]=q[1]; quat_rel[2]=q[2]; quat_rel[3]=q[3];
    //     return;
    // }
    // Relatives Quaternion: q_rel = q0_inv ⊗ q
    quat_mul(q0_inv_, q, quat_rel);
}

void NGIMU_WIFI::getEulerZYXZeroed(float* euler) // roll, pitch, yaw in deg
{
    float q[4]; getQuatZeroed(q);
    float w=q[0], x=q[1], y=q[2], z=q[3];
    // ZYX
    float sinr_cosp = 2*(w*x + y*z);
    float cosr_cosp = 1 - 2*(x*x + y*y);
    float ax = std::atan2(sinr_cosp, cosr_cosp);

    float sinp = 2*(w*y - z*x);
    float ay = std::asin(clamp(sinp, -1.0f, 1.0f));

    float siny_cosp = 2*(w*z + x*y);
    float cosy_cosp = 1 - 2*(y*y + z*z);
    float az = std::atan2(siny_cosp, cosy_cosp);

    euler[0] = rad2deg(ax);
    euler[1] = rad2deg(ay);
    euler[2] = rad2deg(az);
}

static inline float twistAxisDeg(float w, float axisComp){
    float n = std::sqrt(w*w + axisComp*axisComp);
    if (n == 0.0) return 0.0;
    w       /= n;
    axisComp/= n;
    float ang = 2.0 * std::atan2(axisComp, w);   // (-pi,pi]
    float deg = rad2deg(ang);
    //if (deg < 0.0) deg += 360.0;
    return deg;
}

void NGIMU_WIFI::getXYZanglesZeroed(float* angles)
{
    float q[4]; getQuatZeroed(q);          // q = (w,x,y,z)
    float w=q[0], x=q[1], y=q[2], z=q[3];

    // Enforce canonical sign to reduce flips (q and -q are same rotation)
    if (w < 0){ w=-w; x=-x; y=-y; z=-z; }

    // Twist about each body axis (swing–twist per axis, independent extractions)
    angles[0] = twistAxisDeg(w, x);  // X
    angles[1] = twistAxisDeg(w, y);  // Y
    angles[2] = twistAxisDeg(w, z);  // Z
}