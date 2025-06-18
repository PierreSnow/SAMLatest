#include "test_nonbackdrivable.h"
#include "utils/check_ptr.h"
#include <eigen3/Eigen/Geometry>
#include "algo/lawimu2dof.h"
#include <fstream>  

#include <termios.h>
#include <unistd.h>
#include <fcntl.h>


int kbhit(void)
{
    struct termios oldt, newt;
    int ch;
    int oldf;

    tcgetattr(STDIN_FILENO, &oldt);
    newt = oldt;
    newt.c_lflag &= ~(ICANON | ECHO);  // 禁用缓冲和回显
    tcsetattr(STDIN_FILENO, TCSANOW, &newt);
    oldf = fcntl(STDIN_FILENO, F_GETFL, 0);
    fcntl(STDIN_FILENO, F_SETFL, oldf | O_NONBLOCK);  // 非阻塞读取

    ch = getchar();

    tcsetattr(STDIN_FILENO, TCSANOW, &oldt);  // 恢复终端设置
    fcntl(STDIN_FILENO, F_SETFL, oldf);

    if (ch != EOF)
    {
        ungetc(ch, stdin);
        return 1;
    }

    return 0;
}
    

TestNonBackdrivable::TestNonBackdrivable(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("Test NonBackdrivable", 0.02)
    , robot_(robot)
{
    _menu->set_code("testNonbackdrivable");
    _menu->set_description("testNonbackdrivable");

}


TestNonBackdrivable::~TestNonBackdrivable()
{
    stop_and_join();

}

void TestNonBackdrivable::loop(double dt, clock::time_point time)
{

    //static bool k_is_holding = false;
    //if (kbhit()) {
        //char key = getchar();
        //if ((key == 'k' || key == 'K')) {
            //if (!k_is_holding) {
                // 第一次按住K，执行命令
                //robot_->joints.elbow_flexion_KtechMG4010i10->set_current(100);
                //k_is_holding = true;
            //}
        //}
    //} else {
        // 没有检测到按键，说明松开了，重置状态
        //k_is_holding = false;
        //robot_->joints.elbow_flexion_KtechMG4010i10->set_current(0);
    //}

    //robot_->joints.elbow_flexion->set_encoder_position(0);  // 停止电机
    robot_->joints.elbow_flexion->set_encoder_position(0);
 
    //std::cout << "Position: " << std::endl;     
  
    //usleep(10000);  // 每10ms检查一次按键状态
}
