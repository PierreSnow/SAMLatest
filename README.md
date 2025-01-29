# SAM

_SAM_ (shorthand for _SmartArM_) is the control program underlying the operation of our robotic arm prototypes. This program is developed in C++ and cross-compiled on a desktop environment before being deployed on each prototype's embedded system.

For more information, you can check out related resources and links [here](LINKS.md).

## Overview

### Architecture

The source code of SAM is organized following this architecture:

  * `builddir` - Where Meson outputs temporary and executable files during compilation. Do not modify.
  * `doc` - Files related to documentation.
  * `meson` - Meson configuration files (see Meson documentation). Should only be modified when setting up the development environment.
  * `src` - The source code itself: everything that is compilable
    * `components` - Software interfaces for all of the robot's components
      * `external` - Components (mostly sensors) that are not fixed to the robot
      * `internal` - Parts of the robotic limb and components located inside the plastic shell
    * `control` - Control sub-programs. All files at the root of this folder define classes that inherit from `ThreadedLoop`.
      * `algo` - Generic control laws.
    * `sam` - The core of the SAM program
      * Namespace `SAM` - Loads all of the robot's components, by category
      * Class `SAManager` - Handles the startup procedure and main menu
    * `ui` - Components with which the user interacts
    * `utils` - Toolboxes, mainly for communication protocols and linear algebra
    * `ux` - Backbone of SAM's interactive features

The files at the project's root include:

  * `README.md` - The file that you are currently reading
  * `meson.build` - Compilation instructions for Meson to build the project
  * `S99sam` - Executable Bash script to call SAM automatically on robot startup. Should be copied to remote `/etc/init.d/` folder.

### Menus and sub-programs

When starting SAM from an external device connected to the robot through SSH, the command-line interface relies on menus to navigate the program's features. These features take the form of sub-programs, of two different types. On one hand, control sub-programs are used to drive the robot according to a given control law, by running a callback on a loop. On another hand, component sub-programs are used to configure and debug the devices connected to the robot, by reading and writing parameters.

Acting as the root of this CLI, the main menu appears on the terminal when the initialization phase is finished. It is filled with all the items that are (expected to be) available, depending on the components that were detected and properly loaded during the initialization phase. For example, the sub-program `Cybathlon` will not appear in the main menu if one of the corresponding prototype's actuators (elbow, wrist or Taska hand) is missing.

It is worth noting that the program does not actually detect the component itself, but instead detects the presence of a corresponding interface: a RoboClaw board with the correct ID, a USB dongle, a DAC… For example, the main menu will include an item for the Taska hand **even if no prosthetic hand is plugged in**, as long as the corresponding Taska dongle is found in `/dev/` and DAC1 is available.

### Main control sub-programs

In order to keep the main menu reasonably tidy, only a small subset of the control sub-programs is shown at its root. They correspond to the control sub-programs that are still in use with our current prototypes:

  * Cybathlon
  * Two demo controls for « Fête de la Science »
  * Compensation Cancellation Control driving pan-tilt drill
  * Training box
  * Read signals from ADC channels
  * Read quaternion outputs from BNO055 sensor

All the other control sub-programs (most of them being deprecated or not maintained anymore) are accessible through the dedicated sub-menu `misc`.



## Setting up the development environment

_Follow the guide [here](https://gitlab.isir.upmc.fr/team-sam/SAM-Lite/-/tree/main?ref_type=heads#setting-up-the-development-environment)_



## Roadmap

* Implement generic driver "kTechActuator" 
  * Header file .h
  * Source file .cpp
  nombre de pas buyiding 
  nombre de deg OK
  stop and no bloqué
  position control 
  réinitialiser encodeur 
  set parameter technical(résolution de l'encodeur) Ok 
  pid parameret
  pointer 理解OK
  torque control 



* Implement specific interface for MG4005
  * Header file .h
  * Source file .cpps
* Add instance of this actuator to robot components, in "Joints"
  * sam.h + sam.cpp
  * samanager.cpp fill_menus()

### Variables

  * cobId = motorId + 0x140
  * canSocket can be common to multiple motors, so store it as static variable and bind only once
  * Regroup reduc + incsPerDeg                OK it has been validated
  * tenthRev counts the (integer) number of full revolutions

### Current features

  * Set velocity: needs to be validated       OK it has been validated
  * Read position                             OK it has been validated
  * Reset encoder: needs to be validated      OK it has been validated

### Additional features

  * Set torque (impedance/admittance control)
  * Embedded PID only works with discrete motor goals ("step")


### 我的学习笔记learing C++

关于文件中指针的学习
robot_ is a reference of pointr

robot_ is a pointer to a compenents objective 

robot_ -> joints 
 you can not use robot.joints 


 std::unique_ptr<KtechActuator> elbow_flexion_Ktech; 定义指向KtechActuator的指针

 然后可以向这样定义控制程序
 robot_->joints.wrist_flexion->set_velocity_safe(flexVel);
 指针robot_指向component里的joints类中的wrist_flexion指针
 
 指针wrist_flexion指向Actuator中的set_velocity_safe


can 的4个文件被我放在ktech说明的文件夹里


Ktech电机代码
	实现Set_param_technical
  首先创建一个 classe générique KtechActuator.cpp/.h文件  
  然后为不同型号的电机创建不同的classe spécifique 比如KtechMG型号
  创建这个类的时候要继承classe générique. 然后修改set params techanical中的
  所有的变量都在classe génerique中定义，无需在子类中定义
  在子类中直接调用函数，输入想要的值 比如set_params_technical(incs_per_deg);


接下来要干的事情: 
  新电脑vscode同步一下 OK
  完善一下MG4005V2，mesonbuild 等等 OK
  记录所有的步骤到记事本 OK
    1. 修改meson build 
    2. sam.cpp
    3. sam.h
    4. sammanager.cpp
  在实验平台上测试一下MG4005v2
  加入速度功能MG4005v2
  再创建一个最大电机的类



类中的虚函数，类的继承和指针，三者有很强的联系
虚函数只能借助于指针或者引用来达到多态的效果。

这句话的意思是创建一个KtechMG4005v2类型的指针elbow_flexion_KtechMG4005v2
std::unique_ptr<KtechMG4005v2> elbow_flexion_KtechMG4005v2;
然后在cpp文件中创建这个类的对象elbow_flexion_KtechMG4005v2，使得指针直接指向这个对象
elbow_flexion_KtechMG4005v2 = Components::make_component<KtechMG4005v2>("elbow_flexion_KtechMG4005v2");


