project(control CXX)

set(SOURCES
    # cmake-format: sortable
    algo/lawimu_wrist.cpp
    algo/lawjacobian.cpp
    algo/lawopti.cpp
    algo/lawimu_we.cpp
    algo/myocontrol.cpp
    compensation_imu.cpp
    compensation_optitrack.cpp
    cybathlon.cpp
    demo.cpp
    demo_imu.cpp
    jf_opti.cpp
    jfoptiorientation.cpp
    matlab_receiver.cpp
    matlab_optimization.cpp
    read_adc.cpp
    remote_computer_control.cpp
    recorddata.cpp
    voluntary_control.cpp
    pushbuttons.cpp
    myo_2electrodes.cpp
    controle_bretelles.cpp
    test.cpp
    hololens.cpp)

add_library(control ${SOURCES})

target_link_libraries(control stdc++fs)
