project(
    'sam3',
    ['c','cpp'],
    version : '1.0.0',
    default_options : ['cpp_std=c++17']
)

sam_public_headers = include_directories(['src'])

sam_src = [
    'src/main.cpp',
    'src/components/external/myoband/myoLinux/gattclient.cpp',
    'src/components/external/myoband/myoLinux/myoclient.cpp',
    'src/components/external/myoband/myoLinux/serial.cpp',
    'src/components/external/myoband/myoband.cpp',
    'src/components/external/ngimu/Osc99/OscAddress.c',
    'src/components/external/ngimu/Osc99/OscBundle.cpp',
    'src/components/external/ngimu/Osc99/OscCommon.c',
    'src/components/external/ngimu/Osc99/OscError.c',
    'src/components/external/ngimu/Osc99/OscMessage.cpp',
    'src/components/external/ngimu/Osc99/OscPacket.cpp',
    'src/components/external/ngimu/Osc99/OscSlip.cpp',
    'src/components/external/ngimu/wifi/osc/OscReceivedElements.cpp',
    'src/components/external/ngimu/wifi/osc/OscTypes.cpp',
    'src/components/external/ngimu/ngimu.cpp',
    'src/components/external/ngimu/wifi/ngimu_wifi.cpp',
    'src/components/external/optitrack/optitrack_listener.cpp',
    'src/components/external/vive/viveListener.cpp',
    'src/components/external/ximu/ximu.cpp',
    'src/components/internal/actuators/lktech/LKTechActuator.cpp',
    'src/components/internal/actuators/lktech/LKTechWithBrake.cpp',
    'src/components/internal/actuators/lktech/MG4005Wrist.cpp',
    'src/components/internal/actuators/lktech/MG4010Elbow.cpp',
    'src/components/internal/actuators/lktech/MG4010Shoulder.cpp',
    'src/components/internal/actuators/lktech/MG4010Test.cpp',



    'src/components/internal/adc/adafruit_ads1115.cpp',
    'src/components/internal/dac/mcp4728.cpp',
    'src/components/internal/gpio/gpio.cpp',
    'src/components/internal/hand/quantum_hand.cpp',
    'src/components/internal/hand/touch_bionics_hand.cpp',
    'src/components/internal/hand/taska_hand.cpp',
    'src/components/internal/hand/rsl_hand.cpp',
    'src/components/internal/imu/bno055.cpp',

    'src/control/sensortest/testAdc.cpp',
    'src/control/sensortest/testBno.cpp',
    'src/control/sensortest/testNgimuWifi.cpp',

    'src/control/CEAC_3Dof.cpp',
    'src/control/Remote_3Dof.cpp',
    'src/control/CEAC_2Dof.cpp',
    'src/control/Remote_2Dof.cpp',
    'src/control/algo/lawCEAC.cpp',
    'src/control/algo/lawEMG.cpp',
    'src/control/algo/lawEMG2.cpp',

    'src/sam/sam.cpp',
    'src/sam/samanager.cpp',
    'src/sam/system_monitor.cpp',
    'src/ui/menu/menu_console.cpp',
    'src/ui/menu/menu_frontend.cpp',
    'src/ui/menu/menu_mqtt.cpp',
    'src/ui/sound/buzzer.cpp',
    'src/ui/visual/ledstrip.cpp',
    'src/utils/canopen/factory.cpp',
    'src/utils/canopen/socket.cpp',
    'src/utils/canopen/message.cpp',
    'src/utils/canopen/sdo.cpp',
    'src/utils/canopen/nmt.cpp',
    'src/utils/interfaces/menu_user.cpp',
    'src/utils/interfaces/mqtt_user.cpp',
    'src/utils/log/logger.cpp',
    'src/utils/log/safe_stream.cpp',
    'src/utils/monitoring/abstract_monitor.cpp',
    'src/utils/monitoring/cpu_freq_monitor.cpp',
    'src/utils/monitoring/cpu_load_monitor.cpp',
    'src/utils/monitoring/cpu_temp_monitor.cpp',
    'src/utils/monitoring/vc_based_monitor.cpp',
    'src/utils/named_object.cpp',
    'src/utils/param.cpp',
    'src/utils/serial_port.cpp',
    'src/utils/socket.cpp',
    'src/utils/threaded_loop.cpp',
    'src/utils/watchdog.cpp',
    'src/utils/worker.cpp',
    'src/ux/menu/menu_backend.cpp',
    'src/ux/menu/menu_broker.cpp',
    'src/ux/menu/menu_item.cpp',
    'src/ux/mosquittopp/client.cpp',
    'src/ux/mosquittopp/connect_factory.cpp',
    'src/ux/mosquittopp/connect_helper.cpp',
    'src/ux/mosquittopp/message.cpp',
    'src/ux/mosquittopp/subscription_factory.cpp',
    'src/ux/mosquittopp/subscription.cpp',
]

i2c_dep = declare_dependency(link_args : ['-li2c'])
eposcmd_dep = declare_dependency(link_args : ['-lEposCmd'])
mosquitto_dep = declare_dependency(link_args : ['-lmosquitto'])
bcm2835_dep = declare_dependency(link_args : ['-lbcm2835'])
vc_dep = declare_dependency(link_args : ['-lvcos', '-lvchiq_arm', '-lvchostif'])
cppfs_dep = declare_dependency(link_args: ['-lstdc++fs'])
thread_dep = dependency('threads')

add_project_arguments('-DMOSQUITTO_SERVER_IP="127.0.0.1"', language : 'cpp')
add_project_arguments('-DMOSQUITTO_SERVER_PORT=1883', language : 'cpp')
add_project_arguments('-DDEFAULT_CPU_CORE=2', language : 'cpp')
add_project_arguments('-DDEFAULT_THREAD_PRIO=20', language : 'cpp')

executable('sam3',
    sam_src,
    include_directories : sam_public_headers,
    dependencies : [bcm2835_dep, cppfs_dep, eposcmd_dep, i2c_dep, mosquitto_dep, thread_dep, vc_dep],
)
