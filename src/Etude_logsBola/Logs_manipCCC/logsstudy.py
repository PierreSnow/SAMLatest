import numpy as np
import matplotlib
matplotlib.use('TkAgg')
import matplotlib.pyplot as plt

#logCCC = np.loadtxt("/home/boladji/code/SAM/src/Etude_logsBola/Logs_manipCCC/CCC_logs_2.txt",dtype=float, delimiter=None)
logMYO = np.loadtxt("/home/boladji/Bureau/EXP1_MYO_logs_1.txt",dtype=float, delimiter=None)

def showMYOlogs(logMYO):

    #================= Features extraction ==============================
    time = logMYO[:,0]

    # Kinematic features
    pronoSup_position,flexExt_position = logMYO[:,1],logMYO[:,2]
    pronoSup_velocity, flexExt_velocity = logMYO[:,3], logMYO[:,4]

    # Button activation
    leftButton, rightButton = logMYO[:,5],logMYO[:,6]
    topButton, bottomButton = logMYO[:,7],logMYO[:,8]

    # Optitrack Data
    # Position data are in x,y,z order and quaternion are qw,qx,qy,qz
    prothesis_position = logMYO[:,9:11]
    prothesis_quaternion = logMYO[:,12:15]

    shoulder_position = logMYO[:,16:18]
    shoulder_quaternion = logMYO[:,19:22]

    elbow_position = logMYO[:,23:25]
    elbow_quaternion = logMYO[:,27:30]

    hip_position = logMYO[:,31:33]
    hip_quaternion = logMYO[:,34:37]

    # ================= Plotting Data ================================

    ## Creating figures
    angularDataFigure = plt.figure()
    angularDataFigure.canvas.manager.set_window_title('Angular positions and velocities')

    buttonActivationFigure = plt.figure()
    axesbuttonActivation = buttonActivationFigure.subplots(2,2,sharex='all')
    buttonActivationFigure.canvas.manager.set_window_title('Buttons activation')

    ## Creating subfigures
    subFiguresAngularPositions = angularDataFigure.subfigures(1,2)
    subFiguresAngularPositions[0].suptitle('Prono-supination axis')
    subFiguresAngularPositions[1].suptitle('Flexion-Extension axis')

    ## Set common characteristics for all subfigures
    # Background color
    subFiguresAngularPositions[0].set_facecolor('#CCCCCC')
    subFiguresAngularPositions[1].set_facecolor('#CCCCCC')
    buttonActivationFigure.set_facecolor('#CCCCCC')

    # Label for x-axis
    subFiguresAngularPositions[0].supxlabel('Time (ms)')
    subFiguresAngularPositions[1].supxlabel('Time (ms)')
    buttonActivationFigure.supxlabel(('Time (ms)'))

    ## Defining contents for subfigures for prono-supination and flexion-extension axis
    ax_pronosup = subFiguresAngularPositions[0].subplots(2,1,sharex = 'all')
    ax_flexExt = subFiguresAngularPositions[1].subplots(2,1,sharex = 'all')

    # Adding positions
    ax_pronosup[0].plot(time,pronoSup_position,linewidth=1.5, color='b')
    ax_pronosup[0].set(ylabel = 'Position (rad)')
    ax_pronosup[0].grid()

    ax_flexExt[0].plot(time,flexExt_position,linewidth=1.5, color='g')
    ax_flexExt[0].set(ylabel = 'Position (rad)')
    ax_flexExt[0].grid()

    # Adding velocities
    ax_pronosup[1].plot(time,pronoSup_velocity,linewidth=1.5, color='b')
    ax_pronosup[1].set(ylabel = 'Velocity (rad/s)')
    ax_pronosup[1].grid()

    ax_flexExt[1].plot(time,flexExt_velocity,linewidth=1.5, color='g')
    ax_flexExt[1].set(ylabel = 'Velocity (rad/s)')
    ax_flexExt[1].grid()

    # Adding button activations
    axesbuttonActivation[0,0].plot(time,leftButton,linewidth=1.5, color='gray')
    axesbuttonActivation[0,0].set(title = 'Left button')

    axesbuttonActivation[0,1].plot(time,rightButton,linewidth=1.5, color='gray')
    axesbuttonActivation[0,1].set(title = 'Right button')

    axesbuttonActivation[1,0].plot(time,topButton,linewidth=1.5, color='gray')
    axesbuttonActivation[1,0].set(title = 'Top button')

    axesbuttonActivation[1,1].plot(time,bottomButton,linewidth=1.5, color='gray')
    axesbuttonActivation[1,1].set(title = 'Bottom button')

    plt.show()

def showCCClogs(logCCC):

    #===================== Features extraction =====================
    time = logCCC[:,0]
    pronoSup_position,flexExt_position = logCCC[:,1],logCCC[:,2]
    pronoSup_velocity, flexExt_velocity = logCCC[:,3], logCCC[:,4]
    pronoSup_velocity_imu, flexExt_velocity_imu = logCCC[:,5],logCCC[:,6]

    #================= Plotting data =================

    angularDataFigure = plt.figure()
    angularDataFigure.canvas.manager.set_window_title('Angular positions and velocities')

    # Defining sub-figures for each axis
    subFigures = angularDataFigure.subfigures(1,2)
    subFigures[0].suptitle('Prono-supination axis')
    subFigures[1].suptitle('Flexion-Extension axis')

    ## Set common characteristics for all subfigures
    # Background color
    subFigures[0].set_facecolor('#CCCCCC')
    subFigures[1].set_facecolor('#CCCCCC')

    # Label for x-axis
    subFigures[0].supxlabel('Time (ms)')
    subFigures[1].supxlabel('Time (ms)')

    ## Defining contents for subfigures for prono-supination and flexion-extension axis
    ax_pronosup = subFigures[0].subplots(3,1,sharex = 'all')
    ax_flexExt = subFigures[1].subplots(3,1,sharex = 'all')

    # Adding positions
    ax_pronosup[0].plot(time,pronoSup_position,linewidth=1.5, color='b')
    ax_pronosup[0].set(ylabel = 'Position (rad)')
    ax_pronosup[0].grid()

    ax_flexExt[0].plot(time,flexExt_position,linewidth=1.5, color='g')
    ax_flexExt[0].set(ylabel = 'Position (rad)')
    ax_flexExt[0].grid()

    # Adding velocities
    ax_pronosup[1].plot(time,pronoSup_velocity,linewidth=1.5, color='b')
    ax_pronosup[1].set(ylabel = 'Velocity (rad/s)')
    ax_pronosup[1].grid()

    ax_flexExt[1].plot(time,flexExt_velocity,linewidth=1.5, color='g')
    ax_flexExt[1].set(ylabel = 'Velocity (rad/s)')
    ax_flexExt[1].grid()

    # Adding velocities measured by imu
    ax_pronosup[2].plot(time,pronoSup_velocity_imu,linewidth=1.5, color='b')
    ax_pronosup[2].set(ylabel = 'Velocity from IMU (rad/s)')
    ax_pronosup[2].grid()

    ax_flexExt[2].plot(time,flexExt_velocity_imu,linewidth=1.5, color='g')
    ax_flexExt[2].set(ylabel = 'Velocity from IMU (rad/s)')
    ax_flexExt[2].grid()

    plt.show()

#showCCClogs(logCCC)
showMYOlogs(logMYO)