import numpy as np
import matplotlib
matplotlib.use('TkAgg')
import matplotlib.pyplot as plt

#logCCC = np.loadtxt("/home/boladji/code/SAM/src/Etude_logsBola/Logs_manipCCC/CCC_logs_2.txt",dtype=float, delimiter=None)
logMYO = np.loadtxt("/home/boladji/Bureau/EXP4_MYO_logs_1.txt",dtype=float, delimiter=None)

ID_RIGID_BODIES = [0,1,2,3] # Identifiants of rigidBodies. Data are stored in a log file, in the same order
NAMES_RIGID_BODIES = ["Hip","Prothesis","Shoulder","Elbow"] # Accordingly to the IDs
INFOS_RIGID_BODIES = dict(zip(ID_RIGID_BODIES, NAMES_RIGID_BODIES))

def showMYOlogs(logMYO, infos_rigid_bodies):
    # Some parameters
    nb_rigidBodies = len(infos_rigid_bodies.items()); # Number of rigid bodies tracked
    orderToDisplay = [1,2,3,0] # The order data they will be displayed in figures. The number correspond to the IDs.
    IDs = list(infos_rigid_bodies.keys())
    names = list(infos_rigid_bodies.values())

    # ================= Features extraction ==============================
    time = logMYO[:,0]

    # Kinematic features
    pronoSup_position,flexExt_position = logMYO[:,1],logMYO[:,2]
    pronoSup_velocity, flexExt_velocity = logMYO[:,3], logMYO[:,4]

    # Button activation
    leftButton, rightButton = logMYO[:,5],logMYO[:,6]
    topButton, bottomButton = logMYO[:,7],logMYO[:,8]

    # Optitrack Data
    optitrackData = extract_optitrack_data(logMYO,IDs,9)

    # Extraction of Data for each Rigid Body.
    # As optitrackData data are stored in the order of IDs, we find the ID of the rigid Body by searching by its name
    hipData = optitrackData[IDs[names.index("Hip")]]
    prothesisData = optitrackData[IDs[names.index("Prothesis")]]
    elbowData = optitrackData[IDs[names.index("Elbow")]]
    shoulderData = optitrackData[IDs[names.index("Shoulder")]]

    # Position data are in x,y,z order and quaternion are qw,qx,qy,qz
    prothesis_position = prothesisData[:,0:3]
    prothesis_quaternion = prothesisData[:,3:7]

    shoulder_position = shoulderData[:,0:3]
    shoulder_quaternion = shoulderData[:,3:7]

    elbow_position = elbowData[:,0:3]
    elbow_quaternion = elbowData[:,3:7]

    hip_position = hipData[:,0:3]
    hip_quaternion = hipData[:,3:7]

    # ================= Plotting Data ================================

    ## Creating figures
    angularDataFigure = plt.figure()
    angularDataFigure.canvas.manager.set_window_title('Angular positions and velocities')

    buttonActivationFigure = plt.figure()
    axesbuttonActivation = buttonActivationFigure.subplots(2,2,sharex='all')
    buttonActivationFigure.canvas.manager.set_window_title('Buttons activation')

    optitrackDataFigure = plt.figure()
    optitrackDataFigure.canvas.manager.set_window_title('Optitrack Position data')

    ## Creating subfigures
    # For angular data from prothesis
    subFiguresAngularPositions = angularDataFigure.subfigures(1,2)
    subFiguresAngularPositions[0].suptitle('Prono-supination axis')
    subFiguresAngularPositions[1].suptitle('Flexion-Extension axis')

    # For position data from Optitrack
    subFiguresOptitrackData = optitrackDataFigure.subfigures(1,nb_rigidBodies)
    for idRB, iOrder in zip(orderToDisplay, range(nb_rigidBodies)):
        subFiguresOptitrackData[iOrder].suptitle(infos_rigid_bodies[idRB])

    ## Set common characteristics for all subfigures
    # Background color
    subFiguresAngularPositions[0].set_facecolor('#CCCCCC')
    subFiguresAngularPositions[1].set_facecolor('#CCCCCC')
    buttonActivationFigure.set_facecolor('#CCCCCC')

    # Label for x-axis
    subFiguresAngularPositions[0].supxlabel('Time (ms)')
    subFiguresAngularPositions[1].supxlabel('Time (ms)')
    buttonActivationFigure.supxlabel(('Time (ms)'))

    # Doing the same for Optitrack data in a single loop
    for idRB in orderToDisplay:
        subFiguresOptitrackData[idRB].set_facecolor('#CCCCCC')
        subFiguresOptitrackData[idRB].supxlabel("Time (ms)")

    ## Defining contents for subfigures for prono-supination and flexion-extension axis
    ax_pronosup = subFiguresAngularPositions[0].subplots(2,1,sharex = 'all')
    ax_flexExt = subFiguresAngularPositions[1].subplots(2,1,sharex = 'all')

    ## Defing contents for subfigures of Optitrack data
    ax_prothesis = subFiguresOptitrackData[0].subplots(3,1,sharex = 'all')
    ax_shoulder = subFiguresOptitrackData[1].subplots(3,1,sharex = 'all')
    ax_elbow = subFiguresOptitrackData[2].subplots(3,1,sharex = 'all')
    ax_hip = subFiguresOptitrackData[3].subplots(3,1,sharex = 'all')

    ## Adding contents in subfigures for prono-supination and flexion extension axis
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

    ## Adding contents in subfigures for Optitrack data
    # Adding x position
    ax_prothesis[0].plot(time,prothesis_position[:,0],linewidth = 1.5, color = 'c')
    ax_prothesis[0].set(ylabel = 'X (m)')
    ax_prothesis[0].grid()

    ax_shoulder[0].plot(time,shoulder_position[:,0],linewidth = 1.5, color = 'c')
    ax_shoulder[0].set(ylabel = 'X (m)')
    ax_shoulder[0].grid()

    ax_elbow[0].plot(time,elbow_position[:,0],linewidth = 1.5, color = 'c')
    ax_elbow[0].set(ylabel = 'X (m)')
    ax_elbow[0].grid()

    ax_hip[0].plot(time,hip_position[:,0],linewidth = 1.5, color = 'c')
    ax_hip[0].set(ylabel = 'X (m)')
    ax_hip[0].grid()

    # Adding y position
    ax_prothesis[1].plot(time,prothesis_position[:,1],linewidth = 1.5, color = 'c')
    ax_prothesis[1].set(ylabel = 'Y (m)')
    ax_prothesis[1].grid()

    ax_shoulder[1].plot(time,shoulder_position[:,1],linewidth = 1.5, color = 'c')
    ax_shoulder[1].set(ylabel = 'Y (m)')
    ax_shoulder[1].grid()

    ax_elbow[1].plot(time,elbow_position[:,1],linewidth = 1.5, color = 'c')
    ax_elbow[1].set(ylabel = 'Y (m)')
    ax_elbow[1].grid()

    ax_hip[1].plot(time,hip_position[:,1],linewidth = 1.5, color = 'c')
    ax_hip[1].set(ylabel = 'Y (m)')
    ax_hip[1].grid()

    # Adding z position
    ax_prothesis[2].plot(time,prothesis_position[:,2],linewidth = 1.5, color = 'c')
    ax_prothesis[2].set(ylabel = 'Z (m)')
    ax_prothesis[2].grid()

    ax_shoulder[2].plot(time,shoulder_position[:,2],linewidth = 1.5, color = 'c')
    ax_shoulder[2].set(ylabel = 'Z (m)')
    ax_shoulder[2].grid()

    ax_elbow[2].plot(time,elbow_position[:,2],linewidth = 1.5, color = 'c')
    ax_elbow[2].set(ylabel = 'Z (m)')
    ax_elbow[2].grid()

    ax_hip[2].plot(time,hip_position[:,2],linewidth = 1.5, color = 'c')
    ax_hip[2].set(ylabel = 'Z (m)')
    ax_hip[2].grid()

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

def extract_optitrack_data(logfile,IDs, beginIdx):

    '''
    Function that extracts optitrack data from the logfile.

    :param logfile: Log file from which extract data
    :param IDs: Identifiers of Rigid bodies according to Optitrack. Data are stored in that order. They are assumed to go from 0 to nbOfRigidBodies-1
    :param beginIdx: Index of column from which start reading data

    :return: Array of size (nbOfRigidBodies x dataSize x 7)
    '''

    nbOfRigidBodies = len(IDs)
    dataSize = logfile.shape[0] # Number of lines of the logfile
    nbParameters = 7 # For x,y,z,qw,qx,qy,qz

    dataExtracted = np.zeros((nbOfRigidBodies,dataSize,nbParameters))

    for iRB in range(nbOfRigidBodies):
        dataToAdd = logfile[:,beginIdx + iRB*nbParameters : beginIdx + (iRB+1)*nbParameters]
        dataExtracted[iRB] = dataToAdd

    return dataExtracted

#showCCClogs(logCCC)
showMYOlogs(logMYO,INFOS_RIGID_BODIES)