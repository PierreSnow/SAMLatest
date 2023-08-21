import numpy as np
import matplotlib
import math
matplotlib.use('TkAgg')
import matplotlib.pyplot as plt

location = "/home/boladji/Bureau/patient_1/"
logName = "NONE_EXP0_6.txt"

logCharacteristics = logName.split('_')
logType = logCharacteristics[0]

log = np.loadtxt(location+logName,dtype=float, delimiter=None)

ID_RIGID_BODIES = [0,1,2,3] # Identifiants of rigidBodies. Data are stored in a log file, in the same order
NAMES_RIGID_BODIES = ["Hip","Prothesis","Shoulder","Elbow"] # Accordingly to the IDs
INFOS_RIGID_BODIES = dict(zip(ID_RIGID_BODIES, NAMES_RIGID_BODIES))

def showlogs(log, logType, infos_rigid_bodies):

    # Some parameters
    nb_rigidBodies = len(infos_rigid_bodies.items()); # Number of rigid bodies tracked
    orderToDisplay = [1,2,3,0] # The order optitrack data they will be displayed in figures. The number correspond to the IDs.
    IDs = list(infos_rigid_bodies.keys())
    names = list(infos_rigid_bodies.values())

    # ================= Features extraction ==============================
    time = log[:,0]
    ndata = len(log)

    # Kinematic features
    pronoSup_position,flexExt_position = log[:,1],log[:,2]
    pronoSup_velocity, flexExt_velocity = log[:,3], log[:,4]

    # Imu data
    pronoSup_imuArm, flexExt_imuArm = log[:,5], log[:,6]
    pronoSup_imuChest, flexExt_imuChest = log[:,7], log[:,8]
    beginIdxForOptitrack = 9

    if logType == "CCC":
        topButton = log[:,9]
        beginIdxForOptitrack = 10

    if logType == "MYO" :
        # Button activation
        leftButton, rightButton = log[:,9],log[:,10]
        topButton, bottomButton = log[:,11],log[:,12]
        beginIdxForOptitrack = 13

    # Optitrack Data
    optitrackData = extract_optitrack_data(log,IDs,beginIdxForOptitrack)

    # Extraction of Data for each Rigid Body.
    # As optitrackData data are stored in the order of IDs, we find the ID of the rigid Body by searching by its name
    hipData = optitrackData[IDs[names.index("Hip")]]
    prothesisData = optitrackData[IDs[names.index("Prothesis")]]
    elbowData = optitrackData[IDs[names.index("Elbow")]]
    shoulderData = optitrackData[IDs[names.index("Shoulder")]]

    # Position data are in x,y,z order and quaternion are qw,qx,qy,qz
    # Rotation data are in roll (around X), pitch (around Y) and yaw (around Z) order

    prothesis_position = prothesisData[:,0:3]
    prothesis_quaternion = prothesisData[:,3:7]

    shoulder_position = shoulderData[:,0:3]
    shoulder_quaternion = shoulderData[:,3:7]

    elbow_position = elbowData[:,0:3]
    elbow_quaternion = elbowData[:,3:7]

    hip_position = hipData[:,0:3]
    hip_quaternion = hipData[:,3:7]

    ## Computing rotation angles
    prothesis_rotation = np.zeros((ndata,3))
    shoulder_rotation = np.zeros((ndata,3))
    elbow_rotation = np.zeros((ndata,3))
    hip_rotation = np.zeros((ndata,3))

    for idata in range(ndata):
        prothesis_rotation[idata] = euler_from_quaternion(prothesis_quaternion[idata,:])
        shoulder_rotation[idata] = euler_from_quaternion(shoulder_quaternion[idata,:])
        elbow_rotation[idata] = euler_from_quaternion(elbow_quaternion[idata,:])
        hip_rotation[idata] = euler_from_quaternion(hip_quaternion[idata,:])

    # ================= Plotting Data ================================

    ## Creating figures
    angularDataFigure = plt.figure()
    angularDataFigure.canvas.manager.set_window_title('Angular positions and velocities')

    imuDataFigure = plt.figure()
    imuDataFigure.canvas.manager.set_window_title('Arm and chest orientations')

    if logType == "MYO":
        buttonActivationFigure = plt.figure()
        axesbuttonActivation = buttonActivationFigure.subplots(2,2,sharex='all')
        buttonActivationFigure.canvas.manager.set_window_title('Buttons activation')

    if logType == "CCC":
        cccActivationFigure = plt.figure()
        axeCCCActivation = cccActivationFigure.subplots()
        cccActivationFigure.canvas.manager.set_window_title('CCC activation history')

    optitrackPositionDataFigure = plt.figure()
    optitrackPositionDataFigure.canvas.manager.set_window_title('Body Position data')

    optitrackRotationDataFigure = plt.figure()
    optitrackRotationDataFigure.canvas.manager.set_window_title('Body Rotation data')

    ## Creating subfigures
    # For angular data from prothesis
    subFiguresAngularPositions = angularDataFigure.subfigures(1,2)
    subFiguresAngularPositions[0].suptitle('Prono-supination axis')
    subFiguresAngularPositions[1].suptitle('Flexion-Extension axis')

    # For IMU data
    subFiguresImu = imuDataFigure.subfigures(1,2)
    subFiguresImu[0].suptitle('Arm')
    subFiguresImu[1].suptitle('Chest')

    # For position and rotation data from Optitrack
    subFiguresOptitrackPositionData = optitrackPositionDataFigure.subfigures(1,nb_rigidBodies)
    subFiguresOptitrackRotationData = optitrackRotationDataFigure.subfigures(1,nb_rigidBodies)
    for idRB, iOrder in zip(orderToDisplay, range(nb_rigidBodies)):
        subFiguresOptitrackPositionData[iOrder].suptitle(infos_rigid_bodies[idRB])
        subFiguresOptitrackRotationData[iOrder].suptitle(infos_rigid_bodies[idRB])

    ## Set common characteristics for all subfigures
    # Background color
    subFiguresAngularPositions[0].set_facecolor('#CCCCCC')
    subFiguresAngularPositions[1].set_facecolor('#CCCCCC')
    subFiguresImu[0].set_facecolor('#CCCCCC')
    subFiguresImu[1].set_facecolor('#CCCCCC')

    # Label for x-axis
    subFiguresAngularPositions[0].supxlabel('Time (ms)')
    subFiguresAngularPositions[1].supxlabel('Time (ms)')
    subFiguresImu[0].supxlabel('Time (ms)')
    subFiguresImu[1].supxlabel('Time (ms)')

    # Doing the same for Optitrack data in a single loop
    for idRB in orderToDisplay:
        subFiguresOptitrackPositionData[idRB].set_facecolor('#CCCCCC')
        subFiguresOptitrackPositionData[idRB].supxlabel("Time (ms)")
        subFiguresOptitrackRotationData[idRB].set_facecolor('#CCCCCC')
        subFiguresOptitrackRotationData[idRB].supxlabel("Time (ms)")

    # Doing the same for specifics log
    if logType == "MYO":
        buttonActivationFigure.set_facecolor('#CCCCCC')
        buttonActivationFigure.supxlabel(('Time (ms)'))

    if logType == "CCC":
        cccActivationFigure.set_facecolor('#CCCCCC')

    ## Defining contents for subfigures for prono-supination and flexion-extension axis from encoder data
    ax_pronosup = subFiguresAngularPositions[0].subplots(2,1,sharex = 'all')
    ax_flexExt = subFiguresAngularPositions[1].subplots(2,1,sharex = 'all')

    ## Defining contents for subfigures for IMUs
    ax_armImu = subFiguresImu[0].subplots(2,1,sharex = 'all')
    ax_chestImu = subFiguresImu[1].subplots(2,1,sharex = 'all')

    ## Defing contents for subfigures of Optitrack data
    ax_prothesis_pos = subFiguresOptitrackPositionData[0].subplots(3,1,sharex = 'all')
    ax_shoulder_pos = subFiguresOptitrackPositionData[1].subplots(3,1,sharex = 'all')
    ax_elbow_pos = subFiguresOptitrackPositionData[2].subplots(3,1,sharex = 'all')
    ax_hip_pos = subFiguresOptitrackPositionData[3].subplots(3,1,sharex = 'all')

    ax_prothesis_rot = subFiguresOptitrackRotationData[0].subplots(3,1,sharex = 'all')
    ax_shoulder_rot = subFiguresOptitrackRotationData[1].subplots(3,1,sharex = 'all')
    ax_elbow_rot = subFiguresOptitrackRotationData[2].subplots(3,1,sharex = 'all')
    ax_hip_rot = subFiguresOptitrackRotationData[3].subplots(3,1,sharex = 'all')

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

    ## Adding contents in subfigures for IMU data
    # Adding Pronosupination
    ax_armImu[0].plot(time,pronoSup_imuArm,linewidth=1.5, color='r')
    ax_armImu[0].set(ylabel = 'Prono Supination (deg)')
    ax_armImu[0].grid()

    ax_chestImu[0].plot(time,pronoSup_imuChest,linewidth=1.5, color='r')
    ax_chestImu[0].set(ylabel = 'Prono Supination (deg)')
    ax_chestImu[0].grid()

    # Adding Flexion extension
    ax_armImu[1].plot(time,flexExt_imuArm,linewidth=1.5, color='r')
    ax_armImu[1].set(ylabel = 'Flexion-Extension (deg)')
    ax_armImu[1].grid()

    ax_chestImu[1].plot(time,flexExt_imuChest,linewidth=1.5, color='r')
    ax_chestImu[1].set(ylabel = 'Flexion-Extension (deg)')
    ax_chestImu[1].grid()

    ## Adding contents in subfigures for Optitrack position data
    # Adding x position
    ax_prothesis_pos[0].plot(time,prothesis_position[:,0],linewidth = 1.5, color = 'c')
    ax_prothesis_pos[0].set(ylabel = 'X (m)')
    ax_prothesis_pos[0].grid()

    ax_shoulder_pos[0].plot(time,shoulder_position[:,0],linewidth = 1.5, color = 'c')
    ax_shoulder_pos[0].set(ylabel = 'X (m)')
    ax_shoulder_pos[0].grid()

    ax_elbow_pos[0].plot(time,elbow_position[:,0],linewidth = 1.5, color = 'c')
    ax_elbow_pos[0].set(ylabel = 'X (m)')
    ax_elbow_pos[0].grid()

    ax_hip_pos[0].plot(time,hip_position[:,0],linewidth = 1.5, color = 'c')
    ax_hip_pos[0].set(ylabel = 'X (m)')
    ax_hip_pos[0].grid()

    # Adding y position
    ax_prothesis_pos[1].plot(time,prothesis_position[:,1],linewidth = 1.5, color = 'c')
    ax_prothesis_pos[1].set(ylabel = 'Y (m)')
    ax_prothesis_pos[1].grid()

    ax_shoulder_pos[1].plot(time,shoulder_position[:,1],linewidth = 1.5, color = 'c')
    ax_shoulder_pos[1].set(ylabel = 'Y (m)')
    ax_shoulder_pos[1].grid()

    ax_elbow_pos[1].plot(time,elbow_position[:,1],linewidth = 1.5, color = 'c')
    ax_elbow_pos[1].set(ylabel = 'Y (m)')
    ax_elbow_pos[1].grid()

    ax_hip_pos[1].plot(time,hip_position[:,1],linewidth = 1.5, color = 'c')
    ax_hip_pos[1].set(ylabel = 'Y (m)')
    ax_hip_pos[1].grid()

    # Adding z position
    ax_prothesis_pos[2].plot(time,prothesis_position[:,2],linewidth = 1.5, color = 'c')
    ax_prothesis_pos[2].set(ylabel = 'Z (m)')
    ax_prothesis_pos[2].grid()

    ax_shoulder_pos[2].plot(time,shoulder_position[:,2],linewidth = 1.5, color = 'c')
    ax_shoulder_pos[2].set(ylabel = 'Z (m)')
    ax_shoulder_pos[2].grid()

    ax_elbow_pos[2].plot(time,elbow_position[:,2],linewidth = 1.5, color = 'c')
    ax_elbow_pos[2].set(ylabel = 'Z (m)')
    ax_elbow_pos[2].grid()

    ax_hip_pos[2].plot(time,hip_position[:,2],linewidth = 1.5, color = 'c')
    ax_hip_pos[2].set(ylabel = 'Z (m)')
    ax_hip_pos[2].grid()

    ## Adding contents in subfigures for Optitrack position data
    # Adding roll rotation
    ax_prothesis_rot[0].plot(time,prothesis_rotation[:,0],linewidth = 1.5, color = '#7F00FF')
    ax_prothesis_rot[0].set(ylabel = 'Roll (deg)')
    ax_prothesis_rot[0].grid()

    ax_shoulder_rot[0].plot(time,shoulder_rotation[:,0],linewidth = 1.5, color = '#7F00FF')
    ax_shoulder_rot[0].set(ylabel = 'Roll (deg)')
    ax_shoulder_rot[0].grid()

    ax_elbow_rot[0].plot(time,elbow_rotation[:,0],linewidth = 1.5, color = '#7F00FF')
    ax_elbow_rot[0].set(ylabel = 'Roll (deg)')
    ax_elbow_rot[0].grid()

    ax_hip_rot[0].plot(time,hip_rotation[:,0],linewidth = 1.5, color = '#7F00FF')
    ax_hip_rot[0].set(ylabel = 'Roll (deg)')
    ax_hip_rot[0].grid()

    # Adding y rotation
    ax_prothesis_rot[1].plot(time,prothesis_rotation[:,1],linewidth = 1.5, color = '#7F00FF')
    ax_prothesis_rot[1].set(ylabel = 'Pitch (deg)')
    ax_prothesis_rot[1].grid()

    ax_shoulder_rot[1].plot(time,shoulder_rotation[:,1],linewidth = 1.5, color = '#7F00FF')
    ax_shoulder_rot[1].set(ylabel = 'Pitch (deg)')
    ax_shoulder_rot[1].grid()

    ax_elbow_rot[1].plot(time,elbow_rotation[:,1],linewidth = 1.5, color = '#7F00FF')
    ax_elbow_rot[1].set(ylabel = 'Pitch (deg)')
    ax_elbow_rot[1].grid()

    ax_hip_rot[1].plot(time,hip_rotation[:,1],linewidth = 1.5, color = '#7F00FF')
    ax_hip_rot[1].set(ylabel = 'Pitch (deg)')
    ax_hip_rot[1].grid()

    # Adding z rotation
    ax_prothesis_rot[2].plot(time,prothesis_rotation[:,2],linewidth = 1.5, color = '#7F00FF')
    ax_prothesis_rot[2].set(ylabel = 'yaw (deg)')
    ax_prothesis_rot[2].grid()

    ax_shoulder_rot[2].plot(time,shoulder_rotation[:,2],linewidth = 1.5, color = '#7F00FF')
    ax_shoulder_rot[2].set(ylabel = 'yaw (deg)')
    ax_shoulder_rot[2].grid()

    ax_elbow_rot[2].plot(time,elbow_rotation[:,2],linewidth = 1.5, color = '#7F00FF')
    ax_elbow_rot[2].set(ylabel = 'yaw (deg)')
    ax_elbow_rot[2].grid()

    ax_hip_rot[2].plot(time,hip_rotation[:,2],linewidth = 1.5, color = '#7F00FF')
    ax_hip_rot[2].set(ylabel = 'yaw (deg)')
    ax_hip_rot[2].grid()

    # Adding data for specific cases
    if logType == "MYO":

        # Adding data for button activation
        axesbuttonActivation[0,0].plot(time,1-leftButton,linewidth=1.5, color='gray')
        axesbuttonActivation[0,0].set(title = 'Left button')

        axesbuttonActivation[0,1].plot(time,1-rightButton,linewidth=1.5, color='gray')
        axesbuttonActivation[0,1].set(title = 'Right button')

        axesbuttonActivation[1,0].plot(time,1-topButton,linewidth=1.5, color='gray')
        axesbuttonActivation[1,0].set(title = 'Top button')

        axesbuttonActivation[1,1].plot(time,1-bottomButton,linewidth=1.5, color='gray')
        axesbuttonActivation[1,1].set(title = 'Bottom button')

    if logType == 'CCC':
        axeCCCActivation.plot(time,topButton,linewidth=1.5, color='gray')
        axeCCCActivation.set(xlabel = 'Time (ms)', ylabel = 'Top button value')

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

def euler_from_quaternion(quat):
        """
        Convert a quaternion into euler angles (roll, pitch, yaw)
        roll is rotation around x in radians (counterclockwise)
        pitch is rotation around y in radians (counterclockwise)
        yaw is rotation around z in radians (counterclockwise)
        """

        w = quat[0]
        x = quat[1]
        y = quat[2]
        z = quat[3]

        t0 = +2.0 * (w * x + y * z)
        t1 = +1.0 - 2.0 * (x * x + y * y)
        roll_x = math.atan2(t0, t1)

        t2 = +2.0 * (w * y - z * x)
        t2 = +1.0 if t2 > +1.0 else t2
        t2 = -1.0 if t2 < -1.0 else t2
        pitch_y = math.asin(t2)

        t3 = +2.0 * (w * z + x * y)
        t4 = +1.0 - 2.0 * (y * y + z * z)
        yaw_z = math.atan2(t3, t4)

        return np.array([math.degrees(roll_x), math.degrees(pitch_y), math.degrees(yaw_z)]) # in radians

def orientation_body(log,logType,infos_rigid_bodies):

    # Some parameters
    nb_rigidBodies = len(infos_rigid_bodies.items()); # Number of rigid bodies tracked
    orderToDisplay = [1,2,3,0] # The order optitrack data they will be displayed in figures. The number correspond to the IDs.
    IDs = list(infos_rigid_bodies.keys())
    names = list(infos_rigid_bodies.values())

    # ================= Features extraction ==============================
    time = log[:,0]
    ndata = len(log)

    # Kinematic features
    pronoSup_position,flexExt_position = log[:,1],log[:,2]
    pronoSup_velocity, flexExt_velocity = log[:,3], log[:,4]

    # Imu data
    pronoSup_imuArm, flexExt_imuArm = log[:,5], log[:,6]
    pronoSup_imuChest, flexExt_imuChest = log[:,7], log[:,8]
    beginIdxForOptitrack = 9

    if logType == "CCC":
        topButton = log[:,9]
        beginIdxForOptitrack = 10

    if logType == "MYO" :
        # Button activation
        leftButton, rightButton = log[:,9],log[:,10]
        topButton, bottomButton = log[:,11],log[:,12]
        beginIdxForOptitrack = 13

    # Optitrack Data
    optitrackData = extract_optitrack_data(log,IDs,beginIdxForOptitrack)

    # Extraction of Data for each Rigid Body.
    # As optitrackData data are stored in the order of IDs, we find the ID of the rigid Body by searching by its name
    hipData = optitrackData[IDs[names.index("Hip")]]
    prothesisData = optitrackData[IDs[names.index("Prothesis")]]
    elbowData = optitrackData[IDs[names.index("Elbow")]]
    shoulderData = optitrackData[IDs[names.index("Shoulder")]]

    # Initial values
    idx_ini = range(0,75)
    initial_prothesis_data =  np.array([np.mean(prothesisData[idx_ini,1]),np.mean(prothesisData[idx_ini,2])])
    initial_hip_data = np.array([np.mean(hipData[idx_ini,1]),np.mean(hipData[idx_ini,2])])
    initial_elbow_data = np.array([np.mean(elbowData[idx_ini,1]),np.mean(elbowData[idx_ini,2])])
    initial_shoulder_data = np.array([np.mean(shoulderData[idx_ini,1]),np.mean(shoulderData[idx_ini,2])])

    initial_body_axis = initial_elbow_data - initial_hip_data
    initial_body_angle = np.degrees(np.arctan2(initial_body_axis[1],initial_body_axis[0]))
    angle_offset = 90-initial_body_angle

    initial_body_angle+= angle_offset

    # Current values
    body_axis = elbowData[:,1:3] - hipData[:,1:3]
    body_angle = np.degrees(np.arctan2(body_axis[:,1],body_axis[:,0]))
    body_angle+=angle_offset

    ini_body_angle = initial_body_angle*np.ones_like(time)
    ini_shoulder_height = initial_shoulder_data[1]*np.ones_like(time)
    ini_elbow_height = initial_elbow_data[1]*np.ones_like(time)

    # =========== Plotting data ====================
    # Creating figures
    shoulderCompFigure = plt.figure()
    shoulderCompFigure.canvas.manager.set_window_title('Shoulder and elbow compensations')

    torsoCompFigure = plt.figure()
    torsoCompFigure.canvas.manager.set_window_title('Torso compensation')

    # Creating subfigures
    shoulderCompSubFigures = shoulderCompFigure.subfigures(1,2)

    # axes
    axs_shoulderComp = shoulderCompSubFigures[0].subplots(2,1,sharex='all')
    axTorse = torsoCompFigure.subplots(1,1)

    axTorse.plot(time,ini_body_angle,'--b')
    axTorse.plot(time,body_angle,'-g')
    axTorse.legend("Reference")
    axTorse.set_title("Orientation of body around x-axis")

    # Shoulder data
    axs_shoulderComp[0].plot(time,ini_shoulder_height,'--b')
    axs_shoulderComp[0].plot(time,shoulderData[:,2],'-g')
    axs_shoulderComp[0].set_title('Shoulder height')

    axs_shoulderComp[1].plot(time,ini_elbow_height,'--b')
    axs_shoulderComp[1].plot(time,elbowData[:,2],'-r')
    axs_shoulderComp[1].set_title('Elbow height')


    plt.show()

#showlogs(log,logType,INFOS_RIGID_BODIES)
orientation_body(log,logType,INFOS_RIGID_BODIES)
