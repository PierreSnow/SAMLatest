import numpy as np
import matplotlib.pyplot as plt
import random

ID_RIGID_BODIES = [0,1,2,3] # Identifiants of rigidBodies. Data are stored in a log file, in the same order
NAMES_RIGID_BODIES = ["Hip","Prothesis","Shoulder","Elbow"] # Accordingly to the IDs
INFOS_RIGID_BODIES = dict(zip(ID_RIGID_BODIES, NAMES_RIGID_BODIES))
COLORS = ["#D6BA73","#8BBF9F","#59344F","#407076","#698996","#E3170A","#2D1E2F","#F7B32B","#BD4089","#32936F","#387D7A"]

class Log:

    def __init__(self, location, logName) -> None:

        self.type = logName.split('_')[0] # Get the type of the log (NONE,CCC,MYO) using its name
        self.label = logName.strip(".txt") # Create a label used for plots
        self.color = random.choice(COLORS) # Choose a random color from the predefined for plots

        log = np.loadtxt(location+logName,dtype=float, delimiter=None)

        self.time = log[:,0]

        # Kinematic features
        self.pronoSup_position,self.flexExt_position = log[:,1],log[:,2]
        self.pronoSup_velocity, self.flexExt_velocity = log[:,3], log[:,4]

        # Imu data
        self.pronoSup_imuArm, self.flexExt_imuArm = log[:,5], log[:,6]
        self.pronoSup_imuChest, self.flexExt_imuChest = log[:,7], log[:,8]
        self.beginIdxForOptitrack = 9

        if self.type == "CCC":
            self.topButton = log[:,9]
            self.beginIdxForOptitrack = 10

        if self.type == "MYO" :
            # Button activation
            self.leftButton, self.rightButton = log[:,9],log[:,10]
            self.topButton, self.bottomButton = log[:,11],log[:,12]
            self.beginIdxForOptitrack = 13

class LogViewer:

    def __init__(self) -> None:
        global INFOS_RIGID_BODIES
        nb_rigidBodies = len(INFOS_RIGID_BODIES.items()); # Number of rigid bodies tracked

        self.angularDataFigure = plt.figure()
        self.angularDataFigure.canvas.manager.set_window_title('Angular positions and velocities')

        self.imuDataFigure = plt.figure()
        self.imuDataFigure.canvas.manager.set_window_title('Arm and chest orientations')

        self.buttonActivationFigure = plt.figure()
        self.axesbuttonActivation = self.buttonActivationFigure.subplots(2,2,sharex='all')
        self.buttonActivationFigure.canvas.manager.set_window_title('Buttons activation')

        self.cccActivationFigure = plt.figure()
        self.axeCCCActivation = self.cccActivationFigure.subplots()
        self.cccActivationFigure.canvas.manager.set_window_title('CCC activation history')

        self.optitrackPositionDataFigure = plt.figure()
        self.optitrackPositionDataFigure.canvas.manager.set_window_title('Body Position data')

        self.optitrackRotationDataFigure = plt.figure()
        self.optitrackRotationDataFigure.canvas.manager.set_window_title('Body Rotation data')

        ## Creating subfigures
        self.subFiguresAngularPositions = self.angularDataFigure.subfigures(1,2)
        self.subFiguresImu = self.imuDataFigure.subfigures(1,2)
        self.subFiguresOptitrackPositionData = self.optitrackPositionDataFigure.subfigures(1,nb_rigidBodies)
        self.subFiguresOptitrackRotationData = self.optitrackRotationDataFigure.subfigures(1,nb_rigidBodies)

        ## Creating axes
        self.ax_pronosup = self.subFiguresAngularPositions[0].subplots(2,1,sharex = 'all')
        self.ax_flexExt = self.subFiguresAngularPositions[1].subplots(2,1,sharex = 'all')

        ## Defining contents for subfigures for IMUs
        self.ax_armImu = self.subFiguresImu[0].subplots(2,1,sharex = 'all')
        self.ax_chestImu = self.subFiguresImu[1].subplots(2,1,sharex = 'all')

        ## Defing self.contents for self.subfigures of Optitrack data
        self.ax_prothesis_pos = self.subFiguresOptitrackPositionData[0].subplots(3,1,sharex = 'all')
        self.ax_shoulder_pos = self.subFiguresOptitrackPositionData[1].subplots(3,1,sharex = 'all')
        self.ax_elbow_pos = self.subFiguresOptitrackPositionData[2].subplots(3,1,sharex = 'all')
        self.ax_hip_pos = self.subFiguresOptitrackPositionData[3].subplots(3,1,sharex = 'all')

        self.ax_prothesis_rot = self.subFiguresOptitrackRotationData[0].subplots(3,1,sharex = 'all')
        self.ax_shoulder_rot = self.subFiguresOptitrackRotationData[1].subplots(3,1,sharex = 'all')
        self.ax_elbow_rot = self.subFiguresOptitrackRotationData[2].subplots(3,1,sharex = 'all')
        self.ax_hip_rot = self.subFiguresOptitrackRotationData[3].subplots(3,1,sharex = 'all')


    def formatFigures(self):
        nb_rigidBodies = len(INFOS_RIGID_BODIES.items()) # Number of rigid bodies tracked
        orderToDisplay = [1,2,3,0] # The order optitrack data they will be displayed in figures. The number correspond to the IDs.

        self.subFiguresAngularPositions[0].suptitle('Prono-supination axis')
        self.subFiguresAngularPositions[1].suptitle('Flexion-Extension axis')

        self.subFiguresImu[0].suptitle('Arm')
        self.subFiguresImu[1].suptitle('Chest')

        for idRB, iOrder in zip(orderToDisplay, range(nb_rigidBodies)):
            self.subFiguresOptitrackPositionData[iOrder].suptitle(INFOS_RIGID_BODIES[idRB])
            self.subFiguresOptitrackRotationData[iOrder].suptitle(INFOS_RIGID_BODIES[idRB])

        ## Set common characteristics for all subfigures
        # Background color
        self.subFiguresAngularPositions[0].set_facecolor('#CCCCCC')
        self.subFiguresAngularPositions[1].set_facecolor('#CCCCCC')
        self.subFiguresImu[0].set_facecolor('#CCCCCC')
        self.subFiguresImu[1].set_facecolor('#CCCCCC')

        # Label for x-axis
        self.subFiguresAngularPositions[0].supxlabel('Time (ms)')
        self.subFiguresAngularPositions[1].supxlabel('Time (ms)')
        self.subFiguresImu[0].supxlabel('Time (ms)')
        self.subFiguresImu[1].supxlabel('Time (ms)')

        # Doing the same for Optitrack data in a single loop
        for idRB in orderToDisplay:
            self.subFiguresOptitrackPositionData[idRB].set_facecolor('#CCCCCC')
            self.subFiguresOptitrackPositionData[idRB].supxlabel("Time (ms)")
            self.subFiguresOptitrackRotationData[idRB].set_facecolor('#CCCCCC')
            self.subFiguresOptitrackRotationData[idRB].supxlabel("Time (ms)")

        # Doing the same for specifics log
        self.buttonActivationFigure.set_facecolor('#CCCCCC')
        self.buttonActivationFigure.supxlabel(('Time (ms)'))
        self.cccActivationFigure.set_facecolor('#CCCCCC')


    def setTitles(self):
        self.ax_armImu[0].set(ylabel = 'Prono Supination (deg)')
        self.ax_armImu[0].grid()

        self.ax_chestImu[0].set(ylabel = 'Prono Supination (deg)')
        self.ax_chestImu[0].grid()

        # Adding Flexion extension
        self.ax_armImu[1].set(ylabel = 'Flexion-Extension (deg)')
        self.ax_armImu[1].grid()

        self.ax_chestImu[1].set(ylabel = 'Flexion-Extension (deg)')
        self.ax_chestImu[1].grid()

        ## Adding contents in subfigures for Optitrack position data
        # Adding x position
        self.ax_prothesis_pos[0].set(ylabel = 'X (m)')
        self.ax_prothesis_pos[0].grid()

        self.ax_shoulder_pos[0].set(ylabel = 'X (m)')
        self.ax_shoulder_pos[0].grid()

        self.ax_elbow_pos[0].set(ylabel = 'X (m)')
        self.ax_elbow_pos[0].grid()

        self.ax_hip_pos[0].set(ylabel = 'X (m)')
        self.ax_hip_pos[0].grid()

        # Adding y position
        self.ax_prothesis_pos[1].set(ylabel = 'Y (m)')
        self.ax_prothesis_pos[1].grid()

        self.ax_shoulder_pos[1].set(ylabel = 'Y (m)')
        self.ax_shoulder_pos[1].grid()

        self.ax_elbow_pos[1].set(ylabel = 'Y (m)')
        self.ax_elbow_pos[1].grid()

        self.ax_hip_pos[1].set(ylabel = 'Y (m)')
        self.ax_hip_pos[1].grid()

        # Adding z position
        self.ax_prothesis_pos[2].set(ylabel = 'Z (m)')
        self.ax_prothesis_pos[2].grid()

        self.ax_shoulder_pos[2].set(ylabel = 'Z (m)')
        self.ax_shoulder_pos[2].grid()

        self.ax_elbow_pos[2].set(ylabel = 'Z (m)')
        self.ax_elbow_pos[2].grid()

        self.ax_hip_pos[2].set(ylabel = 'Z (m)')
        self.ax_hip_pos[2].grid()

        ## Adding contents in subfigures for Optitrack position data
        # Adding roll rotation
        self.ax_prothesis_rot[0].set(ylabel = 'Roll (deg)')
        self.ax_prothesis_rot[0].grid()

        self.ax_shoulder_rot[0].set(ylabel = 'Roll (deg)')
        self.ax_shoulder_rot[0].grid()

        self.ax_elbow_rot[0].set(ylabel = 'Roll (deg)')
        self.ax_elbow_rot[0].grid()

        self.ax_hip_rot[0].set(ylabel = 'Roll (deg)')
        self.ax_hip_rot[0].grid()

        # Adding y rotation
        self.ax_prothesis_rot[1].set(ylabel = 'Pitch (deg)')
        self.ax_prothesis_rot[1].grid()

        self.ax_shoulder_rot[1].set(ylabel = 'Pitch (deg)')
        self.ax_shoulder_rot[1].grid()

        self.ax_elbow_rot[1].set(ylabel = 'Pitch (deg)')
        self.ax_elbow_rot[1].grid()

        self.ax_hip_rot[1].set(ylabel = 'Pitch (deg)')
        self.ax_hip_rot[1].grid()

        # Adding z rotation
        self.ax_prothesis_rot[2].set(ylabel = 'yaw (deg)')
        self.ax_prothesis_rot[2].grid()

        self.ax_shoulder_rot[2].set(ylabel = 'yaw (deg)')
        self.ax_shoulder_rot[2].grid()

        self.ax_elbow_rot[2].set(ylabel = 'yaw (deg)')
        self.ax_elbow_rot[2].grid()

        self.ax_hip_rot[2].set(ylabel = 'yaw (deg)')
        self.ax_hip_rot[2].grid()

        # Adding data for button activation
        self.axesbuttonActivation[0,0].set(title = 'Left button')
        self.axesbuttonActivation[0,1].set(title = 'Right button')
        self.axesbuttonActivation[1,0].set(title = 'Top button')
        self.axesbuttonActivation[1,1].set(title = 'Bottom button')
        self.axeCCCActivation.set(xlabel = 'Time (ms)', ylabel = 'Top button value')
