import numpy as np
import matplotlib.pyplot as plt

ID_RIGID_BODIES = [0,1,2,3] # Identifiants of rigidBodies. Data are stored in a log file, in the same order
NAMES_RIGID_BODIES = ["Hip","Prothesis","Shoulder","Elbow"] # Accordingly to the IDs
INFOS_RIGID_BODIES = dict(zip(ID_RIGID_BODIES, NAMES_RIGID_BODIES))

class Log:

    def __init__(self, location, logName) -> None:
        logCharacteristics = logName.split('_')
        self.Type = logCharacteristics[0]

        log = np.loadtxt(location+logName,dtype=float, delimiter=None)

        # Kinematic features
        self.pronoSup_position,self.flexExt_position = log[:,1],log[:,2]
        self.pronoSup_velocity, self.flexExt_velocity = log[:,3], log[:,4]

        # Imu data
        self.pronoSup_imuArm, self.flexExt_imuArm = log[:,5], log[:,6]
        self.pronoSup_imuChest, self.flexExt_imuChest = log[:,7], log[:,8]
        self.beginIdxForOptitrack = 9

        if self.Type == "CCC":
            self.topButton = log[:,9]
            self.beginIdxForOptitrack = 10

        if self.Type == "MYO" :
            # Button activation
            self.leftButton, self.rightButton = log[:,9],log[:,10]
            self.topButton, self.bottomButton = log[:,11],log[:,12]
            self.beginIdxForOptitrack = 13