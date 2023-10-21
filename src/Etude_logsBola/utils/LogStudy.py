import numpy as np
import matplotlib.pyplot as plt
from mpl_toolkits import mplot3d
import random
import math
import scipy.interpolate
from scipy import signal
import os.path
#from formatGlobalData import *

ID_RIGID_BODIES = [0,1,2,3] # Identifiants of rigidBodies. Data are stored in a log file, in the same order
NAMES_RIGID_BODIES = ["End Effector","Shoulder","Elbow", "Hip"] # Accordingly to the IDs
INFOS_RIGID_BODIES = dict(zip(ID_RIGID_BODIES, NAMES_RIGID_BODIES))
LOGTYPES = ["CCC", "MYO", "NONE"]
LOGTYPES_EXP = ["CCC", "MYO", "NONE1", "NONE2"]
DATATYPES = ["PROTHESIS_ENC", "PROTHESIS_VEL", "PROTHESIS_IMU", "END_EFFECTOR", "CHEST", "SHOULDER", "ELBOW"]
ALREADY_FORMATTED = ["FLEXOR_USE", "ROTATOR_USE", "COORDINATION"]
NDIM = {"PROTHESIS_ENC":2, "PROTHESIS_VEL":2, "PROTHESIS_IMU":2, "END_EFFECTOR":3, "CHEST":3, "SHOULDER":3, "ELBOW":3}
COLORS = ["#D6BA73","#8BBF9F","#59344F","#407076","#698996","#E3170A","#2D1E2F","#F7B32B","#BD4089","#32936F","#387D7A"]
colorsData = {"CCC" :"#4F9226", "MYO" : "#A43D3E", "NONE": "#4D9AA8" , "NONE1" : "#7491BD", "NONE2": "#143642" }
VEL_THRESHOLD = {"FLEXOR": 0.02, "ROTATOR": 0.16, "END_EFFECTOR": 0.03}
LAST_DATA = 100
BEGIN_DATA = 10

targetSet = [2, 5, 6, 9, 1, 7, 4, 3, 8, 4, 2, 8, 1, 7, 6, 9, 5, 3, 8, 5, 2, 3, 7, 4, 1, 6, 9]
TARGETS_IDX = {}
for target in range(1,10):
    index = [i+1 for i,e in enumerate(targetSet) if e==target]
    TARGETS_IDX[target] = index

NSAMPLES = 1000
timePercentage = np.linspace(0,100,NSAMPLES)

class Patient:
    def __init__(self,location=None) -> None:
        'The class is initialized with a list of all of the logs names'

        self.nb_trials = {logtype: 0 for logtype in LOGTYPES}

        if location != None:
            log_list = os.listdir(location)

            # Sort the list by experiment first, then logtype and finally trial number
            log_list = sorted(log_list, key=lambda x: (int(x.split('_')[1][3]), x.split('_')[0], int(x.split('_')[2][0])))

            self.logNames = [log for log in log_list if os.path.isfile(os.path.join(location,log))]
            self.location = location
            self.number = int(location.split('_')[-1])

    def computationsRoutine(self):

        self.countTrials()
        self.computeDurations()
        self.getAmplitudes()
        self.getGlobalMetricsOverTrials()

    def countTrials(self):

        for log in self.logNames:
            logType = log.split('_')[0]
            self.nb_trials[logType]+=1

    def computeDurations(self):
        '''Compute the durations of the different trials '''

        # Initialisation
        self.durations = {logtype:[] for logtype in LOGTYPES}

        for trial in self.logNames:
            log = Log(self.location + "/", trial) # create a Log object
            duration = log.time[-1]/1000 # The last value of time vector correspond to the duration, we divide it by 1000 to convert it into seconds

            self.durations[log.type].append(duration)

        self.durations["GLOBAL"] = np.concatenate((self.durations["CCC"], self.durations["MYO"], self.durations["NONE"]))

    def getAmplitudes(self):
        '''Compute the amplitudes of many measurements along different trials '''

        #============= Initialisations ==============
        self.amplitude = {datatype:{} for datatype in DATATYPES}

        # We encapsulate amplitude data into dictionnaries of dictionnaries.
        # For example, a way through a certain data can look like this : self.amplitude -> PROTHESIS -> CCC -> "datavalue"
        # The next initialisation create the "datavalue" as np.zeros with good format taking into account the log type and datatype
        for datatype in DATATYPES:
            self.amplitude[datatype] = {logtype:np.zeros((self.nb_trials[logtype], NDIM[datatype])) for logtype in LOGTYPES}

        # The following counters identify how many CCC or MYO or NONE logs have been met so that we can place data in good place
        counter = {logtype:0 for logtype in LOGTYPES}

        for trial in self.logNames:
            log = Log(self.location + "/", trial) # create a Log object
            for datatype in DATATYPES:
                self.amplitude[datatype][log.type][counter[log.type]] = self.compute_amplitudes(log,datatype)
            counter[log.type]+=1

    def getGlobalMetricsOverTrials(self):

            ''' This function compute means of data with respect to the trials.
            It allows us to see if some behaviour changed from one trial to another '''
            self.globalMetricsTrials = {datatype:{} for datatype in DATATYPES}
            for datatype in DATATYPES:
                self.globalMetricsTrials[datatype] = {logtype:{"MEAN" : np.zeros((self.nb_trials[logtype], NDIM[datatype])),
                                                          "STD": np.zeros((self.nb_trials[logtype], NDIM[datatype]))}
                                                          for logtype in LOGTYPES}
            counter = {logtype:0 for logtype in LOGTYPES}

            for trial in self.logNames:
                log = Log(self.location + "/", trial) # create a Log object
                for datatype in DATATYPES:
                    mean,std = self.compute_means_and_std_over_trials(log,datatype)
                    self.globalMetricsTrials[datatype][log.type]["MEAN"][counter[log.type],:] = mean
                    self.globalMetricsTrials[datatype][log.type]["STD"][counter[log.type],:] = std

                counter[log.type]+=1

    def compute_means_and_std_over_trials(self,log,dataType):

        ''' Compute mean and standard deviation of datatype from log precised in input.
        It returns a dictionnary with "MEAN" and "STD" keys with the values extracted.
        '''
        mean = np.zeros((NDIM[dataType]))
        std = np.zeros((NDIM[dataType]))

        if dataType == "END_EFFECTOR":

            endEffectorVel = computeDerivative(log.time, log.optitrackData.endEffector_position)
            endEffectorVel = cleanDerivative(endEffectorVel)
            mean_endEffectorVel_x, std_endEffectorVel_x = np.mean(endEffectorVel[:,0]), np.std(endEffectorVel[:,0])
            mean_endEffectorVel_y, std_endEffectorVel_y = np.mean(endEffectorVel[:,1]), np.std(endEffectorVel[:,1])
            mean_endEffectorVel_z, std_endEffectorVel_z = np.mean(endEffectorVel[:,2]), np.std(endEffectorVel[:,2])

            mean = [mean_endEffectorVel_x, mean_endEffectorVel_y, mean_endEffectorVel_z]
            std = [std_endEffectorVel_x, std_endEffectorVel_y, std_endEffectorVel_z]

        if dataType == "PROTHESIS_ENC":
            mean_flexExt, std_flexExt = np.mean(log.flexExt_position), np.std(log.flexExt_position)
            mean_pronoSup, std_pronoSup = np.mean(log.pronoSup_position), np.std(log.pronoSup_position)

            mean = [mean_flexExt, mean_pronoSup]
            std = [std_flexExt, std_pronoSup]

        if dataType == "CHEST":
            mean_chest_x, std_chest_x = np.mean(log.chest_rotation[-LAST_DATA:,0]), np.std(log.chest_rotation[-LAST_DATA:,0])
            mean_chest_y, std_chest_y = np.mean(log.chest_rotation[-LAST_DATA:,1]), np.std(log.chest_rotation[-LAST_DATA:,1])
            mean_chest_z, std_chest_z = np.mean(log.chest_rotation[-LAST_DATA:,2]), np.std(log.chest_rotation[-LAST_DATA:,2])

            mean = [mean_chest_x, mean_chest_y, mean_chest_z]
            std = [std_chest_x, std_chest_y, std_chest_z]

        if dataType == "SHOULDER":
            mean_shoulder_x, std_shoulder_x = np.mean(log.optitrackData.shoulder_position[-LAST_DATA:,0]), np.std(log.optitrackData.shoulder_position[-LAST_DATA:,0])
            mean_shoulder_y, std_shoulder_y = np.mean(log.optitrackData.shoulder_position[-LAST_DATA:,1]), np.std(log.optitrackData.shoulder_position[-LAST_DATA:,1])
            mean_shoulder_z, std_shoulder_z = np.mean(log.optitrackData.shoulder_position[-LAST_DATA:,2]), np.std(log.optitrackData.shoulder_position[-LAST_DATA:,2])

            mean = [mean_shoulder_x, mean_shoulder_y, mean_shoulder_z]
            std = [std_shoulder_x, std_shoulder_y, std_shoulder_z]

        if dataType == "ELBOW":
            mean_elbow_x, std_elbow_x = np.mean(log.optitrackData.elbow_position[-LAST_DATA:,0]), np.std(log.optitrackData.elbow_position[-LAST_DATA:,0])
            mean_elbow_y, std_elbow_y = np.mean(log.optitrackData.elbow_position[-LAST_DATA:,1]), np.std(log.optitrackData.elbow_position[-LAST_DATA:,1])
            mean_elbow_z, std_elbow_z = np.mean(log.optitrackData.elbow_position[-LAST_DATA:,2]), np.std(log.optitrackData.elbow_position[-LAST_DATA:,2])

            mean = [mean_elbow_x, mean_elbow_y, mean_elbow_z]
            std = [std_elbow_x, std_elbow_y, std_elbow_z]

        else :
            Warning("dataType unrecognized")


        return mean,std

    def compute_amplitudes(self,log,dataType):

        if dataType == "END_EFFECTOR":
            amp_endEffector_x = max(log.optitrackData.endEffector_position[:,0]) - min(log.optitrackData.endEffector_position[:,0])
            amp_endEffector_y = max(log.optitrackData.endEffector_position[:,1]) - min(log.optitrackData.endEffector_position[:,1])
            amp_endEffector_z = max(log.optitrackData.endEffector_position[:,2]) - min(log.optitrackData.endEffector_position[:,2])

            return np.array([amp_endEffector_x, amp_endEffector_y, amp_endEffector_z])

        if dataType == "PROTHESIS_ENC":
            amp_flexExt = max(log.flexExt_position) - min(log.flexExt_position)
            amp_pronoSup = max(log.pronoSup_position) - min(log.pronoSup_position)

            return np.array([amp_flexExt, amp_pronoSup])

        if dataType == "PROTHESIS_VEL":
            amp_flexExt_vel = max(log.flexExt_velocity) - min(log.flexExt_velocity)
            amp_pronoSup_vel = max(log.pronoSup_velocity) - min(log.pronoSup_velocity)

            return np.array([amp_flexExt_vel, amp_pronoSup_vel])

        if dataType == "PROTHESIS_IMU":
            amp_flexExt_imu = max(log.flexExt_imuArm) - min(log.flexExt_imuArm)
            amp_pronoSup_imu = max(log.pronoSup_imuArm) - min(log.pronoSup_imuArm)

            return np.array([amp_flexExt_imu, amp_pronoSup_imu])

        if dataType == "CHEST":
            amp_chest_x = max(log.chest_rotation[:,0]) - min(log.chest_rotation[:,0])
            amp_chest_y = max(log.chest_rotation[:,1]) - min(log.chest_rotation[:,1])
            amp_chest_z = max(log.chest_rotation[:,2]) - min(log.chest_rotation[:,2])

            return np.array([amp_chest_x, amp_chest_y, amp_chest_z])

        if dataType == "SHOULDER":
            amp_shoulder_x = max(log.optitrackData.shoulder_position[:,0]) - min(log.optitrackData.shoulder_position[:,0])
            amp_shoulder_y = max(log.optitrackData.shoulder_position[:,1]) - min(log.optitrackData.shoulder_position[:,1])
            amp_shoulder_z = max(log.optitrackData.shoulder_position[:,2]) - min(log.optitrackData.shoulder_position[:,2])

            return np.array([amp_shoulder_x, amp_shoulder_y, amp_shoulder_z])

        if dataType == "ELBOW":
            amp_elbow_x = max(log.optitrackData.elbow_position[:,0]) - min(log.optitrackData.elbow_position[:,0])
            amp_elbow_y = max(log.optitrackData.elbow_position[:,1]) - min(log.optitrackData.elbow_position[:,1])
            amp_elbow_z = max(log.optitrackData.elbow_position[:,2]) - min(log.optitrackData.elbow_position[:,2])

            return np.array([amp_elbow_x, amp_elbow_y, amp_elbow_z])

        if dataType == "ELBOW_OVERTURE":
            ampElbowOverture = max(log.optitrackData.elbowOverture) - min(log.optitrackData.elbowOverture)

            return np.array([ampElbowOverture])

        if dataType == "HIP":
            ampHipHeight = max(log.optitrackData.hip_position[:,2]) - min(log.optitrackData.hip_position[:,2])

            return np.array([ampHipHeight])

        else :
            Warning("dataType unrecognized")
            return []

    def extractData(self, log, datatype):
        ''' This function extracts type of data from a log given the type researched.
        The nature of outputs depends on the type of data extracted '''

        if datatype == "PROTHESIS_IMU":
            return np.array([log.flexExt_imuArm , log.pronoSup_imuArm]).transpose(), []

        if datatype == "PROTHESIS_VEL":
            return np.array([log.flexExt_velocity, log.pronoSup_velocity]).transpose(), []

        if datatype == "PROTHESIS_ENC":
            return np.array([log.flexExt_position, log.pronoSup_position]).transpose(), []

        if datatype == "END_EFFECTOR":
            return log.optitrackData.endEffector_position, log.optitrackData.endEffector_rotation

        if datatype == "CHEST":
            return log.chest_rotation,[]

        if datatype == "SHOULDER":
            return log.optitrackData.shoulder_position, log.optitrackData.shoulder_rotation

        if datatype == "ELBOW":
            return log.optitrackData.elbow_position, log.optitrackData.elbow_rotation

        if datatype == "ELBOW_OVERTURE":
            return log.optitrackData.elbowOverture,[]

        if datatype == "HIP":
            return log.optitrackData.hip_position[:,2],[]

        if datatype == "END_EFFECTOR_VEL":
            return log.optitrackData.endEffector_velNorm,[]

        if datatype == "FLEXOR_USE":
            return log.flexorUse,[]

        if datatype == "ROTATOR_USE":
            return log.rotatorUse,[]

        if datatype == "COORDINATION":
            return log.coordination, []

        else:
            Warning("Problem with Datatype. Returning none")
            return None

    def compute_means_and_std_over_targets(self,*dataIn):

        '''This function takes as input a collection of arrays (of the same dimensions/shape). It returns a "mean" array that is the average
        of arrays passed into arguments. With the same shape as them. It also returns the standard deviation
        It is assumed that the data will have the same number of samples '''

        if dataIn[0].ndim == 1:
            nSamples = len(dataIn[0]) # Normally equals to 5000
            res_mean = np.zeros(nSamples)
            res_std = np.zeros(nSamples)

            # We store every dataIn elements in a container so that we can compute mean and std
            dataContainer = np.zeros((len(dataIn), nSamples))
            for idata in range(len(dataIn)):
                dataContainer[idata] = dataIn[idata]

            # We compute mean and std sample by sample
            for sample in range(nSamples):
                res_mean[sample] = np.mean(dataContainer[:,sample])
                res_std[sample] = np.std(dataContainer[:,sample])

        else: # We assume 2-dimensional array
            nSamples, nAxis = dataIn[0].shape
            res_mean = np.zeros((nSamples,nAxis))
            res_std = np.zeros((nSamples,nAxis))
            for iAxis in range(nAxis):
                res_mean[:,iAxis], res_std[:,iAxis] = self.compute_means_and_std_over_targets(*(data[:,iAxis] for data in dataIn))

        return res_mean, res_std

    def computeGlobalDataOverTargets(self,targetNum:int, datatype, logtypes=LOGTYPES_EXP):

        dataList = {logtype: [] for logtype in logtypes}
        means = {logtype: [] for logtype in logtypes}
        std = {logtype: [] for logtype in logtypes}

        for trial in self.logNames:
            log = Log(self.location + "/", trial)
            if log.trialNumber in TARGETS_IDX[targetNum]:
                dataExtracted,dataRot = self.extractData(log,datatype)
                dataFormatted = dataExtracted if datatype in ALREADY_FORMATTED else formatData(log.time,dataExtracted)
                if logtypes == LOGTYPES_EXP and log.type == "NONE":
                    dataList[log.type + str(log.expNumber)].append(dataFormatted)
                else :
                    dataList[log.type].append(dataFormatted)

        # Computing Means and std
        for logtype in logtypes:
            means[logtype], std[logtype] = self.compute_means_and_std_over_targets(*(data for data in dataList[logtype]))

        return means, std

    def computeGlobalDurationsOverTargets(self,targetNum,logtypes=LOGTYPES_EXP):
        durations = {logtype: [] for logtype in logtypes}
        mean = {logtype: [] for logtype in logtypes}
        std = {logtype: [] for logtype in logtypes}

        for trial in self.logNames:
            log = Log(self.location + "/", trial)
            if log.trialNumber in TARGETS_IDX[targetNum]:
                duration = log.time[-1]/1000

                if logtypes == LOGTYPES_EXP and log.type == "NONE":
                    durations[log.type + str(log.expNumber)].append(duration)
                else :
                    durations[log.type].append(duration)

        # Computing means and stds
        for logtype in logtypes:
            mean[logtype] = np.mean(durations[logtype])
            std[logtype] = np.std( durations[logtype])

        return mean, std

    def computeGlobalAmplitudeOverTargets(self, targetNum:int, datatype, logtypes = LOGTYPES):

        amplitudes = {logtype:[] for logtype in logtypes}
        amplitudeMeans = {logtype:[] for logtype in logtypes}

        for trial in self.logNames:
            log = Log(self.location + "/", trial)
            if log.trialNumber in TARGETS_IDX[targetNum]:
                amplitudes[log.type].append(self.compute_amplitudes(log, datatype))

        for logtype in logtypes:
            amplitudeMeans[logtype], std = self.compute_means_and_std_over_targets(*(data for data in amplitudes[logtype]))

        return amplitudeMeans

    def getGlobalMetricsOverTargets(self):

        self.globalMetricsTargets = {target:{datatypes:{"mean" : {}, "std" : {}}
                                            for datatypes in DATATYPES}
                                            for target in range(1,10)}
        for target in range(1,10):
            print("Computing results for target ", target)
            for datatype in DATATYPES:
                self.globalMetricsTargets[target][datatype]["mean"], self.globalMetricsTargets[target][datatype]["std"] = self.computeGlobalDataOverTargets(target, datatype)

    def get_global_durations(self):
        return self.durations["GLOBAL"]

    def get_ccc_durations(self):
        return self.durations["CCC"]

    def get_myo_durations(self):
        return self.durations["MYO"]

    def get_none_durations(self):
        return self.durations["NONE"]


class Log:

    def __init__(self, location, logName) -> None:

        self.type = logName.split('_')[0] # Get the type of the log (NONE,CCC,MYO) using its name
        self.expNumber = int(logName.split('_')[1][3])
        self.trialNumber = int(logName.split('_')[2].split('.')[0])

        self.label = logName.strip(".txt") # Create a label used for plots
        self.color = random.choice(COLORS) # Choose a random color from the predefined for plots

        self.file = np.loadtxt(location+logName,dtype=float, delimiter=None)

        self.time = self.file[:,0]

        # Kinematic features
        self.pronoSup_position,self.flexExt_position = self.file[:,1],self.file[:,2]
        self.pronoSup_velocity, self.flexExt_velocity = self.file[:,3], self.file[:,4]

        # Imu data
        self.pronoSup_imuArm, self.flexExt_imuArm = self.file[:,5], self.file[:,6]
        self.imuChestQuaternion = self.file[:,7:11]
        self.convertIMUdata()

        self.beginIdxForOptitrack = 11

        if self.type == "CCC":
            self.topButton = self.file[:,11]
            self.beginIdxForOptitrack = 12

        if self.type == "MYO" :
            # Button activation
            self.leftButton, self.rightButton = self.file[:,11],self.file[:,12]
            self.topButton, self.bottomButton = self.file[:,13],self.file[:,14]
            self.beginIdxForOptitrack = 15

        self.optitrackData = OptitrackData(INFOS_RIGID_BODIES,self)
        self.computeCoordination()

    def convertIMUdata(self):
        ''' Convert quaternion data of chest IMU into rotation matrixes'''

        ndata = len(self.file)
        self.chest_rotation = np.zeros((ndata,3)) # Initialization
        for idata in range(ndata):
            self.chest_rotation[idata] = euler_from_quaternion(self.imuChestQuaternion[idata,:])

    def computeCoordination(self):
        '''This function computes the use of degrees of freedom of the prothesis and their co-use with the arm movement '''
        ''' We use formatted version of velocity data to avoid filtering issues of binary data'''

        # Computation of formatted versions
        flexExtVel_formatted = formatData(self.time, self.flexExt_velocity)
        pronoSupVel_formatted = formatData(self.time, self.pronoSup_velocity)
        endEffectorVel_formatted = formatData(self.time, self.optitrackData.endEffector_velNorm)

        # Computation of use of DoF
        self.flexorUse = np.array([int(np.abs(value) > VEL_THRESHOLD["FLEXOR"]) for value in flexExtVel_formatted])
        self.rotatorUse = np.array([int(np.abs(value) > VEL_THRESHOLD["ROTATOR"]) for value in pronoSupVel_formatted])
        self.endEffectorMovement = np.array([int(np.abs(value) > VEL_THRESHOLD["END_EFFECTOR"]) for value in endEffectorVel_formatted])
        self.coordination = np.multiply(self.endEffectorMovement, 0.5*(self.flexorUse +self.rotatorUse))


class LogViewer:

    def __init__(self) -> None:
        global INFOS_RIGID_BODIES
        self.nb_rigidBodies = len(INFOS_RIGID_BODIES.items()); # Number of rigid bodies tracked
        self.orderToDisplay = [0,1,2,3] # The order optitrack data they will be displayed in figures. The numbers correspond to the IDs.

        ## Creating figures
        self.angularDataFigure = plt.figure()
        self.angularDataFigure.canvas.manager.set_window_title('Angular positions and velocities')

        self.armImuDataFigure = plt.figure()
        self.armImuDataFigure.canvas.manager.set_window_title('Prothesis orientation')

        self.chestImuDataFigure = plt.figure()
        self.chestImuDataFigure.canvas.manager.set_window_title('Chest orientation')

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

        self.shoulderElbowCompFigure = plt.figure()
        self.shoulderElbowCompFigure.canvas.manager.set_window_title('Shoulder and elbow compensations')

        self.torsoCompFigure = plt.figure()
        self.torsoCompFigure.canvas.manager.set_window_title('Torso compensation')

        self.durationsFigure = plt.figure()
        self.durationsFigure.canvas.manager.set_window_title("Evolution of durations")

        self.amplitudeProthesisFigure = plt.figure()
        self.amplitudeProthesisFigure.canvas.manager.set_window_title("Amplitudes of movement of prothesis")

        self.amplitudeEndEffectorFigure = plt.figure()
        self.amplitudeEndEffectorFigure.canvas.manager.set_window_title("Amplitudes of movement of end effector")

        self.amplitudeChestFigure = plt.figure()
        self.amplitudeChestFigure.canvas.manager.set_window_title("Amplitudes of movement of chest")

        self.amplitudeShoulderFigure = plt.figure()
        self.amplitudeShoulderFigure.canvas.manager.set_window_title("Amplitudes of movement of shoulder")

        self.amplitudeElbowFigure = plt.figure()
        self.amplitudeElbowFigure.canvas.manager.set_window_title("Amplitudes of movement of elbow")

        self.endEffectorVelocityFigure = plt.figure()
        self.endEffectorVelocityFigure.canvas.manager.set_window_title("End effector velocity")

        self.endEffectorTrajectoryFigure = plt.figure()
        self.endEffectorVelocityFigure.canvas.manager.set_window_title("End effector trajectory effiency")



        # For global data over trials
        self.globalOverTrialsBodyPositionFigure = plt.figure()
        self.globalOverTrialsBodyPositionFigure.canvas.manager.set_window_title("Means of body position over trials")

        self.globalOverTrialsChestOrientationFigure = plt.figure()
        self.globalOverTrialsChestOrientationFigure.canvas.manager.set_window_title("Means of chest orientation over trials")

        self.globalOverTrialsEndEffectorVelocityFigure = plt.figure()
        self.globalOverTrialsEndEffectorVelocityFigure.canvas.manager.set_window_title("Means of End effector velocities")

        # For global data over targets
        self.globalOverTargetsBodyPositionFigure = plt.figure()
        self.globalOverTargetsBodyPositionFigure.canvas.manager.set_window_title("Means of body position over targets")

        self.globalOverTargetsChestOrientationFigure = plt.figure()
        self.globalOverTargetsChestOrientationFigure.canvas.manager.set_window_title("Means of chest orientation over targets")

        self.globalOverTargetsEndEffectorFigure = plt.figure()
        self.globalOverTargetsEndEffectorFigure.canvas.manager.set_window_title("Means of End effector position over targets")


        ## Creating subfigures
        self.subFiguresAngularPositions = self.angularDataFigure.subfigures(1,2)
        self.subFiguresOptitrackPositionData = self.optitrackPositionDataFigure.subfigures(1,self.nb_rigidBodies)
        self.subFiguresOptitrackRotationData = self.optitrackRotationDataFigure.subfigures(1,self.nb_rigidBodies)
        self.subFiguresShoulderElbowComp = self.shoulderElbowCompFigure.subfigures(1,1)

        # For amplitude data
        self.subFiguresAmplitudeProthesis = self.amplitudeProthesisFigure.subfigures(2,1)
        self.subFiguresAmplitudeEndEffector = self.amplitudeEndEffectorFigure.subfigures(2,1)
        self.subFiguresAmplitudeChest = self.amplitudeChestFigure.subfigures(2,1)
        self.subFiguresAmplitudeShoulder = self.amplitudeShoulderFigure.subfigures(2,1)
        self.subFiguresAmplitudeElbow = self.amplitudeElbowFigure.subfigures(2,1)

        # For global data over trials
        self.subFiguresGlobalOverTrialsBodyPosition = self.globalOverTrialsBodyPositionFigure.subfigures(1,2)

        # For global data over targets
        self.subFiguresGlobalOverTargetsBodyPosition = self.globalOverTargetsBodyPositionFigure.subfigures(1,2)

        # For end effector trajectory
        self.subFiguresEndEffectorTrajectory = self.endEffectorTrajectoryFigure.subfigures(1,3)

        ## Creating axes
        # Angular positions
        self.ax_pronosup = self.subFiguresAngularPositions[0].subplots(2,1,sharex = 'all')
        self.ax_flexExt = self.subFiguresAngularPositions[1].subplots(2,1,sharex = 'all')

        # For IMUs
        self.ax_armImu = self.armImuDataFigure.subplots(1,2,sharex = 'all')
        self.ax_chestImu = self.chestImuDataFigure.subplots(1,3,sharex='all')

        # For optitrack data
        self.ax_prothesis_pos = self.subFiguresOptitrackPositionData[0].subplots(3,1,sharex = 'all')
        self.ax_shoulder_pos = self.subFiguresOptitrackPositionData[1].subplots(3,1,sharex = 'all')
        self.ax_elbow_pos = self.subFiguresOptitrackPositionData[2].subplots(3,1,sharex = 'all')
        self.ax_hip_pos = self.subFiguresOptitrackPositionData[3].subplots(3,1,sharex = 'all')

        self.ax_prothesis_rot = self.subFiguresOptitrackRotationData[0].subplots(3,1,sharex = 'all')
        self.ax_shoulder_rot = self.subFiguresOptitrackRotationData[1].subplots(3,1,sharex = 'all')
        self.ax_elbow_rot = self.subFiguresOptitrackRotationData[2].subplots(3,1,sharex = 'all')
        self.ax_hip_rot = self.subFiguresOptitrackRotationData[3].subplots(3,1,sharex = 'all')

        self.ax_shoulderElbowComp = self.subFiguresShoulderElbowComp.subplots(1,2,sharex='all')
        self.ax_torsoComp = self.torsoCompFigure.subplots(1,1)

        # For durations
        self.ax_durations = self.durationsFigure.subplots(1,1)

        # For amplitudes data
        self.ax_amplitude_prothesis_values = self.subFiguresAmplitudeProthesis[0].subplots(1,2)
        self.ax_amplitude_prothesis_mean = self.subFiguresAmplitudeProthesis[1].subplots(1,2)

        self.ax_amplitude_endEffector_values = self.subFiguresAmplitudeEndEffector[0].subplots(1,3)
        self.ax_amplitude_endEffector_mean = self.subFiguresAmplitudeEndEffector[1].subplots(1,3)

        self.ax_amplitude_chest_values = self.subFiguresAmplitudeChest[0].subplots(1,3)
        self.ax_amplitude_chest_mean = self.subFiguresAmplitudeChest[1].subplots(1,3)

        self.ax_amplitude_shoulder_values = self.subFiguresAmplitudeShoulder[0].subplots(1,3)
        self.ax_amplitude_shoulder_mean = self.subFiguresAmplitudeShoulder[1].subplots(1,3)

        self.ax_amplitude_elbow_values = self.subFiguresAmplitudeElbow[0].subplots(1,3)
        self.ax_amplitude_elbow_mean = self.subFiguresAmplitudeElbow[1].subplots(1,3)

        #End effector velocity
        self.ax_endEffector_velocity = self.endEffectorVelocityFigure.subplots(1,4)

        # For global data over trials
        self.ax_globalOverTrials_shoulder= self.subFiguresGlobalOverTrialsBodyPosition[0].subplots(3,1)
        self.ax_globalOverTrials_elbow = self.subFiguresGlobalOverTrialsBodyPosition[1].subplots(3,1)
        self.ax_globalOverTrials_chest = self.globalOverTrialsChestOrientationFigure.subplots(1,3)
        self.ax_globalOverTrials_endEffector = self.globalOverTrialsEndEffectorVelocityFigure.subplots(1,3)

        # For global data over targets
        self.ax_globalOverTargets_shoulder= self.subFiguresGlobalOverTargetsBodyPosition[0].subplots(3,1)
        self.ax_globalOverTargets_elbow = self.subFiguresGlobalOverTargetsBodyPosition[1].subplots(3,1)
        self.ax_globalOverTargets_chest = self.globalOverTargetsChestOrientationFigure.subplots(1,3)
        self.ax_globalOverTargets_endEffector = self.globalOverTargetsEndEffectorFigure.subplots(1,3)

        # For end effector efficiency
        self.ax_endEffector_linear_trajectory = self.subFiguresEndEffectorTrajectory[0].add_subplot(projection = '3d')
        self.ax_endEffector_angular_trajectory = self.subFiguresEndEffectorTrajectory[1].add_subplot(projection = "3d")
        self.ax_endEffector_trajectory_effiency = self.subFiguresEndEffectorTrajectory[2].subplots()

    def formatFigures(self):
        '''Set the background color of figures and global labels for figures '''

        ## Set common characteristics for all subfigures
        # Background color
        self.subFiguresAngularPositions[0].set_facecolor('#CCCCCC')
        self.subFiguresAngularPositions[1].set_facecolor('#CCCCCC')
        self.subFiguresShoulderElbowComp.set_facecolor('#CCCCCC')
        self.subFiguresShoulderElbowComp.set_facecolor('#CCCCCC')
        self.subFiguresAmplitudeProthesis[0].set_facecolor('#CCCCCC')
        self.subFiguresAmplitudeProthesis[1].set_facecolor('#CCCCCC')
        self.subFiguresAmplitudeEndEffector[0].set_facecolor('#CCCCCC')
        self.subFiguresAmplitudeEndEffector[1].set_facecolor('#CCCCCC')
        self.subFiguresAmplitudeChest[0].set_facecolor('#CCCCCC')
        self.subFiguresAmplitudeChest[1].set_facecolor('#CCCCCC')
        self.subFiguresAmplitudeShoulder[0].set_facecolor('#CCCCCC')
        self.subFiguresAmplitudeShoulder[1].set_facecolor('#CCCCCC')
        self.subFiguresAmplitudeElbow[0].set_facecolor('#CCCCCC')
        self.subFiguresAmplitudeElbow[1].set_facecolor('#CCCCCC')
        self.subFiguresGlobalOverTrialsBodyPosition[0].set_facecolor('#CCCCCC')
        self.subFiguresGlobalOverTrialsBodyPosition[1].set_facecolor('#CCCCCC')
        self.subFiguresGlobalOverTargetsBodyPosition[0].set_facecolor('#CCCCCC')
        self.subFiguresGlobalOverTargetsBodyPosition[1].set_facecolor('#CCCCCC')

        # Label for x-axis
        self.subFiguresAngularPositions[0].supxlabel('Time (ms)')
        self.subFiguresAngularPositions[1].supxlabel('Time (ms)')
        self.subFiguresShoulderElbowComp.supxlabel('Time (ms)')
        self.subFiguresShoulderElbowComp.supxlabel('Time (ms)')
        self.subFiguresAmplitudeProthesis[0].supxlabel('Trials')
        self.subFiguresAmplitudeEndEffector[0].supxlabel('Trials')
        self.subFiguresAmplitudeChest[0].supxlabel('Trials')
        self.subFiguresAmplitudeShoulder[0].supxlabel('Trials')
        self.subFiguresAmplitudeElbow[0].supxlabel('Trials')
        self.subFiguresGlobalOverTrialsBodyPosition[0].supxlabel('Trials')
        self.subFiguresGlobalOverTrialsBodyPosition[1].supxlabel('Trials')

        self.subFiguresGlobalOverTargetsBodyPosition[0].supxlabel('Completion of task (%)')
        self.subFiguresGlobalOverTargetsBodyPosition[1].supxlabel('Completion of task (%)')

        # Doing the same for Optitrack data in a single loop
        for idRB in range(self.nb_rigidBodies):
            self.subFiguresOptitrackPositionData[idRB].set_facecolor('#CCCCCC')
            self.subFiguresOptitrackPositionData[idRB].supxlabel("Time (ms)")
            self.subFiguresOptitrackRotationData[idRB].set_facecolor('#CCCCCC')
            self.subFiguresOptitrackRotationData[idRB].supxlabel("Time (ms)")

        self.subFiguresEndEffectorTrajectory[0].set_facecolor('#CCCCCC')
        self.subFiguresEndEffectorTrajectory[1].set_facecolor('#CCCCCC')
        self.subFiguresEndEffectorTrajectory[2].set_facecolor('#CCCCCC')

        # Doing the same for data without subfigures
        self.buttonActivationFigure.set_facecolor('#CCCCCC')
        self.buttonActivationFigure.supxlabel('Time (ms)')
        self.cccActivationFigure.set_facecolor('#CCCCCC')
        self.cccActivationFigure.supxlabel('Time (ms)')

        self.torsoCompFigure.set_facecolor('#CCCCCC')
        self.torsoCompFigure.supxlabel('Time (ms)')

        self.armImuDataFigure.set_facecolor('#CCCCCC')
        self.armImuDataFigure.supxlabel('Time (ms)')
        self.chestImuDataFigure.set_facecolor('#CCCCCC')
        self.chestImuDataFigure.supxlabel('Time (ms)')

        self.durationsFigure.set_facecolor("#CCCCCC")

        self.amplitudeProthesisFigure.set_facecolor('#CCCCCC')
        self.amplitudeProthesisFigure.supxlabel('Trials')
        self.amplitudeChestFigure.set_facecolor('#CCCCCC')
        self.amplitudeChestFigure.supxlabel('Trials')
        self.amplitudeShoulderFigure.set_facecolor('#CCCCCC')
        self.amplitudeShoulderFigure.supxlabel('Trials')
        self.amplitudeElbowFigure.set_facecolor('#CCCCCC')
        self.amplitudeElbowFigure.supxlabel('Trials')

        self.endEffectorVelocityFigure.set_facecolor('#CCCCCC')
        self.endEffectorVelocityFigure.supxlabel('Time (ms)')

        self.globalOverTrialsChestOrientationFigure.set_facecolor('#CCCCCC')
        self.globalOverTrialsEndEffectorVelocityFigure.set_facecolor('#CCCCCC')
        self.globalOverTrialsChestOrientationFigure.supxlabel("Trials")
        self.globalOverTrialsEndEffectorVelocityFigure.supxlabel("Trials")

        self.globalOverTargetsChestOrientationFigure.set_facecolor('#CCCCCC')
        self.globalOverTargetsEndEffectorFigure.set_facecolor('#CCCCCC')
        self.globalOverTargetsChestOrientationFigure.supxlabel("Completion of task (%)")
        self.globalOverTargetsEndEffectorFigure.supxlabel("Completion of task (%)")

    def setTitles(self):

        ## Set titles for subfigures
        self.subFiguresAngularPositions[0].suptitle('Prono-supination axis')
        self.subFiguresAngularPositions[1].suptitle('Flexion-Extension axis')

        self.subFiguresAmplitudeProthesis[0].suptitle('Values')
        self.subFiguresAmplitudeProthesis[1].suptitle('Mean and Standard deviation')

        self.subFiguresAmplitudeEndEffector[0].suptitle('Values')
        self.subFiguresAmplitudeEndEffector[1].suptitle('Mean and Standard deviation')

        self.subFiguresAmplitudeChest[0].suptitle('Values')
        self.subFiguresAmplitudeChest[1].suptitle('Mean and Standard deviation')

        self.subFiguresAmplitudeShoulder[0].suptitle('Values')
        self.subFiguresAmplitudeShoulder[1].suptitle('Mean and Standard deviation')

        self.subFiguresAmplitudeElbow[0].suptitle('Values')
        self.subFiguresAmplitudeElbow[1].suptitle('Mean and Standard deviation')

        self.ax_shoulderElbowComp[0].set_title('Shoulder height')
        self.ax_shoulderElbowComp[1].set_title('Elbow height')

        self.subFiguresGlobalOverTrialsBodyPosition[0].suptitle("Shoulder")
        self.subFiguresGlobalOverTrialsBodyPosition[1].suptitle("Elbow")

        self.subFiguresGlobalOverTargetsBodyPosition[0].suptitle("Shoulder")
        self.subFiguresGlobalOverTargetsBodyPosition[1].suptitle("Elbow")

        for idRB, iOrder in zip(self.orderToDisplay, range(self.nb_rigidBodies)):
            self.subFiguresOptitrackPositionData[iOrder].suptitle(INFOS_RIGID_BODIES[idRB])
            self.subFiguresOptitrackRotationData[iOrder].suptitle(INFOS_RIGID_BODIES[idRB])

        self.subFiguresEndEffectorTrajectory[0].suptitle("Linear trajectory")
        self.subFiguresEndEffectorTrajectory[1].suptitle("Angular trajectory")
        self.subFiguresEndEffectorTrajectory[2].suptitle("Efficiency")

        # For arm IMU
        self.ax_armImu[0].set(ylabel = 'Prono Supination (deg)')
        self.ax_armImu[0].grid()

        self.ax_armImu[1].set(ylabel = 'Flexion-Extension (deg)')
        self.ax_armImu[1].grid()


        # For chest IMU
        self.ax_chestImu[0].set(ylabel = 'Roll (deg)')
        self.ax_chestImu[0].grid()

        self.ax_chestImu[1].set(ylabel = 'Pitch (deg)')
        self.ax_chestImu[1].grid()

        self.ax_chestImu[2].set(ylabel = 'Yaw (deg)')
        self.ax_chestImu[2].grid()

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

        # Adding data for shoulder and elbow compensations
        self.ax_shoulderElbowComp[0].set(ylabel= 'Height (m)')
        self.ax_shoulderElbowComp[0].grid()
        self.ax_shoulderElbowComp[0].set_title('Shoulder height')

        self.ax_shoulderElbowComp[1].set(ylabel= 'Height (m)')
        self.ax_shoulderElbowComp[1].grid()
        self.ax_shoulderElbowComp[1].set_title('Elbow height')

        # Adding data for button activation
        self.axesbuttonActivation[0,0].set(title = 'Left button')
        self.axesbuttonActivation[0,1].set(title = 'Right button')
        self.axesbuttonActivation[1,0].set(title = 'Top button')
        self.axesbuttonActivation[1,1].set(title = 'Bottom button')
        self.axeCCCActivation.set(xlabel = 'Time (ms)', ylabel = 'Top button value')

        self.ax_durations.set(xlabel = 'Trial number', ylabel = "Duration")
        self.ax_durations.grid()

        # For amplitudes infos
        self.ax_amplitude_prothesis_values[0].set(ylabel = "ΔFlexExt (deg)")
        self.ax_amplitude_prothesis_values[0].grid()
        self.ax_amplitude_prothesis_values[1].set(ylabel = "ΔPronoSup (deg)")
        self.ax_amplitude_prothesis_values[1].grid()

        self.ax_amplitude_prothesis_mean[0].set(ylabel = "(deg)")
        self.ax_amplitude_prothesis_mean[0].grid()
        self.ax_amplitude_prothesis_mean[1].set(ylabel = "(deg)")
        self.ax_amplitude_prothesis_mean[1].grid()

        self.ax_amplitude_endEffector_values[0].set(ylabel = "ΔX (m)")
        self.ax_amplitude_endEffector_values[0].grid()
        self.ax_amplitude_endEffector_values[1].set(ylabel = "ΔY (m)")
        self.ax_amplitude_endEffector_values[1].grid()
        self.ax_amplitude_endEffector_values[2].set(ylabel = "ΔZ (m)")
        self.ax_amplitude_endEffector_values[2].grid()

        self.ax_amplitude_endEffector_mean[0].set(ylabel = "(m)")
        self.ax_amplitude_endEffector_mean[0].grid()
        self.ax_amplitude_endEffector_mean[1].set(ylabel = "(m)")
        self.ax_amplitude_endEffector_mean[1].grid()
        self.ax_amplitude_endEffector_mean[2].set(ylabel = "(m)")
        self.ax_amplitude_endEffector_mean[2].grid()

        self.ax_amplitude_chest_values[0].set(ylabel = "ΔRot(x) (deg)")
        self.ax_amplitude_chest_values[0].grid()
        self.ax_amplitude_chest_values[1].set(ylabel = "ΔRot(y) (deg)")
        self.ax_amplitude_chest_values[1].grid()
        self.ax_amplitude_chest_values[2].set(ylabel = "ΔRot(z) (deg)")
        self.ax_amplitude_chest_values[2].grid()

        self.ax_amplitude_chest_mean[0].set(ylabel = "(deg)")
        self.ax_amplitude_chest_mean[0].grid()
        self.ax_amplitude_chest_mean[1].set(ylabel = "(deg)")
        self.ax_amplitude_chest_mean[1].grid()
        self.ax_amplitude_chest_mean[2].set(ylabel = "(deg)")
        self.ax_amplitude_chest_mean[2].grid()

        self.ax_amplitude_shoulder_values[0].set(ylabel = "ΔX (m)")
        self.ax_amplitude_shoulder_values[0].grid()
        self.ax_amplitude_shoulder_values[1].set(ylabel = "ΔY (m)")
        self.ax_amplitude_shoulder_values[1].grid()
        self.ax_amplitude_shoulder_values[2].set(ylabel = "ΔZ (m)")
        self.ax_amplitude_shoulder_values[2].grid()

        self.ax_amplitude_shoulder_mean[0].set(ylabel = "(m)")
        self.ax_amplitude_shoulder_mean[0].grid()
        self.ax_amplitude_shoulder_mean[1].set(ylabel = "(m)")
        self.ax_amplitude_shoulder_mean[1].grid()
        self.ax_amplitude_shoulder_mean[2].set(ylabel = "(m)")
        self.ax_amplitude_shoulder_mean[2].grid()

        self.ax_amplitude_elbow_values[0].set(ylabel = "ΔX (m)")
        self.ax_amplitude_elbow_values[0].grid()
        self.ax_amplitude_elbow_values[1].set(ylabel = "ΔY (m)")
        self.ax_amplitude_elbow_values[1].grid()
        self.ax_amplitude_elbow_values[2].set(ylabel = "ΔZ (m)")
        self.ax_amplitude_elbow_values[2].grid()

        self.ax_amplitude_elbow_mean[0].set(ylabel = "(m)")
        self.ax_amplitude_elbow_mean[0].grid()
        self.ax_amplitude_elbow_mean[1].set(ylabel = "(m)")
        self.ax_amplitude_elbow_mean[1].grid()
        self.ax_amplitude_elbow_mean[2].set(ylabel = "(m)")
        self.ax_amplitude_elbow_mean[2].grid()

        # For end effector velocity
        self.ax_endEffector_velocity[0].set(ylabel = "Vx (m/s)")
        self.ax_endEffector_velocity[0].grid()
        self.ax_endEffector_velocity[1].set(ylabel = "Vy (m/s)")
        self.ax_endEffector_velocity[1].grid()
        self.ax_endEffector_velocity[2].set(ylabel = "Vz (m/s)")
        self.ax_endEffector_velocity[2].grid()
        self.ax_endEffector_velocity[3].set(ylabel = "|| V || (m/s)")
        self.ax_endEffector_velocity[3].grid()

        # For global infos
        self.ax_globalOverTrials_shoulder[0].set(ylabel = 'X (m)')
        self.ax_globalOverTrials_shoulder[0].grid()
        self.ax_globalOverTrials_shoulder[1].set(ylabel = 'Y (m)')
        self.ax_globalOverTrials_shoulder[1].grid()
        self.ax_globalOverTrials_shoulder[2].set(ylabel = 'Z (m)')
        self.ax_globalOverTrials_shoulder[2].grid()

        self.ax_globalOverTrials_elbow[0].set(ylabel = 'X (m)')
        self.ax_globalOverTrials_elbow[0].grid()
        self.ax_globalOverTrials_elbow[1].set(ylabel = 'Y (m)')
        self.ax_globalOverTrials_elbow[1].grid()
        self.ax_globalOverTrials_elbow[2].set(ylabel = 'Z (m)')
        self.ax_globalOverTrials_elbow[2].grid()

        self.ax_globalOverTrials_chest[0].set(ylabel = 'Rot(X) (deg)')
        self.ax_globalOverTrials_chest[0].grid()
        self.ax_globalOverTrials_chest[1].set(ylabel = 'Rot(Y) (deg)')
        self.ax_globalOverTrials_chest[1].grid()
        self.ax_globalOverTrials_chest[2].set(ylabel = 'Rot(Z) (deg)')
        self.ax_globalOverTrials_chest[2].grid()

        self.ax_globalOverTrials_endEffector[0].set(ylabel = 'Vx (m/s)')
        self.ax_globalOverTrials_endEffector[0].grid()
        self.ax_globalOverTrials_endEffector[1].set(ylabel = 'Vy (m/s)')
        self.ax_globalOverTrials_endEffector[1].grid()
        self.ax_globalOverTrials_endEffector[2].set(ylabel = 'Vz (m/s)')
        self.ax_globalOverTrials_endEffector[2].grid()

         # For global over trials infos
        self.ax_globalOverTargets_shoulder[0].set(ylabel = 'X (m)')
        self.ax_globalOverTargets_shoulder[0].grid()
        self.ax_globalOverTargets_shoulder[1].set(ylabel = 'Y (m)')
        self.ax_globalOverTargets_shoulder[1].grid()
        self.ax_globalOverTargets_shoulder[2].set(ylabel = 'Z (m)')
        self.ax_globalOverTargets_shoulder[2].grid()

        self.ax_globalOverTargets_elbow[0].set(ylabel = 'X (m)')
        self.ax_globalOverTargets_elbow[0].grid()
        self.ax_globalOverTargets_elbow[1].set(ylabel = 'Y (m)')
        self.ax_globalOverTargets_elbow[1].grid()
        self.ax_globalOverTargets_elbow[2].set(ylabel = 'Z (m)')
        self.ax_globalOverTargets_elbow[2].grid()

        self.ax_globalOverTargets_chest[0].set(ylabel = 'Rot(X) (deg)')
        self.ax_globalOverTargets_chest[0].grid()
        self.ax_globalOverTargets_chest[1].set(ylabel = 'Rot(Y) (deg)')
        self.ax_globalOverTargets_chest[1].grid()
        self.ax_globalOverTargets_chest[2].set(ylabel = 'Rot(Z) (deg)')
        self.ax_globalOverTargets_chest[2].grid()

        self.ax_globalOverTargets_endEffector[0].set(ylabel = 'Vx (m/s)')
        self.ax_globalOverTargets_endEffector[0].grid()
        self.ax_globalOverTargets_endEffector[1].set(ylabel = 'Vy (m/s)')
        self.ax_globalOverTargets_endEffector[1].grid()
        self.ax_globalOverTargets_endEffector[2].set(ylabel = 'Vz (m/s)')
        self.ax_globalOverTargets_endEffector[2].grid()

        self.ax_endEffector_linear_trajectory.set(xlabel = 'X (m)', ylabel = 'Y (m)', zlabel = 'Z (m)')
        self.ax_endEffector_angular_trajectory.set(xlabel = 'Roll (deg)', ylabel = 'Pitch (deg)', zlabel = 'Yaw (deg)')


class OptitrackData:

    def __init__(self, infos_rigid_bodies, log:Log) -> None:

        # Parameters
        IDs = list(infos_rigid_bodies.keys())
        names = list(infos_rigid_bodies.values())
        ndata = len(log.file) # Number of samples

        # Optitrack Data
        optitrackData = self.extract_data(IDs, log.file, log.beginIdxForOptitrack)

        # Extraction of Data for each Rigid Body.
        # As optitrack data are stored in the order of IDs, we find the ID of the wanted rigid Body by looking for its name
        hipData = optitrackData[IDs[names.index("Hip")]]
        endEffectorData = optitrackData[IDs[names.index("End Effector")]]
        elbowData = optitrackData[IDs[names.index("Elbow")]]
        shoulderData = optitrackData[IDs[names.index("Shoulder")]]

        # Position data are in x,y,z order and quaternion are qw,qx,qy,qz
        # Rotation data are in roll (around X), pitch (around Y) and yaw (around Z) order

        self.endEffector_position = endEffectorData[:,0:3]
        self.endEffector_velocity = computeVelocity(log.time, self.endEffector_position) # Velocity vector along x,y and z axis
        self.endEffector_velNorm = np.array([np.linalg.norm(self.endEffector_velocity[sample,:]) for sample in range(len(log.time))]) # Velocity norm over time

        endEffector_quaternion = endEffectorData[:,3:7]

        self.shoulder_position = shoulderData[:,0:3]
        shoulder_quaternion = shoulderData[:,3:7]

        self.elbow_position = elbowData[:,0:3]
        elbow_quaternion = elbowData[:,3:7]

        self.hip_position = hipData[:,0:3]
        hip_quaternion = hipData[:,3:7]

        ## Computing rotation angles
        self.endEffector_rotation = np.zeros((ndata,3))
        self.shoulder_rotation = np.zeros((ndata,3))
        self.elbow_rotation = np.zeros((ndata,3))
        self.hip_rotation = np.zeros((ndata,3))

        for idata in range(ndata):
            self.endEffector_rotation[idata] = euler_from_quaternion(endEffector_quaternion[idata,:])
            self.shoulder_rotation[idata] = euler_from_quaternion(shoulder_quaternion[idata,:])
            self.elbow_rotation[idata] = euler_from_quaternion(elbow_quaternion[idata,:])
            self.hip_rotation[idata] = euler_from_quaternion(hip_quaternion[idata,:])

        ## Computing elbow overture angle
        # Initial value is computed as the mean of the first values
        positionShoulder_ini = np.zeros(3)
        for iAxis in range(3):
            positionShoulder_ini[iAxis] = np.mean(self.shoulder_position[:BEGIN_DATA,iAxis])

        self.elbowOverture = np.zeros(len(log.time))
        for sample in range(len(log.time)):
            deltaY = positionShoulder_ini[1] - self.elbow_position[sample,1]
            deltaZ = positionShoulder_ini[2] - self.elbow_position[sample,2]
            self.elbowOverture[sample] = -np.degrees(np.arctan2(deltaY,deltaZ))


    def extract_data(self, IDs, logfile, beginIdx):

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

# ==== Utilitaries ====

def euler_from_quaternion(quat):
        """
        Convert a quaternion (expected format : w-x-y-z) into euler angles (roll, pitch, yaw)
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

def computeDerivative(time:np.array, position_array:np.array):
    '''The function takes as input a time vector and a "position" array.
    It will compute and return the derivative of the position array with respect to the time vector.
    If the position array is 2d, the derivative will be the derivative of the columns.'''

    nSamples = time.shape[0] # The number of rows
    dt = np.diff(time)/1000 # The time are written in milliseconds

    if position_array.ndim == 1:
        nAxis = 0
        velocity_array = np.zeros(nSamples)
        velocity_array[1:] = np.diff(position_array)/dt
        velocity_array[0] = velocity_array[1] # This way alows us to avoid the first point which is always aberrant while keeping the same number of rows for all vectors

    else:
        nAxis = position_array.shape[1]
        velocity_array = np.zeros((nSamples,nAxis))
        for iAxis in range(nAxis):
            velocity_array[1:,iAxis] = np.diff(position_array[:,iAxis])/dt
            velocity_array[0,iAxis] = velocity_array[1,iAxis]

    return velocity_array

def cleanDerivative(velocity_array:np.array):

    velocity_array_cleaned = np.zeros_like(velocity_array)
    if velocity_array.ndim == 1:
        velocity_array_cleaned[0] = velocity_array[0]
        for i in range(1,len(velocity_array)-1):
            if velocity_array[i] == 0:
                if velocity_array[i+1] == 0:
                    velocity_array_cleaned[i] = velocity_array[i-1]
                else:
                    velocity_array_cleaned[i] = np.mean([velocity_array_cleaned[i-1], velocity_array[i+1]])
            else:
                velocity_array_cleaned[i] = velocity_array[i]
        velocity_array_cleaned[-1] = velocity_array[-1]
    else:
        for iAxis in range(velocity_array.shape[1]):
            velocity_array_cleaned[:,iAxis] = cleanDerivative(velocity_array[:,iAxis])

    return velocity_array_cleaned

def computeVelocity(time:np.array, position:np.array):
    '''Compute the velocity from a position and a time vector.
    It also computes a new time vector with regularly spaced elements
    '''
    duration = time[-1]
    nb_Points = len(time)*1
    newTimeVector = np.linspace(time[1],time[-1], nb_Points)

    if position.ndim == 1:
        cs = scipy.interpolate.CubicSpline(time[1:], position[1:])
        position_cleaned = cs(newTimeVector) # This allows us to have clean and regularly spaced data
        position_filtered = filter_signal(position_cleaned) # Filter the signal before differenciating
        velocity = computeDerivative(newTimeVector, position_filtered)
    else:
        velocity = np.zeros((nb_Points,position.shape[1]))
        for iAxis in range(position.shape[1]):
            velocity[:,iAxis] = computeVelocity(time, position[:,iAxis])

    return velocity

def filter_signal(sig):
    # Parameters
    fe = 50 # Fréquence d'échantillonnage (Hz)
    f_nyq = fe/2 # Fréquence de Nyquist (Hz)
    fc = 4 # Doit être inférieur à 5Hz (fréquence du mouvement humain) (Hz

    # Initialisation filtre butterworth passe-bas
    b, a = signal.butter(4, fc/f_nyq, 'low', analog=False)

    # Application du filtre
    sig_filtered = signal.filtfilt(b, a, sig)

    return sig_filtered

def formatData(time, values, nSamples=NSAMPLES):

        '''This function changes any array of data into an array of nSamples samples.
        So that every piece of data have the same size'''

        if values.ndim == 1:
            timeExtended = np.linspace(time[1],time[-1],nSamples) # Create regularly spaced time vector of nSamples elements
            cs = scipy.interpolate.CubicSpline(time, values)
            valuesFormatted = cs(timeExtended)

        else : # We assume 2-dimensional array
            valuesFormatted = np.zeros((nSamples, values.shape[1]))
            for iAxis in range(values.shape[1]):
                valuesFormatted[:,iAxis] = formatData(time,values[:,iAxis])

        return valuesFormatted