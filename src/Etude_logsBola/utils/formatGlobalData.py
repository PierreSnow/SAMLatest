from LogStudy import *

set1 = [2, 5, 6, 9, 1, 7, 4, 3, 8, 4, 2, 8, 1, 7, 6, 9, 5, 3, 8, 5, 2, 3, 7, 4, 1, 6, 9]
TARGETS_IDX = {}
for target in range(1,10):
    index = [i+1 for i,e in enumerate(set1) if e==target]
    TARGETS_IDX[target] = index
NSAMPLES = 5000
timePercentage = np.linspace(0,100,NSAMPLES)

def computeGlobalDataOverTargets(targetNum:int, patient:Patient, datatype):

    dataList = {logtype: [] for logtype in LOGTYPES}
    means = {logtype: [] for logtype in LOGTYPES}
    std = {logtype: [] for logtype in LOGTYPES}

    for trial in patient.logNames:
        log = Log(patient.location + "/", trial)
        if log.trialNumber in TARGETS_IDX[targetNum]:
            dataExtracted,dataRot = extractData(log,datatype)
            dataFormatted = formatData(log.time,dataExtracted)
            dataList[log.type].append(dataFormatted)

    # Computing Means and std
    for logtype in LOGTYPES:
        means[logtype], std[logtype] = computeDataMeans(*(data for data in dataList[logtype]))

    return means, std

def extractData(log:Log, datatype):
    ''' This function extracts type of data from a log given the type researched.
    The nature of outputs depends on the type of data extracted '''

    if datatype == "PROTHESIS":
        return log.flexExt_imuArm, log.pronoSup_imuArm

    elif datatype == "END_EFFECTOR":
        return log.optitrackData.endEffector_position, log.optitrackData.endEffector_rotation

    elif datatype == "CHEST":
        return log.chest_rotation,[]

    elif datatype == "SHOULDER":
        return log.optitrackData.shoulder_position, log.optitrackData.shoulder_rotation

    elif datatype == "ELBOW":
        return log.optitrackData.elbow_position, log.optitrackData.elbow_rotation
    else:
        Warning("Problem with Datatype. Returning none")
        return None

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


def computeDataMeans(*dataIn):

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

        return res_mean, res_std

    else: # We assume 2-dimensional array
        nSamples, nAxis = dataIn[0].shape
        res_mean = np.zeros((nSamples,nAxis))
        res_std = np.zeros((nSamples,nAxis))
        for iAxis in range(nAxis):
            res_mean[:,iAxis], res_std[:,iAxis] = computeDataMeans(*(data[:,iAxis] for data in dataIn))

        return res_mean, res_std
