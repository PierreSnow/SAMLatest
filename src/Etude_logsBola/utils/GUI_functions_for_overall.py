from LogStudy import *
from copy import deepcopy
import csv

CAMPAIGN_FOLDER = "/home/boladji/Bureau/Campagne"

def createDurationsCSVFile():
    patient_list = os.listdir(CAMPAIGN_FOLDER)
    patient_list = sorted(patient_list, key=lambda x: (int(x.split('_')[1])))

    with open('Duration.csv', 'w', newline='') as file:
        writer = csv.writer(file)
        writer.writerow(["Durations", "Control strategy" , "Participant Number", "Target number"])
        for patientLocation in patient_list:
            currentPatient = Patient(CAMPAIGN_FOLDER + "/" + patientLocation)
            print("Calculating data for Patient", currentPatient.number)
            for targetNumber in range(1,10):
                duration_mean, duration_std = currentPatient.computeGlobalDurationsOverTargets(targetNumber)
                for logtype in LOGTYPES_EXP:
                    writer.writerow([duration_mean[logtype], logtype , currentPatient.number, targetNumber])


def compute_overall_data_over_targets(CAMPAIGN_FOLDER,targetNum,datatype):
    patient_list = os.listdir(CAMPAIGN_FOLDER)
    patient_list = sorted(patient_list, key=lambda x: (int(x.split('_')[1])))
    dataAggregated = {pNum: {dataType:{logType:{} for logType in LOGTYPES_EXP}
                            for dataType in DATATYPES}
                            for pNum in range(1,24)}
    for patientLocation in patient_list:
        currentPatient = Patient(CAMPAIGN_FOLDER + "/" + patientLocation)
        print("Calculating data for Patient ", currentPatient.number)

        means, stds = currentPatient.computeGlobalDataOverTargets(targetNum, datatype) #Array of means/ stds for a given target
        nDIM = NDIM[datatype] # The number of dimensions of the current datatype
        globalMean, globalStd = np.zeros((1,nDIM)), np.zeros((1,nDIM)) # Initialization of mean of means and std of means

        for logtype in LOGTYPES_EXP:
            for iAxis in range(nDIM):
                globalMean[0,iAxis], globalStd[0,iAxis] = np.mean(means[logtype][:,iAxis]), np.std(means[logtype][:,iAxis])

            GM = deepcopy(globalMean)
            GS = deepcopy(globalStd)
            dataAggregated[currentPatient.number][datatype][logtype] = {"MEAN": GM, "STD": GS}

    return dataAggregated


def show_overall_data_overTargets(targetNum, datatype,ax):
    data = compute_overall_data_over_targets(CAMPAIGN_FOLDER, targetNum, datatype)

    for iAxis in range(NDIM[datatype]):
        for patientNum in range(1,24):
            decal = 0
            for logtype in LOGTYPES_EXP:
                ax[iAxis].errorbar(patientNum + decal, data[patientNum][datatype][logtype]["MEAN"][:,iAxis], data[patientNum][datatype][logtype]["STD"][:,iAxis],
                            marker = "o", color = colorsData[logtype])
                decal+=0.1
        ax[iAxis].grid()
        ax[iAxis].legend()

def createFinalBodyPositionCSVFile():
    patient_list = os.listdir(CAMPAIGN_FOLDER)
    patient_list = sorted(patient_list, key=lambda x: (int(x.split('_')[1])))

    with open('BodyFinalPosition.csv', 'w', newline='') as file:
        writer = csv.writer(file)
        writer.writerow(["Final Elbow height", "Final Shoulder height", "Final Chest Orientation (around X)", "Control strategy" , "Participant Number", "Target number"])
        for patientLocation in patient_list:
            currentPatient = Patient(CAMPAIGN_FOLDER + "/" + patientLocation)
            print("Calculating data for Patient", currentPatient.number)
            for targetNumber in range(1,10):
                meanELBOW, std = currentPatient.computeGlobalDataOverTargets(targetNumber,"ELBOW")
                meanSHOULDER, std = currentPatient.computeGlobalDataOverTargets(targetNumber,"SHOULDER")
                meanCHEST, std = currentPatient.computeGlobalDataOverTargets(targetNumber,"CHEST")

                for logtype in LOGTYPES_EXP:
                    # We compute the average of height over the last 10% of task
                    resELBOW = np.mean(meanELBOW[logtype][-LAST_DATA:,2])
                    resSHOULDER = np.mean(meanSHOULDER[logtype][-LAST_DATA:,2])
                    resCHEST = np.mean(meanCHEST[logtype][-LAST_DATA:,0]) # We take the rotation around X

                    writer.writerow([resELBOW, resSHOULDER, resCHEST, logtype , currentPatient.number, targetNumber])

createFinalBodyPositionCSVFile()