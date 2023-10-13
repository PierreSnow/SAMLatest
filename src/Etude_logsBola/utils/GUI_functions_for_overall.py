from LogStudy import *
from copy import deepcopy
import csv
from scipy import integrate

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

def createCSVFileTypeI():
    patient_list = os.listdir(CAMPAIGN_FOLDER)
    patient_list = sorted(patient_list, key=lambda x: (int(x.split('_')[1])))

    with open('Type1.csv', 'w', newline='') as type1File, open('Type2.csv', 'w', newline='') as type2File:
        writer1 = csv.writer(type1File)
        writer2 = csv.writer(type2File)

        # Write the first columns
        writer1.writerow(["Participant Number", "Target number",
                        "Score Flexor use CCC", "Score Flexor use MYO", "Score Flexor use NONE",
                        "Score Rotator use CCC", "Score Rotator use MYO", "Score Rotator use NONE",
                        "Durations CCC", "Duration MYO", "Duration NONE",

                        "Final Elbow X CCC", "Final Elbow Y CCC", "Final Elbow Z CCC",
                        "Final Elbow X MYO", "Final Elbow Y MYO", "Final Elbow Z MYO",
                        "Final Elbow X NONE", "Final Elbow Y NONE", "Final Elbow Z NONE",

                        "Final Shoulder X CCC", "Final Shoulder Y CCC", "Final Shoulder Z CCC",
                        "Final Shoulder X MYO", "Final Shoulder Y MYO", "Final Shoulder Z MYO",
                        "Final Shoulder X NONE", "Final Shoulder Y NONE", "Final Shoulder Z NONE",

                        "Final Chest Orientation (around X) CCC", "Final Chest Orientation (around Y) CCC", "Final Chest Orientation (around Z) CCC",
                        "Final Chest Orientation (around X) MYO", "Final Chest Orientation (around Y) MYO", "Final Chest Orientation (around Z) MYO",
                        "Final Chest Orientation (around X) NONE", "Final Chest Orientation (around Y) NONE", "Final Chest Orientation (around Z) NONE"
                        ])

        writer2.writerow(["Participant Number", "Target number", "Control Strategy",
                        "Score Flexor use",
                        "Score Rotator use",
                        "Duration",

                        "Final Elbow X", "Final Elbow Y", "Final Elbow Z",
                        "Final Shoulder X", "Final Shoulder Y", "Final Shoulder Z",

                        "Final Chest Orientation (around X)", "Final Chest Orientation (around Y)", "Final Chest Orientation (around Z)",
                        ])

        for patientLocation in patient_list:
            currentPatient = Patient(CAMPAIGN_FOLDER + "/" + patientLocation)
            print("Calculating data for Patient", currentPatient.number)
            for targetNumber in range(1,10):
                print("Target", targetNumber)
                # body data
                meanELBOW, std = currentPatient.computeGlobalDataOverTargets(targetNumber,"ELBOW",LOGTYPES)
                meanSHOULDER, std = currentPatient.computeGlobalDataOverTargets(targetNumber,"SHOULDER",LOGTYPES)
                meanCHEST, std = currentPatient.computeGlobalDataOverTargets(targetNumber,"CHEST",LOGTYPES)

                # Prothesis velocity
                prothesis_vel_mean, std = currentPatient.computeGlobalDataOverTargets(targetNumber, "PROTHESIS_VEL",LOGTYPES)
                flexor_use = {logtype:0 for logtype in LOGTYPES}
                rotator_use = {logtype:0 for logtype in LOGTYPES}
                duration_mean, std = currentPatient.computeGlobalDurationsOverTargets(targetNumber, LOGTYPES)

                resELBOW = {logtype:np.zeros(3) for logtype in LOGTYPES}
                resSHOULDER = {logtype:np.zeros(3) for logtype in LOGTYPES}
                resCHEST = {logtype:np.zeros(3) for logtype in LOGTYPES}

                for logtype in LOGTYPES:

                    # We make the encoder prothesis velocity to binary variable that we integrate to get the score
                    flexor_use[logtype] = integrate.simps([int(np.abs(value) > VEL_THRESHOLD["FLEXOR"]) for value in prothesis_vel_mean[logtype][:,0]])
                    rotator_use[logtype] = integrate.simps([int(np.abs(value) > VEL_THRESHOLD["ROTATOR"]) for value in prothesis_vel_mean[logtype][:,1]])

                    # We compute the average of height over the last 10% of task
                    for iAxis in range(3):
                        resELBOW[logtype][iAxis] = np.mean(meanELBOW[logtype][-LAST_DATA:,iAxis]) - np.mean(meanELBOW[logtype][BEGIN_DATA:,iAxis])
                        resSHOULDER[logtype][iAxis] = np.mean(meanSHOULDER[logtype][-LAST_DATA:,iAxis]) - np.mean(meanSHOULDER[logtype][BEGIN_DATA:,iAxis])
                        resCHEST[logtype][iAxis] = np.mean(meanCHEST[logtype][-LAST_DATA:,iAxis]) - np.mean(meanCHEST[logtype][:BEGIN_DATA,iAxis]) # We take the rotation around X

                    # Write into Type2 File
                    writer2.writerow([currentPatient.number, targetNumber, logtype,

                                    flexor_use[logtype],
                                    rotator_use[logtype],

                                    duration_mean[logtype],

                                    resELBOW[logtype][0],resELBOW[logtype][1],resELBOW[logtype][2],

                                    resSHOULDER[logtype][0],resSHOULDER[logtype][1],resSHOULDER[logtype][2],

                                    resCHEST[logtype][0],resCHEST[logtype][1],resCHEST[logtype][2]])

                # Write into Type1 File
                writer1.writerow([currentPatient.number, targetNumber,

                                flexor_use["CCC"], flexor_use["MYO"], flexor_use["NONE"],
                                rotator_use["CCC"], rotator_use["MYO"], rotator_use["NONE"],

                                duration_mean["CCC"], duration_mean["MYO"], duration_mean["NONE"],

                                resELBOW["CCC"][0],resELBOW["CCC"][1],resELBOW["CCC"][2],
                                resELBOW["MYO"][0],resELBOW["MYO"][1],resELBOW["MYO"][2],
                                resELBOW["NONE"][0],resELBOW["NONE"][1],resELBOW["NONE"][2],

                                resSHOULDER["CCC"][0],resSHOULDER["CCC"][1],resSHOULDER["CCC"][2],
                                resSHOULDER["MYO"][0],resSHOULDER["MYO"][1],resSHOULDER["MYO"][2],
                                resSHOULDER["NONE"][0],resSHOULDER["NONE"][1],resSHOULDER["NONE"][2],

                                resCHEST["CCC"][0],resCHEST["CCC"][1],resCHEST["CCC"][2],
                                resCHEST["MYO"][0],resCHEST["MYO"][1],resCHEST["MYO"][2],
                                resCHEST["NONE"][0],resCHEST["NONE"][1],resCHEST["NONE"][2]])


def createCSVFileTypeII():
    patient_list = os.listdir(CAMPAIGN_FOLDER)
    patient_list = sorted(patient_list, key=lambda x: (int(x.split('_')[1])))

    with open('DataSeparatedByLogtypes.csv', 'w', newline='') as file:
        writer2 = csv.writer(type2File)
        writer2.writerow(["Participant Number", "Target number", "Control Strategy",
                        "Score Flexor use",
                        "Score Rotator use",
                        "Duration",

                        "Final Elbow X", "Final Elbow Y", "Final Elbow Z",
                        "Final Shoulder X", "Final Shoulder Y", "Final Shoulder Z",

                        "Final Chest Orientation (around X)", "Final Chest Orientation (around Y)", "Final Chest Orientation (around Z)",
                        ])

        for patientLocation in patient_list:
            currentPatient = Patient(CAMPAIGN_FOLDER + "/" + patientLocation)
            print("Calculating data for Patient", currentPatient.number)
            for targetNumber in range(1,10):
                print("Target", targetNumber)
                # body data
                meanELBOW, std = currentPatient.computeGlobalDataOverTargets(targetNumber,"ELBOW",LOGTYPES)
                meanSHOULDER, std = currentPatient.computeGlobalDataOverTargets(targetNumber,"SHOULDER",LOGTYPES)
                meanCHEST, std = currentPatient.computeGlobalDataOverTargets(targetNumber,"CHEST",LOGTYPES)

                # Prothesis velocity
                prothesis_vel_mean, std = currentPatient.computeGlobalDataOverTargets(targetNumber, "PROTHESIS_VEL",LOGTYPES)
                flexor_use = {logtype:0 for logtype in LOGTYPES}
                rotator_use = {logtype:0 for logtype in LOGTYPES}
                duration_mean, std = currentPatient.computeGlobalDurationsOverTargets(targetNumber, LOGTYPES)

                resELBOW = {logtype:np.zeros(3) for logtype in LOGTYPES}
                resSHOULDER = {logtype:np.zeros(3) for logtype in LOGTYPES}
                resCHEST = {logtype:np.zeros(3) for logtype in LOGTYPES}

                for logtype in LOGTYPES:

                    # We make the encoder prothesis velocity to binary variable that we integrate to get the score
                    flexor_use[logtype] = integrate.simps([int(np.abs(value) > VEL_THRESHOLD["FLEXOR"]) for value in prothesis_vel_mean[logtype][:,0]])
                    rotator_use[logtype] = integrate.simps([int(np.abs(value) > VEL_THRESHOLD["ROTATOR"]) for value in prothesis_vel_mean[logtype][:,1]])

                    # We compute the average of height over the last 10% of task
                    for iAxis in range(3):
                        resELBOW[logtype][iAxis] = np.mean(meanELBOW[logtype][-LAST_DATA:,iAxis]) - np.mean(meanELBOW[logtype][BEGIN_DATA:,iAxis])
                        resSHOULDER[logtype][iAxis] = np.mean(meanSHOULDER[logtype][-LAST_DATA:,iAxis]) - np.mean(meanSHOULDER[logtype][BEGIN_DATA:,iAxis])
                        resCHEST[logtype][iAxis] = np.mean(meanCHEST[logtype][-LAST_DATA:,iAxis]) - np.mean(meanCHEST[logtype][:BEGIN_DATA,iAxis]) # We take the rotation around X

                    writer.writerow([currentPatient.number, targetNumber, logtype,

                                    flexor_use[logtype],
                                    rotator_use[logtype],

                                    duration_mean[logtype],

                                    resELBOW[logtype][0],resELBOW[logtype][1],resELBOW[logtype][2],

                                    resSHOULDER[logtype][0],resSHOULDER[logtype][1],resSHOULDER[logtype][2],

                                    resCHEST[logtype][0],resCHEST[logtype][1],resCHEST[logtype][2]])

createFinalBodyPositionCSVFile()