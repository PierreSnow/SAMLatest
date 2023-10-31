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

def createCSVFiles():
    patient_list = os.listdir(CAMPAIGN_FOLDER)
    patient_list = sorted(patient_list, key=lambda x: (int(x.split('_')[1])))

    with open('NewType1.csv', 'w', newline='') as type1File, open('NewType2.csv', 'w', newline='') as type2File:
        writer1 = csv.writer(type1File)
        writer2 = csv.writer(type2File)

        # Write the first columns
        writer1.writerow(["Participant Number", "Target number",
                        "Score Flexor use CCC", "Score Flexor use MYO", "Score Flexor use NONE",
                        "Score Rotator use CCC", "Score Rotator use MYO", "Score Rotator use NONE",
                        "Score Coordination CCC", "Score Coordination MYO", "Score Coordination NONE",

                        "Durations CCC", "Duration MYO", "Duration NONE",

                        "Amplitude Elbow Overture CCC", "Amplitude Elbow Overture MYO", "Amplitude Elbow Overture NONE",
                        "Amplitude Hip height CCC", "Amplitude Hip height MYO", "Amplitude Hip height NONE",

                        "Amplitude Elbow X CCC", "Amplitude Elbow Y CCC", "Amplitude Elbow Z CCC",
                        "Amplitude Elbow X MYO", "Amplitude Elbow Y MYO", "Amplitude Elbow Z MYO",
                        "Amplitude Elbow X NONE", "Amplitude Elbow Y NONE", "Amplitude Elbow Z NONE",

                        "Amplitude Shoulder X CCC", "Amplitude Shoulder Y CCC", "Amplitude Shoulder Z CCC",
                        "Amplitude Shoulder X MYO", "Amplitude Shoulder Y MYO", "Amplitude Shoulder Z MYO",
                        "Amplitude Shoulder X NONE", "Amplitude Shoulder Y NONE", "Amplitude Shoulder Z NONE",

                        "Amplitude Chest Orientation (around X) CCC", "Amplitude Chest Orientation (around Y) CCC", "Amplitude Chest Orientation (around Z) CCC",
                        "Amplitude Chest Orientation (around X) MYO", "Amplitude Chest Orientation (around Y) MYO", "Amplitude Chest Orientation (around Z) MYO",
                        "Amplitude Chest Orientation (around X) NONE", "Amplitude Chest Orientation (around Y) NONE", "Amplitude Chest Orientation (around Z) NONE",

                        "Final Elbow Overture CCC", "Final Elbow Overture MYO", "Final Elbow Overture NONE",
                        "Final Hip height CCC", "Final Hip height MYO", "Final Hip height NONE",

                        "Final Flexion CCC", "Final Flexion MYO", "Final Flexion NONE",
                        "Final Pronation CCC", "Final Pronation MYO", "Final Pronation NONE",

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
                        "Score coordination",

                        "Duration",

                        "Amplitude Elbow Overture",
                        "Amplitude Hip Overture",
                        "Amplitude Elbow X", "Amplitude Elbow Y", "Amplitude Elbow Z",
                        "Amplitude Shoulder X", "Amplitude Shoulder Y", "Amplitude Shoulder Z",
                        "Amplitude Chest Orientation (around X)", "Amplitude Chest Orientation (around Y)", "Amplitude Chest Orientation (around Z)",

                        "Final Elbow Overture",
                        "Final Hip Height",
                        "Final Flexion",
                        "Final Pronation",
                        "Final Elbow X", "Final Elbow Y", "Final Elbow Z",
                        "Final Shoulder X", "Final Shoulder Y", "Final Shoulder Z",
                        "Final Chest Orientation (around X)", "Final Chest Orientation (around Y)", "Final Chest Orientation (around Z)",

                        ])

        for patientLocation in patient_list:
            currentPatient = Patient(CAMPAIGN_FOLDER + "/" + patientLocation)
            print("Calculating data for Patient", currentPatient.number)
            for targetNumber in range(1,10):
                print("Target", targetNumber)
                # Body and task data
                duration_mean, std = currentPatient.computeGlobalDurationsOverTargets(targetNumber, LOGTYPES)
                meanELBOW, std = currentPatient.computeGlobalDataOverTargets(targetNumber,"ELBOW",LOGTYPES)
                meanSHOULDER, std = currentPatient.computeGlobalDataOverTargets(targetNumber,"SHOULDER",LOGTYPES)
                meanCHEST, std = currentPatient.computeGlobalDataOverTargets(targetNumber,"CHEST",LOGTYPES)
                meanElbowOverture, std = currentPatient.computeGlobalDataOverTargets(targetNumber, "ELBOW_OVERTURE", LOGTYPES)
                meanHip,std = currentPatient.computeGlobalDataOverTargets(targetNumber,"HIP",LOGTYPES)
                meanFlexorUse, std = currentPatient.computeGlobalDataOverTargets(targetNumber,"FLEXOR_USE",LOGTYPES)
                meanRotatorUse, std = currentPatient.computeGlobalDataOverTargets(targetNumber, "ROTATOR_USE", LOGTYPES)
                meanCoordination, std = currentPatient.computeGlobalDataOverTargets(targetNumber, "COORDINATION",LOGTYPES)
                meanProthesisEnc, std = currentPatient.computeGlobalDataOverTargets(targetNumber, "PROTHESIS_ENC", LOGTYPES)

                ampELBOW = currentPatient.computeGlobalAmplitudeOverTargets(targetNumber, "ELBOW")
                ampSHOULDER = currentPatient.computeGlobalAmplitudeOverTargets(targetNumber, "SHOULDER")
                ampCHEST = currentPatient.computeGlobalAmplitudeOverTargets(targetNumber, "CHEST")
                ampElbowOverture = currentPatient.computeGlobalAmplitudeOverTargets(targetNumber, "ELBOW_OVERTURE")
                ampHIP = currentPatient.computeGlobalAmplitudeOverTargets(targetNumber,"HIP")

                ## Initializations
                score_flexor_use = {logtype:0 for logtype in LOGTYPES}
                score_rotator_use = {logtype:0 for logtype in LOGTYPES}
                score_coordination = {logtype:0 for logtype in LOGTYPES}

                finalELBOW = {logtype:np.zeros(3) for logtype in LOGTYPES}
                finalSHOULDER = {logtype:np.zeros(3) for logtype in LOGTYPES}
                finalCHEST = {logtype:np.zeros(3) for logtype in LOGTYPES}
                finalHIP = {logtype:0 for logtype in LOGTYPES}
                finalElbowOverture = {logtype:0 for logtype in LOGTYPES}
                finalFlexion = {logtype:0 for logtype in LOGTYPES}
                finalPronation = {logtype:0 for logtype in LOGTYPES}

                for logtype in LOGTYPES:

                    ## Computing score of use and coordination
                    score_flexor_use[logtype] = integrate.simps(meanFlexorUse[logtype])
                    score_rotator_use[logtype] = integrate.simps(meanRotatorUse[logtype])
                    score_coordination[logtype] = integrate.simps(meanCoordination[logtype])

                    ## Computing final values
                    finalHIP[logtype] = np.mean(meanHip[logtype][-LAST_DATA:]) - np.mean(meanHip[logtype][:BEGIN_DATA])
                    finalElbowOverture[logtype] = np.mean(meanElbowOverture[logtype][-LAST_DATA:]) - np.mean(meanElbowOverture[logtype][:BEGIN_DATA])
                    finalFlexion[logtype] = np.abs(np.mean(meanProthesisEnc[logtype][-LAST_DATA:,0]))
                    finalPronation[logtype] = np.abs(np.mean(meanProthesisEnc[logtype][-LAST_DATA:,1]))

                    # We compute the average of height over the last 10% of task
                    for iAxis in range(3):
                        finalELBOW[logtype][iAxis] = np.mean(meanELBOW[logtype][-LAST_DATA:,iAxis]) - np.mean(meanELBOW[logtype][:BEGIN_DATA,iAxis])
                        finalSHOULDER[logtype][iAxis] = np.mean(meanSHOULDER[logtype][-LAST_DATA:,iAxis]) - np.mean(meanSHOULDER[logtype][:BEGIN_DATA,iAxis])
                        finalCHEST[logtype][iAxis] = np.mean(meanCHEST[logtype][-LAST_DATA:,iAxis]) - np.mean(meanCHEST[logtype][:BEGIN_DATA,iAxis]) # We take the rotation around X

                    # Write into Type2 File
                    writer2.writerow([currentPatient.number, targetNumber, logtype,

                                    score_flexor_use[logtype],
                                    score_rotator_use[logtype],
                                    score_coordination[logtype],

                                    duration_mean[logtype],

                                    ampElbowOverture[logtype],ampHIP[logtype],
                                    ampELBOW[logtype][0],ampELBOW[logtype][1],ampELBOW[logtype][2],
                                    ampSHOULDER[logtype][0],ampSHOULDER[logtype][1],ampSHOULDER[logtype][2],
                                    ampCHEST[logtype][0],ampCHEST[logtype][1],ampCHEST[logtype][2],

                                    finalElbowOverture[logtype], finalHIP[logtype],
                                    finalFlexion[logtype], finalPronation[logtype],

                                    finalELBOW[logtype][0],finalELBOW[logtype][1],finalELBOW[logtype][2],
                                    finalSHOULDER[logtype][0],finalSHOULDER[logtype][1],finalSHOULDER[logtype][2],
                                    finalCHEST[logtype][0],finalCHEST[logtype][1],finalCHEST[logtype][2]])

                # Write into Type1 File
                writer1.writerow([currentPatient.number, targetNumber,

                                score_flexor_use["CCC"], score_flexor_use["MYO"], score_flexor_use["NONE"],
                                score_rotator_use["CCC"], score_rotator_use["MYO"], score_rotator_use["NONE"],
                                score_coordination["CCC"], score_coordination["MYO"], score_coordination["NONE"],

                                duration_mean["CCC"], duration_mean["MYO"], duration_mean["NONE"],

                                ampElbowOverture["CCC"],ampElbowOverture["MYO"],ampElbowOverture["NONE"],
                                ampHIP["CCC"],ampHIP["MYO"],ampHIP["NONE"],

                                ampELBOW["CCC"][0],ampELBOW["CCC"][1],ampELBOW["CCC"][2],
                                ampELBOW["MYO"][0],ampELBOW["MYO"][1],ampELBOW["MYO"][2],
                                ampELBOW["NONE"][0],ampELBOW["NONE"][1],ampELBOW["NONE"][2],

                                ampSHOULDER["CCC"][0],ampSHOULDER["CCC"][1],ampSHOULDER["CCC"][2],
                                ampSHOULDER["MYO"][0],ampSHOULDER["MYO"][1],ampSHOULDER["MYO"][2],
                                ampSHOULDER["NONE"][0],ampSHOULDER["NONE"][1],ampSHOULDER["NONE"][2],

                                ampCHEST["CCC"][0],ampCHEST["CCC"][1],ampCHEST["CCC"][2],
                                ampCHEST["MYO"][0],ampCHEST["MYO"][1],ampCHEST["MYO"][2],
                                ampCHEST["NONE"][0],ampCHEST["NONE"][1],ampCHEST["NONE"][2],

                                finalElbowOverture["CCC"],finalElbowOverture["MYO"],finalElbowOverture["NONE"],
                                finalHIP["CCC"],finalHIP["MYO"],finalHIP["NONE"],

                                finalFlexion["CCC"], finalFlexion["MYO"], finalFlexion["NONE"],
                                finalPronation["CCC"], finalPronation["MYO"], finalPronation["NONE"],

                                finalELBOW["CCC"][0],finalELBOW["CCC"][1],finalELBOW["CCC"][2],
                                finalELBOW["MYO"][0],finalELBOW["MYO"][1],finalELBOW["MYO"][2],
                                finalELBOW["NONE"][0],finalELBOW["NONE"][1],finalELBOW["NONE"][2],

                                finalSHOULDER["CCC"][0],finalSHOULDER["CCC"][1],finalSHOULDER["CCC"][2],
                                finalSHOULDER["MYO"][0],finalSHOULDER["MYO"][1],finalSHOULDER["MYO"][2],
                                finalSHOULDER["NONE"][0],finalSHOULDER["NONE"][1],finalSHOULDER["NONE"][2],

                                finalCHEST["CCC"][0],finalCHEST["CCC"][1],finalCHEST["CCC"][2],
                                finalCHEST["MYO"][0],finalCHEST["MYO"][1],finalCHEST["MYO"][2],
                                finalCHEST["NONE"][0],finalCHEST["NONE"][1],finalCHEST["NONE"][2]])

createCSVFiles()