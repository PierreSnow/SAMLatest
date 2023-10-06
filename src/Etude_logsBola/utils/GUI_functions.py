from LogStudy import *
import numpy as np


IDX_INI = range(0,40) # Index from which initial values are computed
colorsData = {"CCC" :"#4F9226", "MYO" : "#A43D3E", "NONE": "#4D9AA8" , "NONE1" : "#7491BD", "NONE2": "#143642" }

#==== Fonction to update stats ====
def update_durations_values(patient:Patient, durations):
    '''Function that updates the values of the dictionnary "durations" and update values from the patient object'''

    durations["global"] = patient.get_global_durations()
    durations["ccc"] = patient.get_ccc_durations()
    durations["myo"] = patient.get_myo_durations()
    durations["none"] = patient.get_none_durations()

    return durations

# =========== Adding data functions ===========

def add_prothesis_encoder_data(log:Log,logViewer:LogViewer):
    '''This function add new prothesis position and velocity data for a given log'''

    ## Adding contents in subfigures for prono-supination and flexion extension axis 
    # Adding positions
    logViewer.ax_pronosup[0].plot(log.time,log.pronoSup_position,linewidth=1.5, color=log.color, label=log.label)
    logViewer.ax_pronosup[0].legend()

    logViewer.ax_flexExt[0].plot(log.time,log.flexExt_position,linewidth=1.5, color=log.color, label=log.label)
    logViewer.ax_flexExt[0].legend()


    # Adding velocities
    logViewer.ax_pronosup[1].plot(log.time,log.pronoSup_velocity,linewidth=1.5, color=log.color, label=log.label)
    logViewer.ax_pronosup[1].legend()

    logViewer.ax_flexExt[1].plot(log.time,log.flexExt_velocity,linewidth=1.5, color=log.color, label=log.label)
    logViewer.ax_flexExt[1].legend()

def add_arm_IMU_data(log:Log,logViewer:LogViewer):
    ''' Add arm IMU data. First plot is for Pronosupination movement, second for Flexion extension'''

    logViewer.ax_armImu[0].plot(log.time,log.pronoSup_imuArm,linewidth=1.5, color=log.color, label=log.label)
    logViewer.ax_armImu[0].legend()

    logViewer.ax_armImu[1].plot(log.time,log.flexExt_imuArm,linewidth=1.5, color=log.color, label=log.label)
    logViewer.ax_armImu[1].legend()

def add_chest_IMU_data(log:Log,logViewer:LogViewer):
    ''' Add chest IMU data. First plot is for around-x rotation, second for around-y and last around z'''

    logViewer.ax_chestImu[0].plot(log.time,log.chest_rotation[:,0],linewidth=1.5, color=log.color, label=log.label)
    logViewer.ax_chestImu[0].legend()

    logViewer.ax_chestImu[1].plot(log.time,log.chest_rotation[:,1],linewidth=1.5, color=log.color, label=log.label)
    logViewer.ax_chestImu[1].legend()

    logViewer.ax_chestImu[2].plot(log.time,log.chest_rotation[:,2],linewidth=1.5, color=log.color, label=log.label)
    logViewer.ax_chestImu[2].legend()

def add_body_position_data(log:Log,logViewer:LogViewer):

    ## Adding contents in subfigures for Optitrack position data
    # Adding x position
    logViewer.ax_prothesis_pos[0].plot(log.time,log.optitrackData.endEffector_position[:,0],linewidth = 1.5, color = log.color, label = log.label)
    logViewer.ax_prothesis_pos[0].legend()

    logViewer.ax_shoulder_pos[0].plot(log.time,log.optitrackData.shoulder_position[:,0],linewidth = 1.5, color = log.color, label = log.label)
    logViewer.ax_shoulder_pos[0].legend()

    logViewer.ax_elbow_pos[0].plot(log.time,log.optitrackData.elbow_position[:,0],linewidth = 1.5, color = log.color, label = log.label)
    logViewer.ax_elbow_pos[0].legend()

    logViewer.ax_hip_pos[0].plot(log.time,log.optitrackData.hip_position[:,0],linewidth = 1.5, color = log.color, label = log.label)
    logViewer.ax_hip_pos[0].legend()

    # Adding y position
    logViewer.ax_prothesis_pos[1].plot(log.time,log.optitrackData.endEffector_position[:,1],linewidth = 1.5, color = log.color, label = log.label)
    logViewer.ax_prothesis_pos[1].legend()

    logViewer.ax_shoulder_pos[1].plot(log.time,log.optitrackData.shoulder_position[:,1],linewidth = 1.5, color = log.color, label = log.label)
    logViewer.ax_shoulder_pos[1].legend()

    logViewer.ax_elbow_pos[1].plot(log.time,log.optitrackData.elbow_position[:,1],linewidth = 1.5, color = log.color, label = log.label)
    logViewer.ax_elbow_pos[1].legend()

    logViewer.ax_hip_pos[1].plot(log.time,log.optitrackData.hip_position[:,1],linewidth = 1.5, color = log.color, label = log.label)
    logViewer.ax_hip_pos[1].legend()

    # Adding z position
    logViewer.ax_prothesis_pos[2].plot(log.time,log.optitrackData.endEffector_position[:,2],linewidth = 1.5, color = log.color, label = log.label)
    logViewer.ax_prothesis_pos[2].legend()

    logViewer.ax_shoulder_pos[2].plot(log.time,log.optitrackData.shoulder_position[:,2],linewidth = 1.5, color = log.color, label = log.label)
    logViewer.ax_shoulder_pos[2].legend()

    logViewer.ax_elbow_pos[2].plot(log.time,log.optitrackData.elbow_position[:,2],linewidth = 1.5, color = log.color, label = log.label)
    logViewer.ax_elbow_pos[2].legend()

    logViewer.ax_hip_pos[2].plot(log.time,log.optitrackData.hip_position[:,2],linewidth = 1.5, color = log.color, label = log.label)
    logViewer.ax_hip_pos[2].legend()

def add_body_orientation_data(log:Log,logViewer:LogViewer):

    ## Adding contents in subfigures for Optitrack rotation data
    # Adding roll position
    logViewer.ax_prothesis_rot[0].plot(log.time,log.optitrackData.endEffector_rotation[:,0],linewidth = 1.5, color = log.color, label = log.label)
    logViewer.ax_prothesis_rot[0].legend()

    logViewer.ax_shoulder_rot[0].plot(log.time,log.optitrackData.shoulder_rotation[:,0],linewidth = 1.5, color = log.color, label = log.label)
    logViewer.ax_shoulder_rot[0].legend()

    logViewer.ax_elbow_rot[0].plot(log.time,log.optitrackData.elbow_rotation[:,0],linewidth = 1.5, color = log.color, label = log.label)
    logViewer.ax_elbow_rot[0].legend()

    logViewer.ax_hip_rot[0].plot(log.time,log.optitrackData.hip_rotation[:,0],linewidth = 1.5, color = log.color, label = log.label)
    logViewer.ax_hip_rot[0].legend()

    # Adding pitch rotation
    logViewer.ax_prothesis_rot[1].plot(log.time,log.optitrackData.endEffector_rotation[:,1],linewidth = 1.5, color = log.color, label = log.label)
    logViewer.ax_prothesis_rot[1].legend()

    logViewer.ax_shoulder_rot[1].plot(log.time,log.optitrackData.shoulder_rotation[:,1],linewidth = 1.5, color = log.color, label = log.label)
    logViewer.ax_shoulder_rot[1].legend()

    logViewer.ax_elbow_rot[1].plot(log.time,log.optitrackData.elbow_rotation[:,1],linewidth = 1.5, color = log.color, label = log.label)
    logViewer.ax_elbow_rot[1].legend()

    logViewer.ax_hip_rot[1].plot(log.time,log.optitrackData.hip_rotation[:,1],linewidth = 1.5, color = log.color, label = log.label)
    logViewer.ax_hip_rot[1].legend()

    # Adding yaw rotation
    logViewer.ax_prothesis_rot[2].plot(log.time,log.optitrackData.endEffector_rotation[:,2],linewidth = 1.5, color = log.color, label = log.label)
    logViewer.ax_prothesis_rot[2].legend()

    logViewer.ax_shoulder_rot[2].plot(log.time,log.optitrackData.shoulder_rotation[:,2],linewidth = 1.5, color = log.color, label = log.label)
    logViewer.ax_shoulder_rot[2].legend()

    logViewer.ax_elbow_rot[2].plot(log.time,log.optitrackData.elbow_rotation[:,2],linewidth = 1.5, color = log.color, label = log.label)
    logViewer.ax_elbow_rot[2].legend()

    logViewer.ax_hip_rot[2].plot(log.time,log.optitrackData.hip_rotation[:,2],linewidth = 1.5, color = log.color, label = log.label)
    logViewer.ax_hip_rot[2].legend()

def add_shoulder_and_elbow_compensations(log:Log,logViewer:LogViewer):

    # For elbow and shoulder, we only get values from y-z plan. The initial value is considered as the mean of the first value
    initial_elbow_data = np.array([np.mean(log.optitrackData.elbow_position[IDX_INI,1]),np.mean(log.optitrackData.elbow_position[IDX_INI,2])])
    initial_shoulder_data = np.array([np.mean(log.optitrackData.shoulder_position[IDX_INI,1]),np.mean(log.optitrackData.shoulder_position[IDX_INI,2])])

    ini_shoulder_height = initial_shoulder_data[1]*np.ones_like(log.time)
    ini_elbow_height = initial_elbow_data[1]*np.ones_like(log.time)

    # Plotting evolution of shoulder height
    logViewer.ax_shoulderElbowComp[0].plot(log.time, ini_shoulder_height,'--',linewidth=1.5, color = log.color, label = "Initial value")
    logViewer.ax_shoulderElbowComp[0].plot(log.time, log.optitrackData.shoulder_position[:,2], linewidth = 1.5, color = log.color, label = log.label)
    logViewer.ax_shoulderElbowComp[0].legend()

    # Plotting evolution of elbow height
    logViewer.ax_shoulderElbowComp[1].plot(log.time, ini_elbow_height,'--',linewidth=1.5, color = log.color, label = "Initial value" )
    logViewer.ax_shoulderElbowComp[1].plot(log.time, log.optitrackData.elbow_position[:,2], linewidth = 1.5, color = log.color, label = log.label)
    logViewer.ax_shoulderElbowComp[1].legend()

def add_torso_compensations(log:Log,logViewer:LogViewer):

    initial_shoulder_data = np.array([np.mean(log.optitrackData.shoulder_position[IDX_INI,1]),np.mean(log.optitrackData.shoulder_position[IDX_INI,2])])
    initial_hip_data = np.array([np.mean(log.optitrackData.hip_position[IDX_INI,1]),np.mean(log.optitrackData.hip_position[IDX_INI,2])])
    initial_body_axis = initial_shoulder_data - initial_hip_data

    # We assume the body to be perfectly straight (the body axis is 90 deg) at initial position. But as markers are not perfectly aligned, an angle remains
    # We use that angle as an offset to see the evolution of body axis ange
    initial_body_angle = np.degrees(np.arctan2(initial_body_axis[1],initial_body_axis[0]))
    angle_offset = 90-initial_body_angle

    ## Current values
    body_axis = log.optitrackData.shoulder_position[:,1:3] - log.optitrackData.hip_position[:,1:3]
    body_angle = np.degrees(np.arctan2(body_axis[:,1],body_axis[:,0]))

    body_angle+=angle_offset # Correction of body angle

    logViewer.ax_torsoComp.plot(log.time, 90*np.ones_like(log.time), '--', linewidth=1.5, color = log.color, label = log.label) # The 90 deg reference
    logViewer.ax_torsoComp.plot(log.time, body_angle, linewidth=1.5, color = log.color, label = log.label)
    logViewer.ax_torsoComp.legend()

def add_myoButtons_data(log:Log,logViewer:LogViewer):

    # Adding data for button activation
        logViewer.axesbuttonActivation[0,0].plot(log.time,1-log.leftButton,linewidth=1.5, color = log.color, label = log.label)
        logViewer.axesbuttonActivation[0,0].legend()

        logViewer.axesbuttonActivation[0,1].plot(log.time,1-log.rightButton,linewidth=1.5, color = log.color, label = log.label)
        logViewer.axesbuttonActivation[0,1].legend()

        logViewer.axesbuttonActivation[1,0].plot(log.time,1-log.topButton,linewidth=1.5, color = log.color, label = log.label)
        logViewer.axesbuttonActivation[1,0].legend()

        logViewer.axesbuttonActivation[1,1].plot(log.time,1-log.bottomButton,linewidth=1.5, color = log.color, label = log.label)
        logViewer.axesbuttonActivation[1,1].legend()

def add_cccButton_data(log:Log,logViewer:LogViewer):
    logViewer.axeCCCActivation.plot(log.time,log.topButton,linewidth=1.5, color = log.color, label = log.label)
    logViewer.axeCCCActivation.legend()

def show_durations_data(patient_num, durations,logTypes, logViewer:LogViewer):
    linestyles = {"ccc": '-', "myo": "-.", "none": ':'}
    for logType in logTypes:
        logViewer.ax_durations.plot(durations[logType], linewidth = 1.5, linestyle = linestyles[logType], label = logType + " patient " + str(patient_num))
    logViewer.ax_durations.legend()
    logViewer.ax_durations.grid()

def add_amplitude_prothesis(patient:Patient,logViewer:LogViewer):

    ## ========= Plotting values of amplitudes ==========

    # -------------------- Flexion extension axis
    logViewer.ax_amplitude_prothesis_values[0].plot(patient.amplitude["PROTHESIS"]["CCC"][:,0], label = "CCC" + " patient " + str(patient.number), color = colorsData["CCC"])
    logViewer.ax_amplitude_prothesis_values[0].plot(patient.amplitude["PROTHESIS"]["MYO"][:,0], label = "MYO" + " patient " + str(patient.number), color = colorsData["MYO"])
    logViewer.ax_amplitude_prothesis_values[0].plot(patient.amplitude["PROTHESIS"]["NONE"][:,0], label = "NONE" + " patient " + str(patient.number), color = colorsData["NONE"])
    logViewer.ax_amplitude_prothesis_values[0].legend()

    # -------------------- Prono supination axis
    logViewer.ax_amplitude_prothesis_values[1].plot(patient.amplitude["PROTHESIS"]["CCC"][:,1], label = "CCC" + " patient " + str(patient.number), color = colorsData["CCC"])
    logViewer.ax_amplitude_prothesis_values[1].plot(patient.amplitude["PROTHESIS"]["MYO"][:,1], label = "MYO" + " patient " + str(patient.number), color = colorsData["MYO"])
    logViewer.ax_amplitude_prothesis_values[1].plot(patient.amplitude["PROTHESIS"]["NONE"][:,1], label = "NONE" + " patient " + str(patient.number), color = colorsData["NONE"])
    logViewer.ax_amplitude_prothesis_values[1].legend()

    ## ========= Plotting mean and std of amplitudes ==========
    # -------------------- Flexion extension axis
    logViewer.ax_amplitude_prothesis_mean[0].plot(np.linspace(0,patient.nb_trials["CCC"]), np.mean(patient.amplitude["PROTHESIS"]["CCC"][:,0])*np.ones_like(np.linspace(0,patient.nb_trials["CCC"])), color = colorsData["CCC"], label = "CCC")
    logViewer.ax_amplitude_prothesis_mean[0].fill_between(np.linspace(0,patient.nb_trials["CCC"]), np.mean(patient.amplitude["PROTHESIS"]["CCC"][:,0]) - np.std(patient.amplitude["PROTHESIS"]["CCC"][:,0]),
                                                       np.mean(patient.amplitude["PROTHESIS"]["CCC"][:,0]) + np.std(patient.amplitude["PROTHESIS"]["CCC"][:,0]),
                                                       alpha=0.2, facecolor=colorsData["CCC"])

    logViewer.ax_amplitude_prothesis_mean[0].plot(np.linspace(0,patient.nb_trials["MYO"]), np.mean(patient.amplitude["PROTHESIS"]["MYO"][:,0])*np.ones_like(np.linspace(0,patient.nb_trials["MYO"])), color = colorsData["MYO"], label = "myo")
    logViewer.ax_amplitude_prothesis_mean[0].fill_between(np.linspace(0,patient.nb_trials["MYO"]), np.mean(patient.amplitude["PROTHESIS"]["MYO"][:,0]) - np.std(patient.amplitude["PROTHESIS"]["MYO"][:,0]),
                                                       np.mean(patient.amplitude["PROTHESIS"]["MYO"][:,0]) + np.std(patient.amplitude["PROTHESIS"]["MYO"][:,0]),
                                                       alpha=0.2, facecolor=colorsData["MYO"])

    logViewer.ax_amplitude_prothesis_mean[0].plot(np.linspace(0,patient.nb_trials["NONE"]), np.mean(patient.amplitude["PROTHESIS"]["NONE"][:,0])*np.ones_like(np.linspace(0,patient.nb_trials["NONE"])), color = colorsData["NONE"], label = "none")
    logViewer.ax_amplitude_prothesis_mean[0].fill_between(np.linspace(0,patient.nb_trials["NONE"]), np.mean(patient.amplitude["PROTHESIS"]["NONE"][:,0]) - np.std(patient.amplitude["PROTHESIS"]["NONE"][:,0]),
                                                       np.mean(patient.amplitude["PROTHESIS"]["NONE"][:,0]) + np.std(patient.amplitude["PROTHESIS"]["NONE"][:,0]),
                                                       alpha=0.2, facecolor=colorsData["NONE"])
    logViewer.ax_amplitude_prothesis_mean[0].legend()

    # -------------------- Prono supination axis
    logViewer.ax_amplitude_prothesis_mean[1].plot(np.linspace(0,patient.nb_trials["CCC"]), np.mean(patient.amplitude["PROTHESIS"]["CCC"][:,1])*np.ones_like(np.linspace(0,patient.nb_trials["CCC"])), color = colorsData["CCC"], label = "CCC")
    logViewer.ax_amplitude_prothesis_mean[1].fill_between(np.linspace(0,patient.nb_trials["CCC"]), np.mean(patient.amplitude["PROTHESIS"]["CCC"][:,1]) - np.std(patient.amplitude["PROTHESIS"]["CCC"][:,1]),
                                                       np.mean(patient.amplitude["PROTHESIS"]["CCC"][:,1]) + np.std(patient.amplitude["PROTHESIS"]["CCC"][:,1]),
                                                       alpha=0.2, facecolor=colorsData["CCC"])

    logViewer.ax_amplitude_prothesis_mean[1].plot(np.linspace(0,patient.nb_trials["MYO"]), np.mean(patient.amplitude["PROTHESIS"]["MYO"][:,1])*np.ones_like(np.linspace(0,patient.nb_trials["MYO"])), color = colorsData["MYO"], label = "myo")
    logViewer.ax_amplitude_prothesis_mean[1].fill_between(np.linspace(0,patient.nb_trials["MYO"]), np.mean(patient.amplitude["PROTHESIS"]["MYO"][:,1]) - np.std(patient.amplitude["PROTHESIS"]["MYO"][:,1]),
                                                       np.mean(patient.amplitude["PROTHESIS"]["MYO"][:,1]) + np.std(patient.amplitude["PROTHESIS"]["MYO"][:,1]),
                                                       alpha=0.2, facecolor=colorsData["MYO"])

    logViewer.ax_amplitude_prothesis_mean[1].plot(np.linspace(0,patient.nb_trials["NONE"]), np.mean(patient.amplitude["PROTHESIS"]["NONE"][:,1])*np.ones_like(np.linspace(0,patient.nb_trials["NONE"])), color = colorsData["NONE"], label = "none")
    logViewer.ax_amplitude_prothesis_mean[1].fill_between(np.linspace(0,patient.nb_trials["NONE"]), np.mean(patient.amplitude["PROTHESIS"]["NONE"][:,1]) - np.std(patient.amplitude["PROTHESIS"]["NONE"][:,1]),
                                                       np.mean(patient.amplitude["PROTHESIS"]["NONE"][:,1]) + np.std(patient.amplitude["PROTHESIS"]["NONE"][:,1]),
                                                       alpha=0.2, facecolor=colorsData["NONE"])
    logViewer.ax_amplitude_prothesis_mean[1].legend()

def add_amplitude_endEffector(patient:Patient,logViewer:LogViewer):

    ## ========= Plotting values of amplitudes ==========

    # -------------------- X axis
    logViewer.ax_amplitude_endEffector_values[0].plot(patient.amplitude["END_EFFECTOR"]["CCC"][:,0], label = "CCC" + " patient " + str(patient.number), color = colorsData["CCC"])
    logViewer.ax_amplitude_endEffector_values[0].plot(patient.amplitude["END_EFFECTOR"]["MYO"][:,0], label = "MYO" + " patient " + str(patient.number), color = colorsData["MYO"])
    logViewer.ax_amplitude_endEffector_values[0].plot(patient.amplitude["END_EFFECTOR"]["NONE"][:,0], label = "NONE" + " patient " + str(patient.number), color = colorsData["NONE"])
    logViewer.ax_amplitude_endEffector_values[0].legend()

    # -------------------- Y axis
    logViewer.ax_amplitude_endEffector_values[1].plot(patient.amplitude["END_EFFECTOR"]["CCC"][:,1], label = "CCC" + " patient " + str(patient.number), color = colorsData["CCC"])
    logViewer.ax_amplitude_endEffector_values[1].plot(patient.amplitude["END_EFFECTOR"]["MYO"][:,1], label = "MYO" + " patient " + str(patient.number), color = colorsData["MYO"])
    logViewer.ax_amplitude_endEffector_values[1].plot(patient.amplitude["END_EFFECTOR"]["NONE"][:,1], label = "NONE" + " patient " + str(patient.number), color = colorsData["NONE"])
    logViewer.ax_amplitude_endEffector_values[1].legend()

    # -------------------- Z axis
    logViewer.ax_amplitude_endEffector_values[2].plot(patient.amplitude["END_EFFECTOR"]["CCC"][:,2], label = "CCC" + " patient " + str(patient.number), color = colorsData["CCC"])
    logViewer.ax_amplitude_endEffector_values[2].plot(patient.amplitude["END_EFFECTOR"]["MYO"][:,2], label = "MYO" + " patient " + str(patient.number), color = colorsData["MYO"])
    logViewer.ax_amplitude_endEffector_values[2].plot(patient.amplitude["END_EFFECTOR"]["NONE"][:,2], label = "NONE" + " patient " + str(patient.number), color = colorsData["NONE"])
    logViewer.ax_amplitude_endEffector_values[2].legend()

    ## ========= Plotting mean and std of amplitudes ==========
    # -------------------- X axis
    logViewer.ax_amplitude_endEffector_mean[0].plot(np.linspace(0,patient.nb_trials["CCC"]), np.mean(patient.amplitude["END_EFFECTOR"]["CCC"][:,0])*np.ones_like(np.linspace(0,patient.nb_trials["CCC"])), color = colorsData["CCC"], label = "CCC")
    logViewer.ax_amplitude_endEffector_mean[0].fill_between(np.linspace(0,patient.nb_trials["CCC"]), np.mean(patient.amplitude["END_EFFECTOR"]["CCC"][:,0]) - np.std(patient.amplitude["END_EFFECTOR"]["CCC"][:,0]),
                                                       np.mean(patient.amplitude["END_EFFECTOR"]["CCC"][:,0]) + np.std(patient.amplitude["END_EFFECTOR"]["CCC"][:,0]),
                                                       alpha=0.2, facecolor=colorsData["CCC"])

    logViewer.ax_amplitude_endEffector_mean[0].plot(np.linspace(0,patient.nb_trials["MYO"]), np.mean(patient.amplitude["END_EFFECTOR"]["MYO"][:,0])*np.ones_like(np.linspace(0,patient.nb_trials["MYO"])), color = colorsData["MYO"], label = "myo")
    logViewer.ax_amplitude_endEffector_mean[0].fill_between(np.linspace(0,patient.nb_trials["MYO"]), np.mean(patient.amplitude["END_EFFECTOR"]["MYO"][:,0]) - np.std(patient.amplitude["END_EFFECTOR"]["MYO"][:,0]),
                                                       np.mean(patient.amplitude["END_EFFECTOR"]["MYO"][:,0]) + np.std(patient.amplitude["END_EFFECTOR"]["MYO"][:,0]),
                                                       alpha=0.2, facecolor=colorsData["MYO"])

    logViewer.ax_amplitude_endEffector_mean[0].plot(np.linspace(0,patient.nb_trials["NONE"]), np.mean(patient.amplitude["END_EFFECTOR"]["NONE"][:,0])*np.ones_like(np.linspace(0,patient.nb_trials["NONE"])), color = colorsData["NONE"], label = "none")
    logViewer.ax_amplitude_endEffector_mean[0].fill_between(np.linspace(0,patient.nb_trials["NONE"]), np.mean(patient.amplitude["END_EFFECTOR"]["NONE"][:,0]) - np.std(patient.amplitude["END_EFFECTOR"]["NONE"][:,0]),
                                                       np.mean(patient.amplitude["END_EFFECTOR"]["NONE"][:,0]) + np.std(patient.amplitude["END_EFFECTOR"]["NONE"][:,0]),
                                                       alpha=0.2, facecolor=colorsData["NONE"])
    logViewer.ax_amplitude_endEffector_mean[0].legend()

    # -------------------- Y axis
    logViewer.ax_amplitude_endEffector_mean[1].plot(np.linspace(0,patient.nb_trials["CCC"]), np.mean(patient.amplitude["END_EFFECTOR"]["CCC"][:,1])*np.ones_like(np.linspace(0,patient.nb_trials["CCC"])), color = colorsData["CCC"], label = "CCC")
    logViewer.ax_amplitude_endEffector_mean[1].fill_between(np.linspace(0,patient.nb_trials["CCC"]), np.mean(patient.amplitude["END_EFFECTOR"]["CCC"][:,1]) - np.std(patient.amplitude["END_EFFECTOR"]["CCC"][:,1]),
                                                       np.mean(patient.amplitude["END_EFFECTOR"]["CCC"][:,1]) + np.std(patient.amplitude["END_EFFECTOR"]["CCC"][:,1]),
                                                       alpha=0.2, facecolor=colorsData["CCC"])

    logViewer.ax_amplitude_endEffector_mean[1].plot(np.linspace(0,patient.nb_trials["MYO"]), np.mean(patient.amplitude["END_EFFECTOR"]["MYO"][:,1])*np.ones_like(np.linspace(0,patient.nb_trials["MYO"])), color = colorsData["MYO"], label = "myo")
    logViewer.ax_amplitude_endEffector_mean[1].fill_between(np.linspace(0,patient.nb_trials["MYO"]), np.mean(patient.amplitude["END_EFFECTOR"]["MYO"][:,1]) - np.std(patient.amplitude["END_EFFECTOR"]["MYO"][:,1]),
                                                       np.mean(patient.amplitude["END_EFFECTOR"]["MYO"][:,1]) + np.std(patient.amplitude["END_EFFECTOR"]["MYO"][:,1]),
                                                       alpha=0.2, facecolor=colorsData["MYO"])

    logViewer.ax_amplitude_endEffector_mean[1].plot(np.linspace(0,patient.nb_trials["NONE"]), np.mean(patient.amplitude["END_EFFECTOR"]["NONE"][:,1])*np.ones_like(np.linspace(0,patient.nb_trials["NONE"])), color = colorsData["NONE"], label = "none")
    logViewer.ax_amplitude_endEffector_mean[1].fill_between(np.linspace(0,patient.nb_trials["NONE"]), np.mean(patient.amplitude["END_EFFECTOR"]["NONE"][:,1]) - np.std(patient.amplitude["END_EFFECTOR"]["NONE"][:,1]),
                                                       np.mean(patient.amplitude["END_EFFECTOR"]["NONE"][:,1]) + np.std(patient.amplitude["END_EFFECTOR"]["NONE"][:,1]),
                                                       alpha=0.2, facecolor=colorsData["NONE"])
    logViewer.ax_amplitude_endEffector_mean[1].legend()

    # -------------------- Z axis
    logViewer.ax_amplitude_endEffector_mean[2].plot(np.linspace(0,patient.nb_trials["CCC"]), np.mean(patient.amplitude["END_EFFECTOR"]["CCC"][:,2])*np.ones_like(np.linspace(0,patient.nb_trials["CCC"])), color = colorsData["CCC"], label = "CCC")
    logViewer.ax_amplitude_endEffector_mean[2].fill_between(np.linspace(0,patient.nb_trials["CCC"]), np.mean(patient.amplitude["END_EFFECTOR"]["CCC"][:,2]) - np.std(patient.amplitude["END_EFFECTOR"]["CCC"][:,2]),
                                                       np.mean(patient.amplitude["END_EFFECTOR"]["CCC"][:,2]) + np.std(patient.amplitude["END_EFFECTOR"]["CCC"][:,2]),
                                                       alpha=0.2, facecolor=colorsData["CCC"])

    logViewer.ax_amplitude_endEffector_mean[2].plot(np.linspace(0,patient.nb_trials["MYO"]), np.mean(patient.amplitude["END_EFFECTOR"]["MYO"][:,2])*np.ones_like(np.linspace(0,patient.nb_trials["MYO"])), color = colorsData["MYO"], label = "myo")
    logViewer.ax_amplitude_endEffector_mean[2].fill_between(np.linspace(0,patient.nb_trials["MYO"]), np.mean(patient.amplitude["END_EFFECTOR"]["MYO"][:,2]) - np.std(patient.amplitude["END_EFFECTOR"]["MYO"][:,2]),
                                                       np.mean(patient.amplitude["END_EFFECTOR"]["MYO"][:,2]) + np.std(patient.amplitude["END_EFFECTOR"]["MYO"][:,2]),
                                                       alpha=0.2, facecolor=colorsData["MYO"])

    logViewer.ax_amplitude_endEffector_mean[2].plot(np.linspace(0,patient.nb_trials["NONE"]), np.mean(patient.amplitude["END_EFFECTOR"]["NONE"][:,2])*np.ones_like(np.linspace(0,patient.nb_trials["NONE"])), color = colorsData["NONE"], label = "none")
    logViewer.ax_amplitude_endEffector_mean[2].fill_between(np.linspace(0,patient.nb_trials["NONE"]), np.mean(patient.amplitude["END_EFFECTOR"]["NONE"][:,2]) - np.std(patient.amplitude["END_EFFECTOR"]["NONE"][:,2]),
                                                       np.mean(patient.amplitude["END_EFFECTOR"]["NONE"][:,2]) + np.std(patient.amplitude["END_EFFECTOR"]["NONE"][:,2]),
                                                       alpha=0.2, facecolor=colorsData["NONE"])
    logViewer.ax_amplitude_endEffector_mean[2].legend()

def add_amplitude_chest(patient:Patient,logViewer:LogViewer):

    ## ========= Plotting values of amplitudes ==========

    # -------------------- X axis
    logViewer.ax_amplitude_chest_values[0].plot(patient.amplitude["CHEST"]["CCC"][:,0], label = "CCC" + " patient " + str(patient.number), color = colorsData["CCC"])
    logViewer.ax_amplitude_chest_values[0].plot(patient.amplitude["CHEST"]["MYO"][:,0], label = "MYO" + " patient " + str(patient.number), color = colorsData["MYO"])
    logViewer.ax_amplitude_chest_values[0].plot(patient.amplitude["CHEST"]["NONE"][:,0], label = "NONE" + " patient " + str(patient.number), color = colorsData["NONE"])
    logViewer.ax_amplitude_chest_values[0].legend()

    # -------------------- Y axis
    logViewer.ax_amplitude_chest_values[1].plot(patient.amplitude["CHEST"]["CCC"][:,1], label = "CCC" + " patient " + str(patient.number), color = colorsData["CCC"])
    logViewer.ax_amplitude_chest_values[1].plot(patient.amplitude["CHEST"]["MYO"][:,1], label = "MYO" + " patient " + str(patient.number), color = colorsData["MYO"])
    logViewer.ax_amplitude_chest_values[1].plot(patient.amplitude["CHEST"]["NONE"][:,1], label = "NONE" + " patient " + str(patient.number), color = colorsData["NONE"])
    logViewer.ax_amplitude_chest_values[1].legend()

    # -------------------- Z axis
    logViewer.ax_amplitude_chest_values[2].plot(patient.amplitude["CHEST"]["CCC"][:,2], label = "CCC" + " patient " + str(patient.number), color = colorsData["CCC"])
    logViewer.ax_amplitude_chest_values[2].plot(patient.amplitude["CHEST"]["MYO"][:,2], label = "MYO" + " patient " + str(patient.number), color = colorsData["MYO"])
    logViewer.ax_amplitude_chest_values[2].plot(patient.amplitude["CHEST"]["NONE"][:,2], label = "NONE" + " patient " + str(patient.number), color = colorsData["NONE"])
    logViewer.ax_amplitude_chest_values[2].legend()

    ## ========= Plotting mean and std of amplitudes ==========
    # -------------------- X axis
    logViewer.ax_amplitude_chest_mean[0].plot(np.linspace(0,patient.nb_trials["CCC"]), np.mean(patient.amplitude["CHEST"]["CCC"][:,0])*np.ones_like(np.linspace(0,patient.nb_trials["CCC"])), color = colorsData["CCC"], label = "CCC")
    logViewer.ax_amplitude_chest_mean[0].fill_between(np.linspace(0,patient.nb_trials["CCC"]), np.mean(patient.amplitude["CHEST"]["CCC"][:,0]) - np.std(patient.amplitude["CHEST"]["CCC"][:,0]),
                                                       np.mean(patient.amplitude["CHEST"]["CCC"][:,0]) + np.std(patient.amplitude["CHEST"]["CCC"][:,0]),
                                                       alpha=0.2, facecolor=colorsData["CCC"])

    logViewer.ax_amplitude_chest_mean[0].plot(np.linspace(0,patient.nb_trials["MYO"]), np.mean(patient.amplitude["CHEST"]["MYO"][:,0])*np.ones_like(np.linspace(0,patient.nb_trials["MYO"])), color = colorsData["MYO"], label = "myo")
    logViewer.ax_amplitude_chest_mean[0].fill_between(np.linspace(0,patient.nb_trials["MYO"]), np.mean(patient.amplitude["CHEST"]["MYO"][:,0]) - np.std(patient.amplitude["CHEST"]["MYO"][:,0]),
                                                       np.mean(patient.amplitude["CHEST"]["MYO"][:,0]) + np.std(patient.amplitude["CHEST"]["MYO"][:,0]),
                                                       alpha=0.2, facecolor=colorsData["MYO"])

    logViewer.ax_amplitude_chest_mean[0].plot(np.linspace(0,patient.nb_trials["NONE"]), np.mean(patient.amplitude["CHEST"]["NONE"][:,0])*np.ones_like(np.linspace(0,patient.nb_trials["NONE"])), color = colorsData["NONE"], label = "none")
    logViewer.ax_amplitude_chest_mean[0].fill_between(np.linspace(0,patient.nb_trials["NONE"]), np.mean(patient.amplitude["CHEST"]["NONE"][:,0]) - np.std(patient.amplitude["CHEST"]["NONE"][:,0]),
                                                       np.mean(patient.amplitude["CHEST"]["NONE"][:,0]) + np.std(patient.amplitude["CHEST"]["NONE"][:,0]),
                                                       alpha=0.2, facecolor=colorsData["NONE"])
    logViewer.ax_amplitude_chest_mean[0].legend()

    # -------------------- Y axis
    logViewer.ax_amplitude_chest_mean[1].plot(np.linspace(0,patient.nb_trials["CCC"]), np.mean(patient.amplitude["CHEST"]["CCC"][:,1])*np.ones_like(np.linspace(0,patient.nb_trials["CCC"])), color = colorsData["CCC"], label = "CCC")
    logViewer.ax_amplitude_chest_mean[1].fill_between(np.linspace(0,patient.nb_trials["CCC"]), np.mean(patient.amplitude["CHEST"]["CCC"][:,1]) - np.std(patient.amplitude["CHEST"]["CCC"][:,1]),
                                                       np.mean(patient.amplitude["CHEST"]["CCC"][:,1]) + np.std(patient.amplitude["CHEST"]["CCC"][:,1]),
                                                       alpha=0.2, facecolor=colorsData["CCC"])

    logViewer.ax_amplitude_chest_mean[1].plot(np.linspace(0,patient.nb_trials["MYO"]), np.mean(patient.amplitude["CHEST"]["MYO"][:,1])*np.ones_like(np.linspace(0,patient.nb_trials["MYO"])), color = colorsData["MYO"], label = "myo")
    logViewer.ax_amplitude_chest_mean[1].fill_between(np.linspace(0,patient.nb_trials["MYO"]), np.mean(patient.amplitude["CHEST"]["MYO"][:,1]) - np.std(patient.amplitude["CHEST"]["MYO"][:,1]),
                                                       np.mean(patient.amplitude["CHEST"]["MYO"][:,1]) + np.std(patient.amplitude["CHEST"]["MYO"][:,1]),
                                                       alpha=0.2, facecolor=colorsData["MYO"])

    logViewer.ax_amplitude_chest_mean[1].plot(np.linspace(0,patient.nb_trials["NONE"]), np.mean(patient.amplitude["CHEST"]["NONE"][:,1])*np.ones_like(np.linspace(0,patient.nb_trials["NONE"])), color = colorsData["NONE"], label = "none")
    logViewer.ax_amplitude_chest_mean[1].fill_between(np.linspace(0,patient.nb_trials["NONE"]), np.mean(patient.amplitude["CHEST"]["NONE"][:,1]) - np.std(patient.amplitude["CHEST"]["NONE"][:,1]),
                                                       np.mean(patient.amplitude["CHEST"]["NONE"][:,1]) + np.std(patient.amplitude["CHEST"]["NONE"][:,1]),
                                                       alpha=0.2, facecolor=colorsData["NONE"])
    logViewer.ax_amplitude_chest_mean[1].legend()

    # -------------------- Z axis
    logViewer.ax_amplitude_chest_mean[2].plot(np.linspace(0,patient.nb_trials["CCC"]), np.mean(patient.amplitude["CHEST"]["CCC"][:,2])*np.ones_like(np.linspace(0,patient.nb_trials["CCC"])), color = colorsData["CCC"], label = "CCC")
    logViewer.ax_amplitude_chest_mean[2].fill_between(np.linspace(0,patient.nb_trials["CCC"]), np.mean(patient.amplitude["CHEST"]["CCC"][:,2]) - np.std(patient.amplitude["CHEST"]["CCC"][:,2]),
                                                       np.mean(patient.amplitude["CHEST"]["CCC"][:,2]) + np.std(patient.amplitude["CHEST"]["CCC"][:,2]),
                                                       alpha=0.2, facecolor=colorsData["CCC"])

    logViewer.ax_amplitude_chest_mean[2].plot(np.linspace(0,patient.nb_trials["MYO"]), np.mean(patient.amplitude["CHEST"]["MYO"][:,2])*np.ones_like(np.linspace(0,patient.nb_trials["MYO"])), color = colorsData["MYO"], label = "myo")
    logViewer.ax_amplitude_chest_mean[2].fill_between(np.linspace(0,patient.nb_trials["MYO"]), np.mean(patient.amplitude["CHEST"]["MYO"][:,2]) - np.std(patient.amplitude["CHEST"]["MYO"][:,2]),
                                                       np.mean(patient.amplitude["CHEST"]["MYO"][:,2]) + np.std(patient.amplitude["CHEST"]["MYO"][:,2]),
                                                       alpha=0.2, facecolor=colorsData["MYO"])

    logViewer.ax_amplitude_chest_mean[2].plot(np.linspace(0,patient.nb_trials["NONE"]), np.mean(patient.amplitude["CHEST"]["NONE"][:,2])*np.ones_like(np.linspace(0,patient.nb_trials["NONE"])), color = colorsData["NONE"], label = "none")
    logViewer.ax_amplitude_chest_mean[2].fill_between(np.linspace(0,patient.nb_trials["NONE"]), np.mean(patient.amplitude["CHEST"]["NONE"][:,2]) - np.std(patient.amplitude["CHEST"]["NONE"][:,2]),
                                                       np.mean(patient.amplitude["CHEST"]["NONE"][:,2]) + np.std(patient.amplitude["CHEST"]["NONE"][:,2]),
                                                       alpha=0.2, facecolor=colorsData["NONE"])
    logViewer.ax_amplitude_chest_mean[2].legend()

def add_amplitude_shoulder(patient:Patient,logViewer:LogViewer):

    ## ========= Plotting values of amplitudes ==========

    # -------------------- X axis
    logViewer.ax_amplitude_shoulder_values[0].plot(patient.amplitude["SHOULDER"]["CCC"][:,0], label = "CCC" + " patient " + str(patient.number), color = colorsData["CCC"])
    logViewer.ax_amplitude_shoulder_values[0].plot(patient.amplitude["SHOULDER"]["MYO"][:,0], label = "MYO" + " patient " + str(patient.number), color = colorsData["MYO"])
    logViewer.ax_amplitude_shoulder_values[0].plot(patient.amplitude["SHOULDER"]["NONE"][:,0], label = "NONE" + " patient " + str(patient.number), color = colorsData["NONE"])
    logViewer.ax_amplitude_shoulder_values[0].legend()

    # -------------------- Y axis
    logViewer.ax_amplitude_shoulder_values[1].plot(patient.amplitude["SHOULDER"]["CCC"][:,1], label = "CCC" + " patient " + str(patient.number), color = colorsData["CCC"])
    logViewer.ax_amplitude_shoulder_values[1].plot(patient.amplitude["SHOULDER"]["MYO"][:,1], label = "MYO" + " patient " + str(patient.number), color = colorsData["MYO"])
    logViewer.ax_amplitude_shoulder_values[1].plot(patient.amplitude["SHOULDER"]["NONE"][:,1], label = "NONE" + " patient " + str(patient.number), color = colorsData["NONE"])
    logViewer.ax_amplitude_shoulder_values[1].legend()

    # -------------------- Z axis
    logViewer.ax_amplitude_shoulder_values[2].plot(patient.amplitude["SHOULDER"]["CCC"][:,2], label = "CCC" + " patient " + str(patient.number), color = colorsData["CCC"])
    logViewer.ax_amplitude_shoulder_values[2].plot(patient.amplitude["SHOULDER"]["MYO"][:,2], label = "MYO" + " patient " + str(patient.number), color = colorsData["MYO"])
    logViewer.ax_amplitude_shoulder_values[2].plot(patient.amplitude["SHOULDER"]["NONE"][:,2], label = "NONE" + " patient " + str(patient.number), color = colorsData["NONE"])
    logViewer.ax_amplitude_shoulder_values[2].legend()

    ## ========= Plotting mean and std of amplitudes ==========
    # -------------------- X axis
    logViewer.ax_amplitude_shoulder_mean[0].plot(np.linspace(0,patient.nb_trials["CCC"]), np.mean(patient.amplitude["SHOULDER"]["CCC"][:,0])*np.ones_like(np.linspace(0,patient.nb_trials["CCC"])), color = colorsData["CCC"], label = "CCC")
    logViewer.ax_amplitude_shoulder_mean[0].fill_between(np.linspace(0,patient.nb_trials["CCC"]), np.mean(patient.amplitude["SHOULDER"]["CCC"][:,0]) - np.std(patient.amplitude["SHOULDER"]["CCC"][:,0]),
                                                       np.mean(patient.amplitude["SHOULDER"]["CCC"][:,0]) + np.std(patient.amplitude["SHOULDER"]["CCC"][:,0]),
                                                       alpha=0.2, facecolor=colorsData["CCC"])

    logViewer.ax_amplitude_shoulder_mean[0].plot(np.linspace(0,patient.nb_trials["MYO"]), np.mean(patient.amplitude["SHOULDER"]["MYO"][:,0])*np.ones_like(np.linspace(0,patient.nb_trials["MYO"])), color = colorsData["MYO"], label = "myo")
    logViewer.ax_amplitude_shoulder_mean[0].fill_between(np.linspace(0,patient.nb_trials["MYO"]), np.mean(patient.amplitude["SHOULDER"]["MYO"][:,0]) - np.std(patient.amplitude["SHOULDER"]["MYO"][:,0]),
                                                       np.mean(patient.amplitude["SHOULDER"]["MYO"][:,0]) + np.std(patient.amplitude["SHOULDER"]["MYO"][:,0]),
                                                       alpha=0.2, facecolor=colorsData["MYO"])

    logViewer.ax_amplitude_shoulder_mean[0].plot(np.linspace(0,patient.nb_trials["NONE"]), np.mean(patient.amplitude["SHOULDER"]["NONE"][:,0])*np.ones_like(np.linspace(0,patient.nb_trials["NONE"])), color = colorsData["NONE"], label = "none")
    logViewer.ax_amplitude_shoulder_mean[0].fill_between(np.linspace(0,patient.nb_trials["NONE"]), np.mean(patient.amplitude["SHOULDER"]["NONE"][:,0]) - np.std(patient.amplitude["SHOULDER"]["NONE"][:,0]),
                                                       np.mean(patient.amplitude["SHOULDER"]["NONE"][:,0]) + np.std(patient.amplitude["SHOULDER"]["NONE"][:,0]),
                                                       alpha=0.2, facecolor=colorsData["NONE"])
    logViewer.ax_amplitude_shoulder_mean[0].legend()

    # -------------------- Y axis
    logViewer.ax_amplitude_shoulder_mean[1].plot(np.linspace(0,patient.nb_trials["CCC"]), np.mean(patient.amplitude["SHOULDER"]["CCC"][:,1])*np.ones_like(np.linspace(0,patient.nb_trials["CCC"])), color = colorsData["CCC"], label = "CCC")
    logViewer.ax_amplitude_shoulder_mean[1].fill_between(np.linspace(0,patient.nb_trials["CCC"]), np.mean(patient.amplitude["SHOULDER"]["CCC"][:,1]) - np.std(patient.amplitude["SHOULDER"]["CCC"][:,1]),
                                                       np.mean(patient.amplitude["SHOULDER"]["CCC"][:,1]) + np.std(patient.amplitude["SHOULDER"]["CCC"][:,1]),
                                                       alpha=0.2, facecolor=colorsData["CCC"])

    logViewer.ax_amplitude_shoulder_mean[1].plot(np.linspace(0,patient.nb_trials["MYO"]), np.mean(patient.amplitude["SHOULDER"]["MYO"][:,1])*np.ones_like(np.linspace(0,patient.nb_trials["MYO"])), color = colorsData["MYO"], label = "myo")
    logViewer.ax_amplitude_shoulder_mean[1].fill_between(np.linspace(0,patient.nb_trials["MYO"]), np.mean(patient.amplitude["SHOULDER"]["MYO"][:,1]) - np.std(patient.amplitude["SHOULDER"]["MYO"][:,1]),
                                                       np.mean(patient.amplitude["SHOULDER"]["MYO"][:,1]) + np.std(patient.amplitude["SHOULDER"]["MYO"][:,1]),
                                                       alpha=0.2, facecolor=colorsData["MYO"])

    logViewer.ax_amplitude_shoulder_mean[1].plot(np.linspace(0,patient.nb_trials["NONE"]), np.mean(patient.amplitude["SHOULDER"]["NONE"][:,1])*np.ones_like(np.linspace(0,patient.nb_trials["NONE"])), color = colorsData["NONE"], label = "none")
    logViewer.ax_amplitude_shoulder_mean[1].fill_between(np.linspace(0,patient.nb_trials["NONE"]), np.mean(patient.amplitude["SHOULDER"]["NONE"][:,1]) - np.std(patient.amplitude["SHOULDER"]["NONE"][:,1]),
                                                       np.mean(patient.amplitude["SHOULDER"]["NONE"][:,1]) + np.std(patient.amplitude["SHOULDER"]["NONE"][:,1]),
                                                       alpha=0.2, facecolor=colorsData["NONE"])
    logViewer.ax_amplitude_shoulder_mean[1].legend()

    # -------------------- Z axis
    logViewer.ax_amplitude_shoulder_mean[2].plot(np.linspace(0,patient.nb_trials["CCC"]), np.mean(patient.amplitude["SHOULDER"]["CCC"][:,2])*np.ones_like(np.linspace(0,patient.nb_trials["CCC"])), color = colorsData["CCC"], label = "CCC")
    logViewer.ax_amplitude_shoulder_mean[2].fill_between(np.linspace(0,patient.nb_trials["CCC"]), np.mean(patient.amplitude["SHOULDER"]["CCC"][:,2]) - np.std(patient.amplitude["SHOULDER"]["CCC"][:,2]),
                                                       np.mean(patient.amplitude["SHOULDER"]["CCC"][:,2]) + np.std(patient.amplitude["SHOULDER"]["CCC"][:,2]),
                                                       alpha=0.2, facecolor=colorsData["CCC"])

    logViewer.ax_amplitude_shoulder_mean[2].plot(np.linspace(0,patient.nb_trials["MYO"]), np.mean(patient.amplitude["SHOULDER"]["MYO"][:,2])*np.ones_like(np.linspace(0,patient.nb_trials["MYO"])), color = colorsData["MYO"], label = "myo")
    logViewer.ax_amplitude_shoulder_mean[2].fill_between(np.linspace(0,patient.nb_trials["MYO"]), np.mean(patient.amplitude["SHOULDER"]["MYO"][:,2]) - np.std(patient.amplitude["SHOULDER"]["MYO"][:,2]),
                                                       np.mean(patient.amplitude["SHOULDER"]["MYO"][:,2]) + np.std(patient.amplitude["SHOULDER"]["MYO"][:,2]),
                                                       alpha=0.2, facecolor=colorsData["MYO"])

    logViewer.ax_amplitude_shoulder_mean[2].plot(np.linspace(0,patient.nb_trials["NONE"]), np.mean(patient.amplitude["SHOULDER"]["NONE"][:,2])*np.ones_like(np.linspace(0,patient.nb_trials["NONE"])), color = colorsData["NONE"], label = "none")
    logViewer.ax_amplitude_shoulder_mean[2].fill_between(np.linspace(0,patient.nb_trials["NONE"]), np.mean(patient.amplitude["SHOULDER"]["NONE"][:,2]) - np.std(patient.amplitude["SHOULDER"]["NONE"][:,2]),
                                                       np.mean(patient.amplitude["SHOULDER"]["NONE"][:,2]) + np.std(patient.amplitude["SHOULDER"]["NONE"][:,2]),
                                                       alpha=0.2, facecolor=colorsData["NONE"])
    logViewer.ax_amplitude_shoulder_mean[2].legend()

def add_amplitude_elbow(patient:Patient,logViewer:LogViewer):

    ## ========= Plotting values of amplitudes ==========

    # -------------------- X axis
    logViewer.ax_amplitude_elbow_values[0].plot(patient.amplitude["ELBOW"]["CCC"][:,0], label = "CCC" + " patient " + str(patient.number), color = colorsData["CCC"])
    logViewer.ax_amplitude_elbow_values[0].plot(patient.amplitude["ELBOW"]["MYO"][:,0], label = "MYO" + " patient " + str(patient.number), color = colorsData["MYO"])
    logViewer.ax_amplitude_elbow_values[0].plot(patient.amplitude["ELBOW"]["NONE"][:,0], label = "NONE" + " patient " + str(patient.number), color = colorsData["NONE"])
    logViewer.ax_amplitude_elbow_values[0].legend()

    # -------------------- Y axis
    logViewer.ax_amplitude_elbow_values[1].plot(patient.amplitude["ELBOW"]["CCC"][:,1], label = "CCC" + " patient " + str(patient.number), color = colorsData["CCC"])
    logViewer.ax_amplitude_elbow_values[1].plot(patient.amplitude["ELBOW"]["MYO"][:,1], label = "MYO" + " patient " + str(patient.number), color = colorsData["MYO"])
    logViewer.ax_amplitude_elbow_values[1].plot(patient.amplitude["ELBOW"]["NONE"][:,1], label = "NONE" + " patient " + str(patient.number), color = colorsData["NONE"])
    logViewer.ax_amplitude_elbow_values[1].legend()

    # -------------------- Z axis
    logViewer.ax_amplitude_elbow_values[2].plot(patient.amplitude["ELBOW"]["CCC"][:,2], label = "CCC" + " patient " + str(patient.number), color = colorsData["CCC"])
    logViewer.ax_amplitude_elbow_values[2].plot(patient.amplitude["ELBOW"]["MYO"][:,2], label = "MYO" + " patient " + str(patient.number), color = colorsData["MYO"])
    logViewer.ax_amplitude_elbow_values[2].plot(patient.amplitude["ELBOW"]["NONE"][:,2], label = "NONE" + " patient " + str(patient.number), color = colorsData["NONE"])
    logViewer.ax_amplitude_elbow_values[2].legend()

    ## ========= Plotting mean and std of amplitudes ==========
    # -------------------- X axis
    logViewer.ax_amplitude_elbow_mean[0].plot(np.linspace(0,patient.nb_trials["CCC"]), np.mean(patient.amplitude["ELBOW"]["CCC"][:,0])*np.ones_like(np.linspace(0,patient.nb_trials["CCC"])), color = colorsData["CCC"], label = "CCC")
    logViewer.ax_amplitude_elbow_mean[0].fill_between(np.linspace(0,patient.nb_trials["CCC"]), np.mean(patient.amplitude["ELBOW"]["CCC"][:,0]) - np.std(patient.amplitude["ELBOW"]["CCC"][:,0]),
                                                       np.mean(patient.amplitude["ELBOW"]["CCC"][:,0]) + np.std(patient.amplitude["ELBOW"]["CCC"][:,0]),
                                                       alpha=0.2, facecolor=colorsData["CCC"])

    logViewer.ax_amplitude_elbow_mean[0].plot(np.linspace(0,patient.nb_trials["MYO"]), np.mean(patient.amplitude["ELBOW"]["MYO"][:,0])*np.ones_like(np.linspace(0,patient.nb_trials["MYO"])), color = colorsData["MYO"], label = "myo")
    logViewer.ax_amplitude_elbow_mean[0].fill_between(np.linspace(0,patient.nb_trials["MYO"]), np.mean(patient.amplitude["ELBOW"]["MYO"][:,0]) - np.std(patient.amplitude["ELBOW"]["MYO"][:,0]),
                                                       np.mean(patient.amplitude["ELBOW"]["MYO"][:,0]) + np.std(patient.amplitude["ELBOW"]["MYO"][:,0]),
                                                       alpha=0.2, facecolor=colorsData["MYO"])

    logViewer.ax_amplitude_elbow_mean[0].plot(np.linspace(0,patient.nb_trials["NONE"]), np.mean(patient.amplitude["ELBOW"]["NONE"][:,0])*np.ones_like(np.linspace(0,patient.nb_trials["NONE"])), color = colorsData["NONE"], label = "none")
    logViewer.ax_amplitude_elbow_mean[0].fill_between(np.linspace(0,patient.nb_trials["NONE"]), np.mean(patient.amplitude["ELBOW"]["NONE"][:,0]) - np.std(patient.amplitude["ELBOW"]["NONE"][:,0]),
                                                       np.mean(patient.amplitude["ELBOW"]["NONE"][:,0]) + np.std(patient.amplitude["ELBOW"]["NONE"][:,0]),
                                                       alpha=0.2, facecolor=colorsData["NONE"])
    logViewer.ax_amplitude_elbow_mean[0].legend()

    # -------------------- Y axis
    logViewer.ax_amplitude_elbow_mean[1].plot(np.linspace(0,patient.nb_trials["CCC"]), np.mean(patient.amplitude["ELBOW"]["CCC"][:,1])*np.ones_like(np.linspace(0,patient.nb_trials["CCC"])), color = colorsData["CCC"], label = "CCC")
    logViewer.ax_amplitude_elbow_mean[1].fill_between(np.linspace(0,patient.nb_trials["CCC"]), np.mean(patient.amplitude["ELBOW"]["CCC"][:,1]) - np.std(patient.amplitude["ELBOW"]["CCC"][:,1]),
                                                       np.mean(patient.amplitude["ELBOW"]["CCC"][:,1]) + np.std(patient.amplitude["ELBOW"]["CCC"][:,1]),
                                                       alpha=0.2, facecolor=colorsData["CCC"])

    logViewer.ax_amplitude_elbow_mean[1].plot(np.linspace(0,patient.nb_trials["MYO"]), np.mean(patient.amplitude["ELBOW"]["MYO"][:,1])*np.ones_like(np.linspace(0,patient.nb_trials["MYO"])), color = colorsData["MYO"], label = "myo")
    logViewer.ax_amplitude_elbow_mean[1].fill_between(np.linspace(0,patient.nb_trials["MYO"]), np.mean(patient.amplitude["ELBOW"]["MYO"][:,1]) - np.std(patient.amplitude["ELBOW"]["MYO"][:,1]),
                                                       np.mean(patient.amplitude["ELBOW"]["MYO"][:,1]) + np.std(patient.amplitude["ELBOW"]["MYO"][:,1]),
                                                       alpha=0.2, facecolor=colorsData["MYO"])

    logViewer.ax_amplitude_elbow_mean[1].plot(np.linspace(0,patient.nb_trials["NONE"]), np.mean(patient.amplitude["ELBOW"]["NONE"][:,1])*np.ones_like(np.linspace(0,patient.nb_trials["NONE"])), color = colorsData["NONE"], label = "none")
    logViewer.ax_amplitude_elbow_mean[1].fill_between(np.linspace(0,patient.nb_trials["NONE"]), np.mean(patient.amplitude["ELBOW"]["NONE"][:,1]) - np.std(patient.amplitude["ELBOW"]["NONE"][:,1]),
                                                       np.mean(patient.amplitude["ELBOW"]["NONE"][:,1]) + np.std(patient.amplitude["ELBOW"]["NONE"][:,1]),
                                                       alpha=0.2, facecolor=colorsData["NONE"])
    logViewer.ax_amplitude_elbow_mean[1].legend()

    # -------------------- Z axis
    logViewer.ax_amplitude_elbow_mean[2].plot(np.linspace(0,patient.nb_trials["CCC"]), np.mean(patient.amplitude["ELBOW"]["CCC"][:,2])*np.ones_like(np.linspace(0,patient.nb_trials["CCC"])), color = colorsData["CCC"], label = "CCC")
    logViewer.ax_amplitude_elbow_mean[2].fill_between(np.linspace(0,patient.nb_trials["CCC"]), np.mean(patient.amplitude["ELBOW"]["CCC"][:,2]) - np.std(patient.amplitude["ELBOW"]["CCC"][:,2]),
                                                       np.mean(patient.amplitude["ELBOW"]["CCC"][:,2]) + np.std(patient.amplitude["ELBOW"]["CCC"][:,2]),
                                                       alpha=0.2, facecolor=colorsData["CCC"])

    logViewer.ax_amplitude_elbow_mean[2].plot(np.linspace(0,patient.nb_trials["MYO"]), np.mean(patient.amplitude["ELBOW"]["MYO"][:,2])*np.ones_like(np.linspace(0,patient.nb_trials["MYO"])), color = colorsData["MYO"], label = "myo")
    logViewer.ax_amplitude_elbow_mean[2].fill_between(np.linspace(0,patient.nb_trials["MYO"]), np.mean(patient.amplitude["ELBOW"]["MYO"][:,2]) - np.std(patient.amplitude["ELBOW"]["MYO"][:,2]),
                                                       np.mean(patient.amplitude["ELBOW"]["MYO"][:,2]) + np.std(patient.amplitude["ELBOW"]["MYO"][:,2]),
                                                       alpha=0.2, facecolor=colorsData["MYO"])

    logViewer.ax_amplitude_elbow_mean[2].plot(np.linspace(0,patient.nb_trials["NONE"]), np.mean(patient.amplitude["ELBOW"]["NONE"][:,2])*np.ones_like(np.linspace(0,patient.nb_trials["NONE"])), color = colorsData["NONE"], label = "none")
    logViewer.ax_amplitude_elbow_mean[2].fill_between(np.linspace(0,patient.nb_trials["NONE"]), np.mean(patient.amplitude["ELBOW"]["NONE"][:,2]) - np.std(patient.amplitude["ELBOW"]["NONE"][:,2]),
                                                       np.mean(patient.amplitude["ELBOW"]["NONE"][:,2]) + np.std(patient.amplitude["ELBOW"]["NONE"][:,2]),
                                                       alpha=0.2, facecolor=colorsData["NONE"])
    logViewer.ax_amplitude_elbow_mean[2].legend()

def add_endEffector_velocity(log:Log,logViewer:LogViewer):

    for iAxis in range(3):
        logViewer.ax_endEffector_velocity[iAxis].plot(log.optitrackData.timeForVel[1:],log.optitrackData.endEffector_velocity[:,iAxis], linewidth=1.5, label = log.label, color = log.color)
        logViewer.ax_endEffector_velocity[iAxis].legend()


    endEffector_velocity = [np.linalg.norm(log.optitrackData.endEffector_velocity[i,:]) for i in range(len(log.optitrackData.timeForVel) - 1)]
    logViewer.ax_endEffector_velocity[3].plot(log.optitrackData.timeForVel[1:],endEffector_velocity, linewidth=1.5, label = log.label, color = log.color)
    logViewer.ax_endEffector_velocity[3].legend()

def add_globalOverTrials_body(patient:Patient, logViewer:LogViewer):

    for logtype in LOGTYPES:
        mean_shoulder = patient.globalMetricsTrials["SHOULDER"][logtype]["MEAN"]
        std_shoulder = patient.globalMetricsTrials["SHOULDER"][logtype]["STD"]
        mean_elbow = patient.globalMetricsTrials["ELBOW"][logtype]["MEAN"]
        std_elbow = patient.globalMetricsTrials["ELBOW"][logtype]["STD"]

        for iAxis in range(3):
            trials = range(patient.nb_trials[logtype])

            logViewer.ax_globalOverTrials_shoulder[iAxis].plot(mean_shoulder[:,iAxis], color = colorsData[logtype], label = logtype )
            logViewer.ax_globalOverTrials_shoulder[iAxis].fill_between(trials, mean_shoulder[:,iAxis]-std_shoulder[:,iAxis], mean_shoulder[:,iAxis]+std_shoulder[:,iAxis], alpha=0.2, facecolor=colorsData[logtype])
            logViewer.ax_globalOverTrials_shoulder[iAxis].legend()

            logViewer.ax_globalOverTrials_elbow[iAxis].plot(mean_elbow[:,iAxis], color = colorsData[logtype], label = logtype )
            logViewer.ax_globalOverTrials_elbow[iAxis].fill_between(trials, mean_elbow[:,iAxis]-std_elbow[:,iAxis], mean_elbow[:,iAxis]+std_elbow[:,iAxis], alpha=0.2, facecolor=colorsData[logtype])
            logViewer.ax_globalOverTrials_elbow[iAxis].legend()

def add_globalOverTrials_endEffector_velocity(patient:Patient, logViewer:LogViewer):

    for logtype in LOGTYPES:
        mean = patient.globalMetricsTrials["END_EFFECTOR"][logtype]["MEAN"]
        std = patient.globalMetricsTrials["END_EFFECTOR"][logtype]["STD"]

        for iAxis in range(3):
            trials = range(patient.nb_trials[logtype])

            logViewer.ax_globalOverTrials_endEffector[iAxis].plot(mean[:,iAxis], color = colorsData[logtype], label = logtype )
            logViewer.ax_globalOverTrials_endEffector[iAxis].fill_between(trials, mean[:,iAxis]-std[:,iAxis], mean[:,iAxis]+std[:,iAxis], alpha=0.2, facecolor=colorsData[logtype])
            logViewer.ax_globalOverTrials_endEffector[iAxis].legend()

def add_globalOverTrials_chestOrientation(patient:Patient, logViewer:LogViewer):

    for logtype in LOGTYPES:
        mean = patient.globalMetricsTrials["CHEST"][logtype]["MEAN"]
        std = patient.globalMetricsTrials["CHEST"][logtype]["STD"]

        for iAxis in range(3):
            trials = range(patient.nb_trials[logtype])

            logViewer.ax_globalOverTrials_chest[iAxis].plot(mean[:,iAxis], color = colorsData[logtype], label = logtype )
            logViewer.ax_globalOverTrials_chest[iAxis].fill_between(trials, mean[:,iAxis]-std[:,iAxis], mean[:,iAxis]+std[:,iAxis], alpha=0.2, facecolor=colorsData[logtype])
            logViewer.ax_globalOverTrials_chest[iAxis].legend()

def add_endEffector_efficiency(log:Log, logViewer:LogViewer):

    endEffector_extremal_values = np.zeros((3,2))
    deltaEndEffector = np.zeros((log.optitrackData.endEffector_position.shape[0]-1,3))

    for iAxis in range(3):
        endEffector_extremal_values[iAxis,:] = np.array([log.optitrackData.endEffector_position[0,iAxis],log.optitrackData.endEffector_position[-1,iAxis]])
        deltaEndEffector[:,iAxis] = np.diff(log.optitrackData.endEffector_position[:,iAxis]) # Used to compute the chord length

    # Compute length of trajectory
    straightDistance = np.linalg.norm([endEffector_extremal_values[:,1] - endEffector_extremal_values[:,0]]),
    trueDistance = 0
    for dX in range(deltaEndEffector.shape[0]):
        trueDistance += np.linalg.norm(deltaEndEffector[dX,:])

    logViewer.ax_endEffector_linear_trajectory.plot(log.optitrackData.endEffector_position[:,0], log.optitrackData.endEffector_position[:,1], log.optitrackData.endEffector_position[:,2])
    logViewer.ax_endEffector_linear_trajectory.plot(endEffector_extremal_values[0,:], endEffector_extremal_values[1,:], endEffector_extremal_values[2,:], linestyle = '--', color = 'g')
    logViewer.ax_endEffector_angular_trajectory.plot(log.optitrackData.endEffector_rotation[:,0], log.optitrackData.endEffector_rotation[:,1], log.optitrackData.endEffector_rotation[:,2])
    logViewer.ax_endEffector_trajectory_effiency.set_axis_off()
    logViewer.ax_endEffector_trajectory_effiency.text(0, 0.5, 'Linear effiency : {}'.format(straightDistance/trueDistance))

def add_globalOverTargets_body(targetNum, patient:Patient, logViewer:LogViewer):

    meanSHOULDER, stdSHOULDER = patient.computeGlobalDataOverTargets(targetNum, "SHOULDER")
    meanELBOW, stdELBOW = patient.computeGlobalDataOverTargets(targetNum, "ELBOW")

    for iAxis in range(3):
        for logtype in LOGTYPES_EXP:
            logViewer.ax_globalOverTargets_shoulder[iAxis].plot(timePercentage, meanSHOULDER[logtype][:,iAxis], linewidth = 1.5, color = colorsData[logtype], label = logtype)
            logViewer.ax_globalOverTargets_shoulder[iAxis].fill_between(timePercentage, meanSHOULDER[logtype][:,iAxis] - stdSHOULDER[logtype][:,iAxis], meanSHOULDER[logtype][:,iAxis] + stdSHOULDER[logtype][:,iAxis],
                                                                        alpha=0.2, facecolor=colorsData[logtype])
            logViewer.ax_globalOverTargets_shoulder[iAxis].legend()

            logViewer.ax_globalOverTargets_elbow[iAxis].plot(timePercentage, meanELBOW[logtype][:,iAxis], linewidth = 1.5, color = colorsData[logtype], label = logtype)
            logViewer.ax_globalOverTargets_elbow[iAxis].fill_between(timePercentage, meanELBOW[logtype][:,iAxis] - stdELBOW[logtype][:,iAxis], meanELBOW[logtype][:,iAxis] + stdSHOULDER[logtype][:,iAxis],
                                                                        alpha=0.2, facecolor=colorsData[logtype])
            logViewer.ax_globalOverTargets_elbow[iAxis].legend()
    logViewer.globalOverTargetsBodyPositionFigure.suptitle("Target "+str(targetNum))

def add_globalOverTargets_chest(targetNum,patient:Patient, logViewer:LogViewer):
    mean, std = patient.computeGlobalDataOverTargets(targetNum, "CHEST")
    for iAxis in range(3):
        for logtype in LOGTYPES_EXP:
            logViewer.ax_globalOverTargets_chest[iAxis].plot(timePercentage, mean[logtype][:,iAxis], linewidth = 1.5, color = colorsData[logtype], label = logtype)
            logViewer.ax_globalOverTargets_chest[iAxis].fill_between(timePercentage,mean[logtype][:,iAxis] - std[logtype][:,iAxis], mean[logtype][:,iAxis]+std[logtype][:,iAxis], alpha = 0.2, facecolor = colorsData[logtype])
            logViewer.ax_globalOverTargets_chest[iAxis].legend()
    logViewer.globalOverTargetsChestOrientationFigure.suptitle("Target " + str(targetNum))

def add_globalOverTargets_endEffector(targetNum, patient:Patient, logViewer:LogViewer):
    mean, std = patient.computeGlobalDataOverTargets(targetNum, "END_EFFECTOR")
    for iAxis in range(3):
        for logtype in LOGTYPES_EXP:
            logViewer.ax_globalOverTargets_endEffector[iAxis].plot(timePercentage, mean[logtype][:,iAxis], linewidth = 1.5, color = colorsData[logtype], label = logtype)
            logViewer.ax_globalOverTargets_endEffector[iAxis].fill_between(timePercentage,mean[logtype][:,iAxis] - std[logtype][:,iAxis], mean[logtype][:,iAxis]+std[logtype][:,iAxis], alpha = 0.2, facecolor = colorsData[logtype])
            logViewer.ax_globalOverTargets_endEffector[iAxis].legend()
    logViewer.globalOverTargetsEndEffectorFigure.suptitle("Target " + str(targetNum))

def dispProthesisUse(targetNum,patient:Patient):

    mean, std, = patient.computeGlobalDataOverTargets(targetNum,"PROTHESIS_VEL")
    fig = plt.figure()
    fig.canvas.manager.set_window_title('Use of DoF over targets')
    fig.suptitle("Target :" + str(targetNum))
    ax = fig.subplots(1,2)
    ax[0].set_title("Flexion-extension")
    ax[1].set_title("Prono-Supination")
    fig.set_facecolor('#CCCCCC')

    for i in range(2):
        for logtype in LOGTYPES_EXP:
            ax[i].plot(timePercentage, mean[logtype][:,i], color = colorsData[logtype])
            ax[i].fill_between(timePercentage, mean[logtype][:,i] - std[logtype][:,i], mean[logtype][:,i]+std[logtype][:,i], color = colorsData[logtype],  alpha = 0.2)
        ax[i].grid()
        ax[i].set_ylim(-1,1)
    fig.show()

# ====== Clearing functions ============
def clear_prothesis_encoder_data(logViewer:LogViewer):

    logViewer.ax_pronosup[0].cla()
    logViewer.ax_pronosup[0].grid()

    logViewer.ax_flexExt[0].cla()
    logViewer.ax_flexExt[0].grid()


    # Adding velocities
    logViewer.ax_pronosup[1].cla()
    logViewer.ax_pronosup[1].grid()

    logViewer.ax_flexExt[1].cla()
    logViewer.ax_flexExt[1].grid()

def clear_arm_IMU_data(logViewer:LogViewer):

    logViewer.ax_armImu[0].cla()
    logViewer.ax_armImu[0].grid()

    logViewer.ax_armImu[1].cla()
    logViewer.ax_armImu[1].grid()

def clear_chest_IMU_data(logViewer:LogViewer):

    logViewer.ax_chestImu[0].cla()
    logViewer.ax_chestImu[0].grid()

    logViewer.ax_chestImu[1].cla()
    logViewer.ax_chestImu[1].grid()

    logViewer.ax_chestImu[2].cla()
    logViewer.ax_chestImu[2].grid()

def clear_body_position_data(logViewer:LogViewer):
    ''' Clear body position data but keeping the windows and subfigures'''

    # Removing x position
    logViewer.ax_prothesis_pos[0].cla()
    logViewer.ax_prothesis_pos[0].grid()

    logViewer.ax_shoulder_pos[0].cla()
    logViewer.ax_shoulder_pos[0].grid()

    logViewer.ax_elbow_pos[0].cla()
    logViewer.ax_elbow_pos[0].grid()

    logViewer.ax_hip_pos[0].cla()
    logViewer.ax_hip_pos[0].grid()


    # Removing y position
    logViewer.ax_prothesis_pos[1].cla()
    logViewer.ax_prothesis_pos[1].grid()

    logViewer.ax_shoulder_pos[1].cla()
    logViewer.ax_shoulder_pos[1].grid()

    logViewer.ax_elbow_pos[1].cla()
    logViewer.ax_elbow_pos[1].grid()

    logViewer.ax_hip_pos[1].cla()
    logViewer.ax_hip_pos[1].grid()


    # Removing z position
    logViewer.ax_prothesis_pos[2].cla()
    logViewer.ax_prothesis_pos[2].grid()

    logViewer.ax_shoulder_pos[2].cla()
    logViewer.ax_shoulder_pos[2].grid()

    logViewer.ax_elbow_pos[2].cla()
    logViewer.ax_elbow_pos[2].grid()

    logViewer.ax_hip_pos[2].cla()
    logViewer.ax_hip_pos[2].grid()

def clear_body_orientation_data(logViewer:LogViewer):
    ''' Clear body orientation data but keeping the windows and subfigures'''

    # Removing roll
    logViewer.ax_prothesis_rot[0].cla()
    logViewer.ax_prothesis_rot[0].grid()

    logViewer.ax_shoulder_rot[0].cla()
    logViewer.ax_shoulder_rot[0].grid()

    logViewer.ax_elbow_rot[0].cla()
    logViewer.ax_elbow_rot[0].grid()

    logViewer.ax_hip_rot[0].cla()
    logViewer.ax_hip_rot[0].grid()


    # Removing pitch
    logViewer.ax_prothesis_rot[1].cla()
    logViewer.ax_prothesis_rot[1].grid()

    logViewer.ax_shoulder_rot[1].cla()
    logViewer.ax_shoulder_rot[1].grid()

    logViewer.ax_elbow_rot[1].cla()
    logViewer.ax_elbow_rot[1].grid()

    logViewer.ax_hip_rot[1].cla()
    logViewer.ax_hip_rot[1].grid()


    # Removing yaw
    logViewer.ax_prothesis_rot[2].cla()
    logViewer.ax_prothesis_rot[2].grid()

    logViewer.ax_shoulder_rot[2].cla()
    logViewer.ax_shoulder_rot[2].grid()

    logViewer.ax_elbow_rot[2].cla()
    logViewer.ax_elbow_rot[2].grid()

    logViewer.ax_hip_rot[2].cla()
    logViewer.ax_hip_rot[2].grid()

def clear_myoButtons_data(logViewer:LogViewer):
    logViewer.axesbuttonActivation[0,0].cla()
    logViewer.axesbuttonActivation[0,1].cla()
    logViewer.axesbuttonActivation[1,0].cla()
    logViewer.axesbuttonActivation[1,1].cla()

def clear_cccButton_data(logViewer:LogViewer):
    logViewer.axeCCCActivation.cla()

def clear_shoulder_elbow_compensation(logViewer:LogViewer):
    logViewer.ax_shoulderElbowComp[0].cla()
    logViewer.ax_shoulderElbowComp[0].grid()

    logViewer.ax_shoulderElbowComp[1].cla()
    logViewer.ax_shoulderElbowComp[1].grid()

def clear_torso_compensations(logViewer:LogViewer):
    logViewer.ax_torsoComp.cla()
    logViewer.ax_torsoComp.grid()

def clear_durations(logViewer:LogViewer):
    logViewer.ax_durations.cla()
    logViewer.ax_durations.grid()

def clear_amplitude_prothesis(logViewer:LogViewer):

    logViewer.ax_amplitude_prothesis_values[0].cla()
    logViewer.ax_amplitude_prothesis_values[0].grid()

    logViewer.ax_amplitude_prothesis_values[1].cla
    logViewer.ax_amplitude_prothesis_values[1].grid()

    logViewer.ax_amplitude_prothesis_mean[0].cla()
    logViewer.ax_amplitude_prothesis_mean[0].grid()

    logViewer.ax_amplitude_prothesis_mean[1].cla
    logViewer.ax_amplitude_prothesis_mean[1].grid()

def clear_amplitude_endEffector(logViewer:LogViewer):

    logViewer.ax_amplitude_endEffector_values[0].cla()
    logViewer.ax_amplitude_endEffector_values[0].grid()

    logViewer.ax_amplitude_endEffector_values[1].cla()
    logViewer.ax_amplitude_endEffector_values[1].grid()

    logViewer.ax_amplitude_endEffector_values[2].cla()
    logViewer.ax_amplitude_endEffector_values[2].grid()

    logViewer.ax_amplitude_endEffector_mean[0].cla()
    logViewer.ax_amplitude_endEffector_mean[0].grid()

    logViewer.ax_amplitude_endEffector_mean[1].cla()
    logViewer.ax_amplitude_endEffector_mean[1].grid()

    logViewer.ax_amplitude_endEffector_mean[2].cla()
    logViewer.ax_amplitude_endEffector_mean[2].grid()

def clear_amplitude_chest(logViewer:LogViewer):
    logViewer.ax_amplitude_chest_values[0].cla()
    logViewer.ax_amplitude_chest_values[0].grid()

    logViewer.ax_amplitude_chest_values[1].cla()
    logViewer.ax_amplitude_chest_values[1].grid()

    logViewer.ax_amplitude_chest_values[2].cla()
    logViewer.ax_amplitude_chest_values[2].grid()

    logViewer.ax_amplitude_chest_mean[0].cla()
    logViewer.ax_amplitude_chest_mean[0].grid()

    logViewer.ax_amplitude_chest_mean[1].cla()
    logViewer.ax_amplitude_chest_mean[1].grid()

    logViewer.ax_amplitude_chest_mean[2].cla()
    logViewer.ax_amplitude_chest_mean[2].grid()

def clear_amplitude_shoulder(logViewer:LogViewer):

    logViewer.ax_amplitude_shoulder_values[0].cla()
    logViewer.ax_amplitude_shoulder_values[0].grid()

    logViewer.ax_amplitude_shoulder_values[1].cla()
    logViewer.ax_amplitude_shoulder_values[1].grid()

    logViewer.ax_amplitude_shoulder_values[2].cla()
    logViewer.ax_amplitude_shoulder_values[2].grid()

    logViewer.ax_amplitude_shoulder_mean[0].cla()
    logViewer.ax_amplitude_shoulder_mean[0].grid()

    logViewer.ax_amplitude_shoulder_mean[1].cla()
    logViewer.ax_amplitude_shoulder_mean[1].grid()

    logViewer.ax_amplitude_shoulder_mean[2].cla()
    logViewer.ax_amplitude_shoulder_mean[2].grid()

def clear_amplitude_elbow(logViewer:LogViewer):
    logViewer.ax_amplitude_elbow_values[0].cla()
    logViewer.ax_amplitude_elbow_values[0].grid()

    logViewer.ax_amplitude_elbow_values[1].cla()
    logViewer.ax_amplitude_elbow_values[1].grid()

    logViewer.ax_amplitude_elbow_values[2].cla()
    logViewer.ax_amplitude_elbow_values[2].grid()

    logViewer.ax_amplitude_elbow_mean[0].cla()
    logViewer.ax_amplitude_elbow_mean[0].grid()

    logViewer.ax_amplitude_elbow_mean[1].cla()
    logViewer.ax_amplitude_elbow_mean[1].grid()

    logViewer.ax_amplitude_elbow_mean[2].cla()
    logViewer.ax_amplitude_elbow_mean[2].grid()

def clear_endEffector_velocity(logViewer:LogViewer):
    logViewer.ax_endEffector_velocity[0].cla()
    logViewer.ax_endEffector_velocity[0].grid()

    logViewer.ax_endEffector_velocity[1].cla()
    logViewer.ax_endEffector_velocity[1].grid()

    logViewer.ax_endEffector_velocity[2].cla()
    logViewer.ax_endEffector_velocity[2].grid()

    logViewer.ax_endEffector_velocity[3].cla()
    logViewer.ax_endEffector_velocity[3].grid()

def clear_globalOverTrials_body(logViewer:LogViewer):
    for iAxis in range(3):
        logViewer.ax_globalOverTrials_shoulder[iAxis].cla()
        logViewer.ax_globalOverTrials_shoulder[iAxis].grid()
        logViewer.ax_globalOverTrials_elbow[iAxis].cla()
        logViewer.ax_globalOverTrials_elbow[iAxis].grid()

def clear_globalOverTrials_chestOrientation(logViewer:LogViewer):
    for iAxis in range(3):
        logViewer.ax_globalOverTrials_chest[iAxis].cla()
        logViewer.ax_globalOverTrials_chest[iAxis].grid()

def clear_globalOverTrials_endEffector_velocity(logViewer:LogViewer):
    for iAxis in range(3):
        logViewer.ax_globalOverTrials_endEffector[iAxis].cla()
        logViewer.ax_globalOverTrials_endEffector[iAxis].grid()

def clear_endEffector_efficiency(logViewer:LogViewer):
    logViewer.ax_endEffector_angular_trajectory.cla()
    logViewer.ax_endEffector_linear_trajectory.cla()
    logViewer.ax_endEffector_trajectory_effiency.cla()
    logViewer.ax_endEffector_trajectory_effiency.set_axis_off()

def clear_globalOverTargets_endEffector(logViewer:LogViewer):
    for iAxis in range(3):
        logViewer.ax_globalOverTargets_endEffector[iAxis].cla()
        logViewer.ax_globalOverTargets_endEffector[iAxis].grid()

def clear_globalOverTargets_chest(logViewer:LogViewer):
    for iAxis in range(3):
        logViewer.ax_globalOverTargets_chest[iAxis].cla()
        logViewer.ax_globalOverTargets_chest[iAxis].grid()

def clear_globalOverTargets_body(logViewer:LogViewer):
    for iAxis in range(3):
        logViewer.ax_globalOverTargets_elbow[iAxis].cla()
        logViewer.ax_globalOverTargets_elbow[iAxis].grid()

        logViewer.ax_globalOverTargets_shoulder[iAxis].cla()
        logViewer.ax_globalOverTargets_shoulder[iAxis].grid()