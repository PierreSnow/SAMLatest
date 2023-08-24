from logClass import *

def add_prothesis_encoder_data(log,logViewer):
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

def add_IMUs_data(log,logViewer):

    ## Adding contents in subfigures for IMU data
    # Adding Pronosupination
    logViewer.ax_armImu[0].plot(log.time,log.pronoSup_imuArm,linewidth=1.5, color=log.color, label=log.label)
    logViewer.ax_armImu[0].legend()

    logViewer.ax_chestImu[0].plot(log.time,log.pronoSup_imuChest,linewidth=1.5, color=log.color, label=log.label)
    logViewer.ax_chestImu[0].legend()

    # Adding Flexion extension
    logViewer.ax_armImu[1].plot(log.time,log.flexExt_imuArm,linewidth=1.5, color=log.color, label=log.label)
    logViewer.ax_armImu[1].legend()

    logViewer.ax_chestImu[1].plot(log.time,log.flexExt_imuChest,linewidth=1.5, color=log.color, label=log.label)
    logViewer.ax_chestImu[1].legend()

def add_body_position_data(log,logViewer):

    ## Adding contents in subfigures for Optitrack position data
    # Adding x position
    logViewer.ax_prothesis_pos[0].plot(log.time,log.optitrackData.prothesis_position[:,0],linewidth = 1.5, color = log.color, label = log.label)
    logViewer.ax_prothesis_pos[0].legend()

    logViewer.ax_shoulder_pos[0].plot(log.time,log.optitrackData.shoulder_position[:,0],linewidth = 1.5, color = log.color, label = log.label)
    logViewer.ax_shoulder_pos[0].legend()

    logViewer.ax_elbow_pos[0].plot(log.time,log.optitrackData.elbow_position[:,0],linewidth = 1.5, color = log.color, label = log.label)
    logViewer.ax_elbow_pos[0].legend()

    logViewer.ax_hip_pos[0].plot(log.time,log.optitrackData.hip_position[:,0],linewidth = 1.5, color = log.color, label = log.label)
    logViewer.ax_hip_pos[0].legend()

    # Adding y position
    logViewer.ax_prothesis_pos[1].plot(log.time,log.optitrackData.prothesis_position[:,1],linewidth = 1.5, color = log.color, label = log.label)
    logViewer.ax_prothesis_pos[1].legend()

    logViewer.ax_shoulder_pos[1].plot(log.time,log.optitrackData.shoulder_position[:,1],linewidth = 1.5, color = log.color, label = log.label)
    logViewer.ax_shoulder_pos[1].legend()

    logViewer.ax_elbow_pos[1].plot(log.time,log.optitrackData.elbow_position[:,1],linewidth = 1.5, color = log.color, label = log.label)
    logViewer.ax_elbow_pos[1].legend()

    logViewer.ax_hip_pos[1].plot(log.time,log.optitrackData.hip_position[:,1],linewidth = 1.5, color = log.color, label = log.label)
    logViewer.ax_hip_pos[1].legend()

    # Adding z position
    logViewer.ax_prothesis_pos[2].plot(log.time,log.optitrackData.prothesis_position[:,2],linewidth = 1.5, color = log.color, label = log.label)
    logViewer.ax_prothesis_pos[2].legend()

    logViewer.ax_shoulder_pos[2].plot(log.time,log.optitrackData.shoulder_position[:,2],linewidth = 1.5, color = log.color, label = log.label)
    logViewer.ax_shoulder_pos[2].legend()

    logViewer.ax_elbow_pos[2].plot(log.time,log.optitrackData.elbow_position[:,2],linewidth = 1.5, color = log.color, label = log.label)
    logViewer.ax_elbow_pos[2].legend()

    logViewer.ax_hip_pos[2].plot(log.time,log.optitrackData.hip_position[:,2],linewidth = 1.5, color = log.color, label = log.label)
    logViewer.ax_hip_pos[2].legend()

def add_body_orientation_data(log,logViewer):

    ## Adding contents in subfigures for Optitrack rotation data
    # Adding roll position
    logViewer.ax_prothesis_rot[0].plot(log.time,log.optitrackData.prothesis_rotation[:,0],linewidth = 1.5, color = log.color, label = log.label)
    logViewer.ax_prothesis_rot[0].legend()

    logViewer.ax_shoulder_rot[0].plot(log.time,log.optitrackData.shoulder_rotation[:,0],linewidth = 1.5, color = log.color, label = log.label)
    logViewer.ax_shoulder_rot[0].legend()

    logViewer.ax_elbow_rot[0].plot(log.time,log.optitrackData.elbow_rotation[:,0],linewidth = 1.5, color = log.color, label = log.label)
    logViewer.ax_elbow_rot[0].legend()

    logViewer.ax_hip_rot[0].plot(log.time,log.optitrackData.hip_rotation[:,0],linewidth = 1.5, color = log.color, label = log.label)
    logViewer.ax_hip_rot[0].legend()

    # Adding pitch rotation
    logViewer.ax_prothesis_rot[1].plot(log.time,log.optitrackData.prothesis_rotation[:,1],linewidth = 1.5, color = log.color, label = log.label)
    logViewer.ax_prothesis_rot[1].legend()

    logViewer.ax_shoulder_rot[1].plot(log.time,log.optitrackData.shoulder_rotation[:,1],linewidth = 1.5, color = log.color, label = log.label)
    logViewer.ax_shoulder_rot[1].legend()

    logViewer.ax_elbow_rot[1].plot(log.time,log.optitrackData.elbow_rotation[:,1],linewidth = 1.5, color = log.color, label = log.label)
    logViewer.ax_elbow_rot[1].legend()

    logViewer.ax_hip_rot[1].plot(log.time,log.optitrackData.hip_rotation[:,1],linewidth = 1.5, color = log.color, label = log.label)
    logViewer.ax_hip_rot[1].legend()

    # Adding yaw rotation
    logViewer.ax_prothesis_rot[2].plot(log.time,log.optitrackData.prothesis_rotation[:,2],linewidth = 1.5, color = log.color, label = log.label)
    logViewer.ax_prothesis_rot[2].legend()

    logViewer.ax_shoulder_rot[2].plot(log.time,log.optitrackData.shoulder_rotation[:,2],linewidth = 1.5, color = log.color, label = log.label)
    logViewer.ax_shoulder_rot[2].legend()

    logViewer.ax_elbow_rot[2].plot(log.time,log.optitrackData.elbow_rotation[:,2],linewidth = 1.5, color = log.color, label = log.label)
    logViewer.ax_elbow_rot[2].legend()

    logViewer.ax_hip_rot[2].plot(log.time,log.optitrackData.hip_rotation[:,2],linewidth = 1.5, color = log.color, label = log.label)
    logViewer.ax_hip_rot[2].legend()

def add_body_compensations_plots(log,logViewer):
    pass

def add_myoButtons_data(log, logViewer):

    # Adding data for button activation
        logViewer.axesbuttonActivation[0,0].plot(log.time,1-log.leftButton,linewidth=1.5, color = log.color, label = log.label)
        logViewer.axesbuttonActivation[0,0].legend()

        logViewer.axesbuttonActivation[0,1].plot(log.time,1-log.rightButton,linewidth=1.5, color = log.color, label = log.label)
        logViewer.axesbuttonActivation[0,1].legend()

        logViewer.axesbuttonActivation[1,0].plot(log.time,1-log.topButton,linewidth=1.5, color = log.color, label = log.label)
        logViewer.axesbuttonActivation[1,0].legend()

        logViewer.axesbuttonActivation[1,1].plot(log.time,1-log.bottomButton,linewidth=1.5, color = log.color, label = log.label)
        logViewer.axesbuttonActivation[1,1].legend()

def add_cccButton_data(log, logViewer):
    logViewer.axeCCCActivation.plot(log.time,log.topButton,linewidth=1.5, color = log.color, label = log.label)
    logViewer.axeCCCActivation.legend()