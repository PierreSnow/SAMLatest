import sys
sys.path.append("SAM/src/Etude_logsBola/utils")

import os.path
import PySimpleGUI as sg
import GUI_functions
from LogStudy import *

logViewer = LogViewer()
logViewer.formatFigures()
logViewer.setTitles()

#====== Defining variables ========
global patient, durations
patient = Patient()
durations = {"global":0, "ccc":0, "myo":0, "none": 0}
duration_num = 0 # variable used to display infos in the stats layout
patient_number = 0 # used for som plots
durationsVisible = False # To make extend durations infos to appear/disappear

# ====== Designing interface ======
sg.theme('SystemDefaultForReal')
font_part = ('SF', 20)
font_title = ('SF', 18)
font_subtitle = ('SF', 16)
font_subsubtitle = ('SF', 14)
font_buttons = ('SF', 15)
font_dispInfos = ("SF", 12)

# Buttons color
browse_button_color = "#BBBBBB"
standard_button_color = "#A0C7E3"
clear_button_color = "#AAAAAA"
compensations_button_color = "#D0C5D3"
ccc_button_color = "#98AEA2"
myo_button_color = "#C4ACAB"
amplitude_button_color = "#E2D68D"
global_button_color = '#F8CFB4'

# ========= Layouts ===========

layoutNONE = [
    # ======== Standard plots part ========
    [sg.Text("Standard data", justification='center', font = font_subtitle)],
    [sg.Button("Body position",enable_events = True, key = "-bodyPosition-", font = font_buttons, border_width=2, button_color = standard_button_color),
        sg.Button("Clear", font = font_buttons, button_color = clear_button_color, enable_events = True, key = "-clearBodyPosition-")],

    [sg.Button("Body orientation",enable_events = True, key = "-bodyOrientation-", font = font_buttons, border_width=2, button_color = standard_button_color),
        sg.Button("Clear", font = font_buttons, button_color = clear_button_color, enable_events = True, key = "-clearBodyOrientation-")],

    [sg.Button("Prothesis angular",enable_events = True, key = "-prothesisData-", font = font_buttons, border_width=2 , button_color = standard_button_color),
        sg.Button("Clear", font = font_buttons, button_color = clear_button_color,  enable_events = True, key = "-clearProthesisData-")],

    [sg.Button("Arm IMU", enable_events=True, key = "-armImu-", font = font_buttons, border_width=2 , button_color = standard_button_color),
        sg.Button("Clear", font = font_buttons, button_color = clear_button_color,  enable_events = True, key = "-clearArmIMU-"),

    sg.VSeperator(),

    sg.Button("Chest IMU", enable_events=True, key = "-chestImu-", font = font_buttons, border_width=2 , button_color = standard_button_color),
        sg.Button("Clear", font = font_buttons, button_color = clear_button_color,  enable_events = True, key = "-clearChestIMU-") ],

    [sg.Button("End effector velocity", enable_events=True, key = "-endEffectorVelocity-", font = font_buttons, border_width=2 , button_color = standard_button_color),
        sg.Button("Clear", font = font_buttons, button_color = clear_button_color,  enable_events = True, key = "-clearEndEffectorVelocity-")],
    [sg.Button("Trajectory effiency", enable_events = True, key = "-trajectoryEfficiency-", button_color = standard_button_color, font = font_buttons),
        sg.Button("Clear", font = font_buttons, button_color = clear_button_color, enable_events = True, key = "-clearTrajectoryEfficiency-")],

    # ======= Compensation plots part=======
    [sg.Text("__________", justification='center')],
    [sg.Text("Compensation plots", justification='center', font = font_subtitle)],

    [sg.Button("Shoulder and elbow", enable_events = True, key = "-shoulderElbowComp-", font = font_buttons, border_width=2, button_color = compensations_button_color),
        sg.Button("Clear", font = font_buttons, button_color = clear_button_color,  enable_events = True, key = "-clearShoulderElbowComp-")],

    [sg.Button("Torso", enable_events = True, key = "-torsoComp-", font = font_buttons, border_width=2, button_color = compensations_button_color),
        sg.Button("Clear", font = font_buttons, button_color = clear_button_color,  enable_events = True, key = "-clearTorsoComp-")],

]

layoutCCC = [
    [sg.Text("_________________", justification='center')],
    [sg.Text("CCC log", justification='center', font = font_subtitle)],
    [sg.Button("CCC activation", enable_events = True, key = "-CCCbutton-", button_color = ccc_button_color, font = font_buttons),
        sg.Button("Clear", font = font_buttons, button_color = clear_button_color, enable_events = True, key = "-clearCCCbutton-")]
]

layoutMYO = [
    [sg.Text("_________________", justification='center')],
    [sg.Text("MYO Log", justification='center', font = font_subtitle)],
    [sg.Button("Buttons activations", enable_events= True, key = "-MYObuttons-", button_color = myo_button_color, font = font_buttons),
        sg.Button("Clear", font = font_buttons, button_color="#AAAAAA", enable_events = True, key = "-clearMYObuttons-")]
]

layoutDurationsExtended = [
    [
        sg.Text("Global", font = font_subtitle)
    ],

    [
        sg.Text("Mean : ", font = font_dispInfos) , sg.Text(duration_num, font = font_dispInfos, key="-duration_global-"), sg.Text("s", font = font_dispInfos),
            sg.VSeparator(),
        sg.Text("Std : ", font = font_dispInfos) , sg.Text(duration_num, font = font_dispInfos, key="-std_global-"), sg.Text("s", font = font_dispInfos)
    ],
    [   sg.Text("Max : ", font = font_dispInfos) , sg.Text(duration_num, font = font_dispInfos, key="-max_global-"), sg.Text("s", font = font_dispInfos),
            sg.VSeparator(),
        sg.Text("Min : ", font = font_dispInfos) , sg.Text(duration_num, font = font_dispInfos, key="-min_global-"), sg.Text("s", font = font_dispInfos)
    ],
    [
        sg.Text("_________")
    ],
    [
        sg.Text("CCC trials", font = font_subtitle)
    ],
    [
        sg.Text("Mean : ", font = font_dispInfos) , sg.Text(duration_num, font = font_dispInfos, key="-duration_ccc-"), sg.Text("s", font = font_dispInfos),
            sg.VSeparator(),
        sg.Text("Std : ", font = font_dispInfos) , sg.Text(duration_num, font = font_dispInfos, key="-std_ccc-"), sg.Text("s", font = font_dispInfos)
    ],
    [
        sg.Text("Max : ", font = font_dispInfos) , sg.Text(duration_num, font = font_dispInfos, key="-max_ccc-"), sg.Text("s", font = font_dispInfos),
            sg.VSeparator(),
        sg.Text("Min : ", font = font_dispInfos) , sg.Text(duration_num, font = font_dispInfos, key="-min_ccc-"), sg.Text("s", font = font_dispInfos),
    ],
    [
        sg.Text("_________")
    ],
    [
        sg.Text("MYO trials", font = font_subtitle)
    ],
    [
        sg.Text("Mean : ", font = font_dispInfos) , sg.Text(duration_num, font = font_dispInfos, key="-duration_myo-"), sg.Text("s", font = font_dispInfos),
            sg.VSeparator(),
        sg.Text("Std : ", font = font_dispInfos) , sg.Text(duration_num, font = font_dispInfos, key="-std_myo-"), sg.Text("s", font = font_dispInfos)
    ],
    [   sg.Text("Max : ", font = font_dispInfos) , sg.Text(duration_num, font = font_dispInfos, key="-max_myo-"), sg.Text("s", font = font_dispInfos),
            sg.VSeparator(),
        sg.Text("Min : ", font = font_dispInfos) , sg.Text(duration_num, font = font_dispInfos, key="-min_myo-"), sg.Text("s", font = font_dispInfos),
    ],
    [
        sg.Text("_________")
    ],
    [
        sg.Text("NONE trials", font = font_subtitle),

    ],
    [
        sg.Text("Mean : ", font = font_dispInfos) , sg.Text(duration_num, font = font_dispInfos, key="-duration_none-"), sg.Text("s", font = font_dispInfos),
            sg.VSeparator(),
        sg.Text("Std : ", font = font_dispInfos) , sg.Text(duration_num, font = font_dispInfos, key="-std_none-"), sg.Text("s", font = font_dispInfos),
    ],
    [   sg.Text("Max : ", font = font_dispInfos) , sg.Text(duration_num, font = font_dispInfos, key="-max_none-"), sg.Text("s", font = font_dispInfos),
            sg.VSeparator(),
        sg.Text("Min : ", font = font_dispInfos) , sg.Text(duration_num, font = font_dispInfos, key="-min_none-"), sg.Text("s", font = font_dispInfos)
    ],
]

layoutDurations = [
    [
        sg.Text("Durations",justification='center', font= font_title)
    ],
    [
        sg.Button("Global durations", enable_events=True, key="-durationsEvolution-", button_color=browse_button_color, font = font_buttons),
        sg.Button("CCC durations", enable_events=True, key="-cccDurationsEvolution-", button_color = ccc_button_color, font = font_buttons),
    ],
    [
        sg.Button("MYO durations", enable_events=True, key="-myoDurationsEvolution-", button_color = myo_button_color, font = font_buttons),
        sg.Button("NONE durations", enable_events=True, key="-noneDurationsEvolution-", button_color = standard_button_color, font = font_buttons)
    ],
    [
        sg.Button("Clear durations", enable_events=True, key="-clearDurations-", button_color = clear_button_color, font=font_buttons, expand_x=True)
    ],
    [
        sg.Text("___", justification='center', font = font_subtitle)
    ],
    [
        sg.Text("Durations statistics ", justification='center', font = font_subtitle),
        sg.Button("Hide/Display", enable_events=True, key="-dispHideDurationsExtended-", font=font_buttons, button_color="#EEEEEE")
    ]
]

layoutAmplitudes = [
    [sg.Text("__________", justification='center')],
    [sg.Text("Amplitudes data", justification='center', font = font_subtitle)],

    [sg.Button("End effector", enable_events = True, key = "-endEffectorAmplitude-", button_color = amplitude_button_color, font = font_buttons),
        sg.Button("Clear", font = font_buttons, button_color = clear_button_color, enable_events = True, key = "-clearEndEffectorAmplitude-"),
    sg.Button("Chest", enable_events = True, key = "-chestAmplitude-", button_color = amplitude_button_color, font = font_buttons),
        sg.Button("Clear", font = font_buttons, button_color = clear_button_color, enable_events = True, key = "-clearChestAmplitude-")],

    [sg.Button("Prothesis (encoder)", enable_events = True, key = "-prothesisAmplitude-", button_color = amplitude_button_color, font = font_buttons),
        sg.Button("Clear", font = font_buttons, button_color = clear_button_color, enable_events = True, key = "-clearProthesisAmplitude-")],

    [sg.Button("Shoulder", enable_events = True, key = "-shoulderAmplitude-", button_color = amplitude_button_color, font = font_buttons),
        sg.Button("Clear", font = font_buttons, button_color = clear_button_color, enable_events = True, key = "-clearShoulderAmplitude-"),
    sg.Button("Elbow", enable_events = True, key = "-elbowAmplitude-", button_color = amplitude_button_color, font = font_buttons),
        sg.Button("Clear", font = font_buttons, button_color = clear_button_color, enable_events = True, key = "-clearElbowAmplitude-")],
]

layoutGlobalInfos = [
    [sg.Text("__________", justification='center')],
    [sg.Text("Global metrics", justification='center', font = font_subtitle)],

    [sg.Button("End effector Velocity", enable_events = True, key = "-endEffectorGlobal-", button_color = global_button_color, font = font_buttons),
        sg.Button("Clear", font = font_buttons, button_color = clear_button_color, enable_events = True, key = "-clearEndEffectorGlobal-")],

    [sg.Button("Chest", enable_events = True, key = "-chestGlobal-", button_color = global_button_color, font = font_buttons),
        sg.Button("Clear", font = font_buttons, button_color = clear_button_color, enable_events = True, key = "-clearChestGlobal-")],

    [sg.Button("Body", enable_events = True, key = "-BodyGlobal-", button_color = global_button_color, font = font_buttons),
        sg.Button("Clear", font = font_buttons, button_color = clear_button_color, enable_events = True, key = "-clearBodyGlobal-")],
]

layoutTargetsNumber = [

    [sg.Text("Target number:", font = font_subsubtitle)],
    [sg.Button('1', enable_events = True, key = "-TARGET1-", font=font_buttons), sg.Button('2', enable_events = True, key = "-TARGET2-", font=font_buttons),
                                                                                  sg.Button('3', enable_events = True, key = "-TARGET3-", font=font_buttons)],
    [sg.Button('4', enable_events = True, key = "-TARGET4-", font=font_buttons), sg.Button('5', enable_events = True, key = "-TARGET5-", font=font_buttons),
                                                                                  sg.Button('6', enable_events = True, key = "-TARGET6-", font=font_buttons)],
    [sg.Button('7', enable_events = True, key = "-TARGET7-", font=font_buttons), sg.Button('8', enable_events = True, key = "-TARGET8-", font=font_buttons),
                                                                                  sg.Button('9', enable_events = True, key = "-TARGET9-", font=font_buttons)],
]

layoutTargetsPlots = [

    [sg.Button("End effector", enable_events = True, key = "-endEffectorPerTarget-", button_color = global_button_color, font = font_buttons),
        sg.Button("Clear", font = font_buttons, button_color = clear_button_color, enable_events = True, key = "-clearEndEffectorPerTarget-")],

    [sg.Button("Dof Use", enable_events = True, key = "-doFPerTarget-", button_color = global_button_color, font = font_buttons),
        sg.Button("Clear", font = font_buttons, button_color = clear_button_color, enable_events = True, key = "-cleardoFPerTarget-")],

    [sg.Button("Chest", enable_events = True, key = "-chestPerTarget-", button_color = global_button_color, font = font_buttons),
        sg.Button("Clear", font = font_buttons, button_color = clear_button_color, enable_events = True, key = "-clearChestPerTarget-")],

    [sg.Button("Elbow and shoulder", enable_events = True, key = "-bodyPerTarget-", button_color = global_button_color, font = font_buttons)],
        [sg.Button("Clear", font = font_buttons, button_color = clear_button_color, enable_events = True, key = "-clearBodyPerTarget-")],

]

layoutDataPerTargets = [

    [sg.Text("__________", justification='center')],
    [sg.Text("Data per target", justification='center', font = font_subtitle)],

    [sg.Column(layoutTargetsNumber), sg.Column(layoutTargetsPlots, visible = False, key = "-targetsPlots-")]

]

# =========== Columns ============
logs_list_column = [
    [
        sg.Text("Patient file :", font = font_part)],
        [sg.In(size = (17,1), enable_events = True, key = "-PATIENT-", font=font_dispInfos),
        sg.FolderBrowse(initial_folder = "/home/boladji/Bureau/Campagne", button_color = browse_button_color, font=font_buttons)
    ],
    [
        sg.Text("Logs files", justification='center', font= font_title)
    ],
    [
        sg.Listbox(
            values=[], enable_events=True, size=(20,30),visible=False, key="-LOG LIST-", font=font_dispInfos
        )
    ]
]

plot_selector_patient_column = [
    [sg.Text("Patient", justification = "center", font = font_part),
        sg.Text(patient_number,justification='center', font= font_part, key="-patientNum-"),
        sg.Text("global data", justification='center', font= font_part)],
    [sg.Text("___________________", justification='center', font= font_part)],

    [sg.Column(layoutDurations, visible = True)],
    [sg.Column(layoutGlobalInfos, visible = True)],
    [sg.Column(layoutAmplitudes, visible = True)],
    [sg.Column(layoutDurationsExtended, visible = durationsVisible, key="-layoutDurationsExtended-")],
    [sg.Column(layoutDataPerTargets, visible = True)]
]

plot_selector_log_column = [

    [sg.Text("Chosen log plots", justification='center', font= font_part)],
    [sg.Column(layoutNONE, visible=True, key = "-layoutNONE-")],

    [sg.Column(layoutCCC, visible=False, key = "-layoutCCC-"), sg.Column(layoutMYO, visible=False, key = "-layoutMYO-")],
    [sg.Button("Close all", border_width=10, enable_events=True, font = font_buttons, key="-CLOSING ALL-")],
]

# ====== Final Layout ======
layout = [
    [
        sg.Column(logs_list_column),
        sg.VSeperator(),
        sg.Column(plot_selector_patient_column, visible = False, key = "-PATIENT_GLOBAL_DATA-", scrollable=True, size=(800,1200), vertical_scroll_only=True),
        sg.VSeperator(),
        sg.Column(plot_selector_log_column, visible=False, key='-PLOT SELECTOR-'),
    ]
]


# ====== Creating window =======
window = sg.Window(
    "Log study",
    layout,
    location=(0, 0),
    finalize=True,
    element_justification="center",
    resizable=True
)

# ======== EVENTS LOOP =========
while True:

    event, values = window.read()
    if event == "Exit" or event == sg.WIN_CLOSED:
        break

    if event == "-PATIENT-": # A patient folder was chosen
        folder = values["-PATIENT-"]
        try:
            log_list = os.listdir(folder)

            # Sort the list by experiment first, then logtype and finally trial number
            log_list = sorted(log_list, key=lambda x: (int(x.split('_')[1][3]), x.split('_')[0], int(x.split('_')[2][0])))
        except:
            log_list = []

        logsNames = [log for log in log_list if os.path.isfile(os.path.join(folder,log))]
        patient = Patient(folder)
        patient.computationsRoutine()


        durations = GUI_functions.update_durations_values(patient,durations)

        ## Updating appearance of the layouts
        # For log list
        window["-LOG LIST-"].update(visible = True)
        window["-LOG LIST-"].update(logsNames)

        # For patient global data columns
        window["-PATIENT_GLOBAL_DATA-"].update(visible = True)

        ## Updating values displayed in layouts
        window["-patientNum-"].update(patient.number)

        # Global values
        window["-duration_global-"].update(round(np.mean(durations["global"]),2))
        window["-max_global-"].update(np.max(durations["global"]))
        window["-min_global-"].update(np.min(durations["global"]))
        window["-std_global-"].update(round(np.std(durations["global"]),2))

        # CCC Values
        if len(durations["ccc"]) > 0:
            window["-duration_ccc-"].update(round(np.mean(durations["ccc"]),2))
            window["-max_ccc-"].update(np.max(durations["ccc"]))
            window["-min_ccc-"].update(np.min(durations["ccc"]))
            window["-std_ccc-"].update(round(np.std(durations["ccc"]),2))

        # Myo values
        if len(durations["myo"]) > 0:
            window["-duration_myo-"].update(round(np.mean(durations["myo"]),2))
            window["-max_myo-"].update(np.max(durations["myo"]))
            window["-min_myo-"].update(np.min(durations["myo"]))
            window["-std_myo-"].update(round(np.std(durations["myo"]),2))

        # None values
        if len(durations["none"]) > 0:
            window["-duration_none-"].update(round(np.mean(durations["none"]),2))
            window["-max_none-"].update(np.max(durations["none"]))
            window["-min_none-"].update(np.min(durations["none"]))
            window["-std_none-"].update(round(np.std(durations["none"]),2))


    elif event == "-LOG LIST-": # A log was selected from the list
        try:
            window['-PLOT SELECTOR-'].update(visible = True)

            # By default, everything has to be hidden
            window["-layoutCCC-"].update(visible = False)
            window["-layoutMYO-"].update(visible = False)

            # We extract log name from the list
            logName = values["-LOG LIST-"][0]

            # Creating the log object with name and location
            global currentLog
            currentLog = Log(folder +"/",logName)

            # Make only the relevant information to appear
            window["-layout" + currentLog.type + "-"].update(visible=True)

        except:
            pass

    elif event == "-TARGET1-" : targetNum = 1 ; window["-targetsPlots-"].update(visible = True)
    elif event == "-TARGET2-" : targetNum = 2 ; window["-targetsPlots-"].update(visible = True)
    elif event == "-TARGET3-" : targetNum = 3 ; window["-targetsPlots-"].update(visible = True)
    elif event == "-TARGET4-" : targetNum = 4 ; window["-targetsPlots-"].update(visible = True)
    elif event == "-TARGET5-" : targetNum = 5 ; window["-targetsPlots-"].update(visible = True)
    elif event == "-TARGET6-" : targetNum = 6 ; window["-targetsPlots-"].update(visible = True)
    elif event == "-TARGET7-" : targetNum = 7 ; window["-targetsPlots-"].update(visible = True)
    elif event == "-TARGET8-" : targetNum = 8 ; window["-targetsPlots-"].update(visible = True)
    elif event == "-TARGET9-" : targetNum = 9 ; window["-targetsPlots-"].update(visible = True)

    elif event == "-dispHideDurationsExtended-":
        durationsVisible = not durationsVisible
        window["-layoutDurationsExtended-"].update(visible = durationsVisible )
    # ====== EVENTS TO ADD DATA =======

    elif event == "-bodyPosition-":
        GUI_functions.add_body_position_data(currentLog,logViewer)
        logViewer.optitrackPositionDataFigure.show()

    elif event == "-bodyOrientation-":
        GUI_functions.add_body_orientation_data(currentLog,logViewer)
        logViewer.optitrackRotationDataFigure.show()

    elif event == "-prothesisData-":
        GUI_functions.add_prothesis_encoder_data(currentLog,logViewer)
        logViewer.angularDataFigure.show()

    elif event == "-MYObuttons-":
        GUI_functions.add_myoButtons_data(currentLog,logViewer)
        logViewer.buttonActivationFigure.show()

    elif event == "-CCCbutton-":
        GUI_functions.add_cccButton_data(currentLog,logViewer)
        logViewer.cccActivationFigure.show()

    elif event == "-armImu-":
        GUI_functions.add_arm_IMU_data(currentLog,logViewer)
        logViewer.armImuDataFigure.show()

    elif event == "-chestImu-":
        GUI_functions.add_chest_IMU_data(currentLog,logViewer)
        logViewer.chestImuDataFigure.show()

    elif event == "-shoulderElbowComp-":
        GUI_functions.add_shoulder_and_elbow_compensations(currentLog,logViewer)
        logViewer.shoulderElbowCompFigure.show()

    elif event == "-torsoComp-":
        GUI_functions.add_torso_compensations(currentLog,logViewer)
        logViewer.torsoCompFigure.show()

    elif event == "-durationsEvolution-":
        GUI_functions.show_durations_data(patient.number,durations,["ccc","none","myo"],logViewer)
        logViewer.durationsFigure.show()

    elif event == "-cccDurationsEvolution-":
        GUI_functions.show_durations_data(patient.number,durations,["ccc"],logViewer)
        logViewer.durationsFigure.show()

    elif event == "-myoDurationsEvolution-":
        GUI_functions.show_durations_data(patient.number,durations,["myo"],logViewer)
        logViewer.durationsFigure.show()

    elif event == "-noneDurationsEvolution-":
        GUI_functions.show_durations_data(patient.number,durations,["none"],logViewer)
        logViewer.durationsFigure.show()

    elif event == "-prothesisAmplitude-":
        GUI_functions.add_amplitude_prothesis(patient,logViewer)
        logViewer.amplitudeProthesisFigure.show()

    elif event == "-endEffectorAmplitude-":
        GUI_functions.add_amplitude_endEffector(patient,logViewer)
        logViewer.amplitudeEndEffectorFigure.show()

    elif event == "-chestAmplitude-":
        GUI_functions.add_amplitude_chest(patient,logViewer)
        logViewer.amplitudeChestFigure.show()

    elif event == "-shoulderAmplitude-":
        GUI_functions.add_amplitude_shoulder(patient,logViewer)
        logViewer.amplitudeShoulderFigure.show()

    elif event == "-elbowAmplitude-":
        GUI_functions.add_amplitude_elbow(patient,logViewer)
        logViewer.amplitudeElbowFigure.show()

    elif event == "-endEffectorVelocity-":
        GUI_functions.add_endEffector_velocity(currentLog,logViewer)
        logViewer.endEffectorVelocityFigure.show()

    elif event == "-BodyGlobal-":
        GUI_functions.add_globalOverTrials_body(patient, logViewer)
        logViewer.globalOverTrialsBodyPositionFigure.show()

    elif event == "-chestGlobal-":
        GUI_functions.add_globalOverTrials_chestOrientation(patient,logViewer)
        logViewer.globalOverTrialsChestOrientationFigure.show()

    elif event == "-endEffectorGlobal-":
        GUI_functions.add_globalOverTrials_endEffector_velocity(patient,logViewer)
        logViewer.globalOverTrialsEndEffectorVelocityFigure.show()

    elif event == "-trajectoryEfficiency-":
        GUI_functions.add_endEffector_efficiency(currentLog,logViewer)
        logViewer.endEffectorTrajectoryFigure.show()

    elif event == "-endEffectorPerTarget-":
        GUI_functions.add_globalOverTargets_endEffector(targetNum, patient, logViewer)
        logViewer.globalOverTargetsEndEffectorFigure.show()

    elif event == "-chestPerTarget-":
        GUI_functions.add_globalOverTargets_chest(targetNum, patient, logViewer)
        logViewer.globalOverTargetsChestOrientationFigure.show()

    elif event == "-bodyPerTarget-":
        GUI_functions.add_globalOverTargets_body(targetNum, patient, logViewer)
        logViewer.globalOverTargetsBodyPositionFigure.show()

    elif event == "-doFPerTarget-":
        GUI_functions.dispProthesisUse(targetNum, patient)

# ====== EVENTS TO REMOVE DATA =======

    elif event == "-clearBodyPosition-":
        GUI_functions.clear_body_position_data(logViewer)
        logViewer.optitrackPositionDataFigure.show()

    elif event == "-clearBodyOrientation-":
        GUI_functions.clear_body_orientation_data(logViewer)
        logViewer.optitrackRotationDataFigure.show()

    elif event == "-clearProthesisData-":
        GUI_functions.clear_prothesis_encoder_data(logViewer)
        logViewer.angularDataFigure.show()

    elif event == "-clearMYObuttons-":
        GUI_functions.clear_myoButtons_data(logViewer)
        logViewer.buttonActivationFigure.show()

    elif event == "-clearCCCbutton-":
        GUI_functions.clear_cccButton_data(logViewer)
        logViewer.cccActivationFigure.show()

    elif event == "-clearArmIMU-":
        GUI_functions.clear_arm_IMU_data(logViewer)
        logViewer.armImuDataFigure.show()

    elif event == "-clearChestIMU-":
        GUI_functions.clear_chest_IMU_data(logViewer)
        logViewer.chestImuDataFigure.show()

    elif event == "-clearShoulderElbowComp-":
        GUI_functions.clear_shoulder_elbow_compensation(logViewer)
        logViewer.shoulderElbowCompFigure.show()

    elif event == "-clearTorsoComp-":
        GUI_functions.clear_torso_compensations(logViewer)
        logViewer.torsoCompFigure.show()

    elif event == "-clearDurations-":
        GUI_functions.clear_durations(logViewer)
        logViewer.durationsFigure.show()

    elif event == "-clearProthesisAmplitude-":
        GUI_functions.clear_amplitude_prothesis(patient,logViewer)
        logViewer.amplitudeProthesisFigure.show()

    elif event == "-clearEndEffectorAmplitude-":
        GUI_functions.clear_amplitude_endEffector(patient,logViewer)
        logViewer.amplitudeEndEffectorFigure.show()

    elif event == "-clearChestAmplitude-":
        GUI_functions.clear_amplitude_chest(patient,logViewer)
        logViewer.amplitudeChestFigure.show()

    elif event == "-clearShoulderAmplitude-":
        GUI_functions.clear_amplitude_shoulder(patient,logViewer)
        logViewer.amplitudeShoulderFigure.show()

    elif event == "-clearElbowAmplitude-":
        GUI_functions.clear_amplitude_elbow(patient,logViewer)
        logViewer.amplitudeElbowFigure.show()

    elif event == "-clearEndEffectorVelocity-":
        GUI_functions.clear_endEffector_velocity(logViewer)
        logViewer.endEffectorVelocityFigure.show()

    elif event == "-clearBodyGlobal-":
        GUI_functions.clear_globalOverTrials_body(logViewer)
        logViewer.globalOverTrialsBodyPositionFigure.show()

    elif event == "-clearChestGlobal-":
        GUI_functions.clear_globalOverTrials_chestOrientation(logViewer)
        logViewer.globalOverTrialsChestOrientationFigure.show()

    elif event == "-clearEndEffectorGlobal-":
        GUI_functions.clear_globalOverTrials_endEffector_velocity(logViewer)
        logViewer.globalOverTrialsEndEffectorVelocityFigure.show()

    elif event == "-clearTrajectoryEfficiency-":
        GUI_functions.clear_endEffector_efficiency(logViewer)
        logViewer.endEffectorTrajectoryFigure.show()

    elif event == "-clearendEffectorPerTarget-":
        GUI_functions.clear_globalOverTargets_endEffector(logViewer)
        logViewer.globalOverTargetsEndEffectorFigure.show()

    elif event == "-clearchestPerTarget-":
        GUI_functions.clear_globalOverTargets_chest(logViewer)
        logViewer.globalOverTargetsChestOrientationFigure.show()

    elif event == "-clearBodyPerTarget-":
        GUI_functions.clear_globalOverTargets_body(logViewer)
        logViewer.globalOverTargetsBodyPositionFigure.show()


window.close()