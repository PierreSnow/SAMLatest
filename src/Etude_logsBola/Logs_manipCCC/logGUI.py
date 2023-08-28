import PySimpleGUI as sg
import numpy as np
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
import matplotlib.pyplot as plt
import PySimpleGUI as sg
import matplotlib.figure
import os.path
import GUI_functions
import base64
from logClass import *

logViewer = LogViewer()
logViewer.formatFigures()
logViewer.setTitles()

#====== Defining variables ========
global patient, durations
patient = Patient()
durations = {"global":0, "ccc":0, "myo":0, "none": 0}
duration_num = 0 # variable used for plotting data in the stats layout

# ====== Designing interface ======
sg.theme('SystemDefaultForReal')

img_eraser_location = "/home/boladji/Bureau/eraser.png"
eraser_contents = open(img_eraser_location, 'rb').read()
eraserIMG = base64.b64encode(eraser_contents)

# ========= Layouts ===========

layoutNONE = [
    [sg.Text("Standard data", justification='center', font = ('SF', 16))],
    [sg.Button("Body position",enable_events = True, key = "-bodyPosition-", font = ('SF', 15), border_width=2, button_color="#A0C7E3"),
        sg.Button("Clear", font = ('SF', 15), button_color="#AAAAAA", enable_events = True, key = "-clearBodyPosition-")],
    [sg.Button("Body orientation",enable_events = True, key = "-bodyOrientation-", font = ('SF', 15), border_width=2, button_color="#A0C7E3"),
        sg.Button("Clear", font = ('SF', 15), button_color="#AAAAAA", enable_events = True, key = "-clearBodyOrientation-")],
    [sg.Button("Prothesis angular",enable_events = True, key = "-prothesisData-", font = ('SF', 15), border_width=2 , button_color="#A0C7E3"),
        sg.Button("Clear", font = ('SF', 15), button_color="#AAAAAA",  enable_events = True, key = "-clearProthesisData-")],
    [sg.Button("IMUs", enable_events=True, key = "-imus-", font = ('SF', 15), border_width=2 , button_color="#A0C7E3"),
        sg.Button("Clear", font = ('SF', 15), button_color="#AAAAAA",  enable_events = True, key = "-clearIMU-")],
    [sg.Text("__________", justification='center')],
    [sg.Text("Compensation plots", justification='center', font = ('SF', 16))],
    [sg.Button("Shoulder and elbow", enable_events = True, key = "-shoulderElbowComp-", font = ('SF', 15), border_width=2, button_color="#D0C5D3"),
        sg.Button("Clear", font = ('SF', 15), button_color="#AAAAAA",  enable_events = True, key = "-clearShoulderElbowComp-")],
    [sg.Button("Torso", enable_events = True, key = "-torsoComp-", font = ('SF', 15), border_width=2, button_color="#D0C5D3"),
        sg.Button("Clear", font = ('SF', 15), button_color="#AAAAAA",  enable_events = True, key = "-clearTorsoComp-")],
    [sg.Text("_________________", justification='center')]
]

layoutCCC = [

    [sg.Text("CCC log", justification='center', font= ('SF', 16))],
    [sg.Button("CCC activation", enable_events = True, key = "-CCCbutton-", button_color="#C4ACAB"),
        sg.Button("Clear", font = ('SF', 15), button_color="#AAAAAA", enable_events = True, key = "-clearCCCbutton-")]
]

layoutMYO = [

    [sg.Text("MYO Log", justification='center', font= ('SF', 16))],
    [sg.Button("Buttons activations", enable_events= True, key = "-MYObuttons-", button_color="#98AEA2"), sg.Button("Clear", font = ('SF', 15), button_color="#AAAAAA", enable_events = True, key = "-clearMYObuttons-")]
]

layoutStats = [
    [
        sg.Text("Patient Statistics",justification='center', font= ('SF', 16))
    ],
    [
        sg.Text("_________", font=("SF", 14)),
    ],

    [
        sg.Text("Durations", font=("SF", 14)),
    ],
    [
        sg.Text("Mean of all durations : ", font=("SF", 12)) , sg.Text(duration_num, font=("SF", 12), key="-duration_global-"), sg.Text("s", font=("SF", 12))
    ],
    [
        sg.Text("Duration mean CCC : ", font=("SF", 12)) , sg.Text(duration_num, font=("SF", 12), key="-duration_ccc-"), sg.Text("s", font=("SF", 12))
    ],
    [
        sg.Text("Duration mean MYO : ", font=("SF", 12)) , sg.Text(duration_num, font=("SF", 12), key="-duration_myo-"), sg.Text("s", font=("SF", 12))
    ],
    [
        sg.Text("Duration mean NONE : ", font=("SF", 12)) , sg.Text(duration_num, font=("SF", 12), key="-duration_none-"), sg.Text("s", font=("SF", 12))
    ],
]

logs_list_column = [
    [
        sg.Text("Patient file :")],
        [sg.In(size = (17,1), enable_events = True, key = "-PATIENT-", font=("SF 14")),
        sg.FolderBrowse(initial_folder = "/home/boladji/Bureau/patient_1", button_color="#BBBBBB")
    ],
    [
        sg.Listbox(
            values=[], enable_events=True, size=(20,15),visible=False, key="-LOG LIST-", font=("Arial 13")
        )
    ],
    [
        sg.Column(layoutStats, visible=False, key="-layoutSTATS-")
    ]
]


plot_selector_column = [

    [sg.Text("Plots availables", justification='center', font= ('SF', 20))],
    [sg.Column(layoutNONE, visible=True, key = "-layoutNONE-")],
    [sg.Column(layoutCCC, visible=False, key = "-layoutCCC-"), sg.Column(layoutMYO, visible=False, key = "-layoutMYO-")],

    [sg.Button("Close all", border_width=10, enable_events=True, key="-CLOSING ALL-")],
    ]

# ====== Layouts ======
layout = [
    [
        sg.Column(logs_list_column),
        sg.VSeperator(),
        sg.Column(plot_selector_column, visible=False, key='-PLOT SELECTOR-'),
    ]
]


# ====== Creating window =======
window = sg.Window(
    "Log study",
    layout,
    location=(0, 0),
    finalize=True,
    element_justification="center",
    font="Arial 18",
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
        except:
            log_list = []

        logsNames = [log for log in log_list if os.path.isfile(os.path.join(folder,log))]
        patient = Patient(logsNames,folder)
        durations = GUI_functions.update_durations_values(patient,durations)

        ## Updating values of the layouts
        # For log list
        window["-LOG LIST-"].update(visible = True)
        window["-LOG LIST-"].update(logsNames)

        # For patient stats
        window["-layoutSTATS-"].update(visible = True)
        window["-duration_global-"].update(durations["global"])
        window["-duration_ccc-"].update(durations["ccc"])
        window["-duration_myo-"].update(durations["myo"])
        window["-duration_none-"].update(durations["none"])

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

    elif event == "-imus-":
        GUI_functions.add_IMUs_data(currentLog,logViewer)
        logViewer.imuDataFigure.show()

    elif event == "-shoulderElbowComp-":
        GUI_functions.add_shoulder_and_elbow_compensations(currentLog,logViewer)
        logViewer.shoulderElbowCompFigure.show()

    elif event == "-torsoComp-":
        GUI_functions.add_torso_compensations(currentLog,logViewer)
        logViewer.torsoCompFigure.show()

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

    elif event == "-clearIMU-":
        GUI_functions.clear_IMUs_data(logViewer)
        logViewer.imuDataFigure.show()

    elif event == "-clearShoulderElbowComp-":
        GUI_functions.clear_shoulder_elbow_compensation(logViewer)
        logViewer.shoulderElbowCompFigure.show()

    elif event == "-clearTorsoComp-":
        GUI_functions.clear_torso_compensations(logViewer)
        logViewer.torsoCompFigure.show()


window.close()