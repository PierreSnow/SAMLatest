import sys
sys.path.append("SAM/src/Etude_logsBola/utils")

import os.path
import PySimpleGUI as sg
import GUI_functions
from LogStudy import *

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


# ====== Layouts ======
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
    ]
]

layoutAmplitudes = [

    [sg.Text("__________", justification='center')],
    [sg.Text("Amplitudes data", justification='center', font = font_subtitle)],
    [sg.Button("End effector", enable_events = True, key = "-endEffectorAmplitude-", button_color = amplitude_button_color, font = font_buttons)],
    [sg.Button("Chest", enable_events = True, key = "-chestAmplitude-", button_color = amplitude_button_color, font = font_buttons)],
    [sg.Button("Prothesis (encoder)", enable_events = True, key = "-prothesisAmplitude-", button_color = amplitude_button_color, font = font_buttons)],
    [sg.Button("Shoulder", enable_events = True, key = "-shoulderAmplitude-", button_color = amplitude_button_color, font = font_buttons)],
    [sg.Button("Elbow", enable_events = True, key = "-elbowAmplitude-", button_color = amplitude_button_color, font = font_buttons)]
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

    [sg.Button("End effector", enable_events = True, key = "-endEffectorPerTarget-", button_color = global_button_color, font = font_buttons)],

    [sg.Button("Dof Use", enable_events = True, key = "-doFPerTarget-", button_color = global_button_color, font = font_buttons)],

    [sg.Button("Chest", enable_events = True, key = "-chestPerTarget-", button_color = global_button_color, font = font_buttons)],

    [sg.Button("Elbow and shoulder", enable_events = True, key = "-bodyPerTarget-", button_color = global_button_color, font = font_buttons)]

]

layoutDataPerTargets = [

    [sg.Text("__________", justification='center')],
    [sg.Text("Data per target", justification='center', font = font_subtitle)],

    [sg.Column(layoutTargetsNumber), sg.Column(layoutTargetsPlots, visible = False, key = "-targetsPlots-")]

]
main_column = [
    [sg.Text("Overall experiments results", justification = "center", font = font_part),
        sg.Text("global data", justification='center', font= font_part)],
    [sg.Text("___________________", justification='center', font= font_part)],

    [sg.Column(layoutDurations, visible = True)],
    [sg.Column(layoutAmplitudes, visible = True)],
    [sg.Column(layoutDataPerTargets, visible = True)]
]

# ====== Final Layout ======
layout = [
    [sg.Column(main_column, scrollable=True, size=(1000,1200), vertical_scroll_only=True)]
]

# ====== Creating window =======
window = sg.Window(
    "Log study over all patients",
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