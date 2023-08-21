import PySimpleGUI as sg
import numpy as np
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
import PySimpleGUI as sg
import matplotlib.figure
import os.path

fig = matplotlib.figure.Figure(figsize=(5, 4), dpi=100)
t = np.arange(0, 3, .01)
fig.add_subplot(111).plot(t, 2 * np.sin(2 * np.pi * t))

matplotlib.use("TkAgg")

logs_list_column = [
    [
        sg.Text("Patient file"),
        sg.In(size = (25,1), enable_events = True, key = "-PATIENT-"),
        sg.FolderBrowse(initial_folder = "/home/boladji/Bureau/")
    ],
    [
        sg.Listbox(
            values=[], enable_events=True, size=(40,20),visible=False, key="-LOG LIST-"
        )
    ],
]

# Temporary
fig = matplotlib.figure.Figure(figsize=(5, 4), dpi=100)
t = np.arange(0, 3, .01)
fig.add_subplot(111).plot(t, 2 * np.sin(2 * np.pi * t))
matplotlib.use("TkAgg")

plot_viewer_column = [

    [sg.Text("Plot test")],
    [sg.Canvas(key="-CANVAS-")],
    [sg.Button("Ok")],
    ]

#==== Final Layout ======
layout_main = [
    [
        sg.Column(logs_list_column),
        sg.VSeperator(),
        sg.Column(plot_viewer_column, visible=False, key='-PLOT VIEWER-'),
    ]
]

layoutNONE = [
    [
        sg.Button("Body position data",enable_events = True, key = "-bodyPosition-"),
        sg.Button("Body orientation data",enable_events = True, key = "-bodyOrientation"),
        sg.Button("Prothesis angular data",enable_events = True, key = "-prothesisData" ),
        sg.Button("Compensations", enable_events = True, key = "-compensations-")
    ]
]

layoutCCC = [
    [
        sg.Text("CCC log"),
        sg.Button("Show IMU")
    ]
]

layoutMYO = [
    [
        sg.Text("MYO Log"),
        sg.Button("Button activation")
    ]
]

layoutPlots = [
   [sg.Column(layoutNONE, visible=True, key = "-layoutNONE-"), sg.Column(layoutCCC, visible=False, key = "-layoutCCC-"), sg.Column(layoutMYO, visible=False, key = "-layoutMYO-")]
]

layout = [
    [sg.Column(layout_main, key='-MAIN-')],
    [sg.Column(layoutPlots, key = "-layoutPlots-", visible=False)],

]


def draw_figure(canvas, figure):
    figure_canvas_agg = FigureCanvasTkAgg(figure, canvas)
    figure_canvas_agg.draw()
    figure_canvas_agg.get_tk_widget().pack(side="top", fill="both", expand=1)
    return figure_canvas_agg

window = sg.Window(
    "Log study",
    layout,
    location=(0, 0),
    finalize=True,
    element_justification="center",
    font="Helvetica 18",
)

draw_figure(window["-CANVAS-"].TKCanvas, fig)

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
        window["-LOG LIST-"].update(visible = True)
        window["-LOG LIST-"].update(logsNames)

    elif event == "-LOG LIST-": # A log was selected from the list
        try:
            window["-layoutPlots-"].update(visible = True)

            # By default, everything has to be hidden
            window["-layoutCCC-"].update(visible = False)
            window["-layoutMYO-"].update(visible = False)

            # We extract logtype from its name
            logName = values["-LOG LIST-"][0]
            logCharacteristics = logName.split('_')
            logType = logCharacteristics[0]

            # Make only the relevant information to appear
            window["-layout" + logType + "-"].update(visible=True)

        except:
            pass

    elif event == "-bodyPosition-":
        window["-PLOT VIEWER-"].update(visible = True)
        print("Body position")
        draw_figure(window["-CANVAS-"].TKCanvas, fig)

    elif event == "-bodyOrientation-":
        window["-PLOT VIEWER-"].update(visible = True)
        print("Body orienation")

    elif event == "-bodyPosition-":
        window["-PLOT VIEWER-"].update(visible = True)
        print("OK")

    elif event == "-bodyOrientation":
        window["-PLOT VIEWER-"].update(visible = True)
        print("OK")

    elif event == "-prothesisData":
        window["-PLOT VIEWER-"].update(visible = True)
        print("OK")

    elif event == "-compensations-":
        window["-PLOT VIEWER-"].update(visible = True)
        print("OK")


window.close()