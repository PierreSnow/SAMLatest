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
        sg.FolderBrowse()
    ],
    [
        sg.Text("Logs to study"),
        sg.In(size = (25,1),enable_events = True, key = "-LOG-"),
        sg.FolderBrowse(),
    ],
    [
        sg.Listbox(
            values=[], enable_events=True, size=(40,20),key="-LOG LIST-"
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
layout = [
    [
        sg.Column(logs_list_column),
        sg.VSeperator(),
        sg.Column(plot_viewer_column),
    ]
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
    if event == "-PATIENT-":
        folder = values["-PATIENT-"]
        try:
            log_list = os.listdir(folder)
        except:
            log_list = []

        logsNames = [log for log in log_list if os.path.isfile(os.path.join(folder,log))]
        window["-LOG LIST-"].update(logsNames)
window.close()