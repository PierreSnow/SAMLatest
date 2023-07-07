import numpy as np
import matplotlib
matplotlib.use('TkAgg')
import matplotlib.pyplot as plt

logCCC = np.loadtxt("/home/boladji/code/SAM/src/Etude_logsBola/Logs_manipCCC/CCC_logs_2.txt",dtype=float, delimiter=None)
logMYO = np.loadtxt("/home/boladji/code/SAM/src/Etude_logsBola/Logs_manipCCC/MYO_logs_2.txt",dtype=float, delimiter=None)

def showCCClogs(logCCC):

    #===================== Features extraction =====================
    time = logCCC[:,0]
    pronoSup_position,flexExt_position = logCCC[:,1],logCCC[:,2]
    pronoSup_velocity, flexExt_velocity = logCCC[:,3], logCCC[:,4]

    #================= Plotting data =================

    angularDataFigure = plt.figure()
    angularDataFigure.canvas.manager.set_window_title('Angular positions and velocities')

    # Defining sub-figures for each axis
    subFigures = angularDataFigure.subfigures(1,2)
    subFigures[0].suptitle('Prono-supination axis')
    subFigures[1].suptitle('Flexion-Extension axis')

    ## Set common characteristics for all subfigures
    # Background color
    subFigures[0].set_facecolor('#CCCCCC')
    subFigures[1].set_facecolor('#CCCCCC')

    # Label for x-axis
    subFigures[0].supxlabel('Time (ms)')
    subFigures[1].supxlabel('Time (ms)')

    ## Defining contents for subfigures for prono-supination and flexion-extension axis
    ax_pronosup = subFigures[0].subplots(2,1,sharex = 'all')
    ax_flexExt = subFigures[1].subplots(2,1,sharex = 'all')

    # Adding positions
    ax_pronosup[0].plot(time,pronoSup_position,linewidth=1.5, color='b')
    ax_pronosup[0].set(ylabel = 'Position (rad)')
    ax_pronosup[0].grid()

    ax_flexExt[0].plot(time,flexExt_position,linewidth=1.5, color='g')
    ax_flexExt[0].set(ylabel = 'Position (rad)')
    ax_flexExt[0].grid()

    # Adding velocities
    ax_pronosup[1].plot(time,pronoSup_velocity,linewidth=1.5, color='b')
    ax_pronosup[1].set(ylabel = 'Velocity (rad/s)')
    ax_pronosup[1].grid()

    ax_flexExt[1].plot(time,flexExt_velocity,linewidth=1.5, color='g')
    ax_flexExt[1].set(ylabel = 'Velocity (rad/s)')
    ax_flexExt[1].grid()

    plt.show()

showCCClogs(logCCC)