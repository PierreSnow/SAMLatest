from logClass import *

def add_prothesis_position_data(log,logViewer):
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

