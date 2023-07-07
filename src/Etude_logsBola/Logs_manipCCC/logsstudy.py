import numpy as np
import matplotlib
matplotlib.use('TkAgg')
import matplotlib.pyplot as plt

logCCC = np.loadtxt("/home/boladji/code/SAM/src/Etude_logsBola/Logs_manipCCC/CCC_logs_2.txt",dtype=float, delimiter=None)

# Extraction of features
time = logCCC[:,0]

pronoSup_position,flexExt_position = logCCC[:,1],logCCC[:,2]
pronoSup_velocity, flexExt_velocity = logCCC[:,3], logCCC[:,4]

figure, axes = plt.subplots(2,2,sharex='all',facecolor = '#CCCCCC')
figure.canvas.manager.set_window_title('Angular positions and velocities')
axes[0,0].plot(time,pronoSup_position,linewidth=1.5, color='b')
axes[0,0].set(xlabel = 'Time (ms)', ylabel = 'Prono-Supination (rad)', title = 'Prono-supination of the wrist')
axes[0,0].grid()

axes[1,0].plot(time,pronoSup_velocity,linewidth=1.5, color='b')
axes[1,0].set(xlabel = 'Time (ms)', ylabel = 'Prono-Supination velocity (rad/s)', title = 'Prono-supination velocity of the wrist')
axes[1,0].grid()

axes[0,1].plot(time,flexExt_position,linewidth=1.5, color='g')
axes[0,1].set(xlabel = 'Time (ms)', ylabel = 'Flex-Extension (rad)', title = 'Flexion-Extension of the wrist')
axes[0,1].grid()

axes[1,1].plot(time,flexExt_velocity,linewidth=1.5, color='g')
axes[1,1].set(xlabel = 'Time (ms)', ylabel = 'Flex-Extension vel (rad/s)', title = 'Flexion Extension velocity of the wrist')
axes[1,1].grid()


plt.show()