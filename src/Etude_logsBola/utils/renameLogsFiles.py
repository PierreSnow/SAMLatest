from LogStudy import *
import GUI_functions
import os

location = "/home/boladji/Bureau/Campagne/patient_16/"
newlocation = "/home/boladji/Bureau/Campagne/patient_16/"

log_list = os.listdir(location)

old_names = []

intermediaire_names = []

new_names = []

print(log_list)
# for i in range(len(old_names)):
#     os.rename(location + old_names[i], newlocation + new_names[i])