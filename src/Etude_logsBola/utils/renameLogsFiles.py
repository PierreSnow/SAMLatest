from logClass import *
import GUI_functions
import os

location = "/home/boladji/Bureau/test_instructions/opt/patient_2/"
newlocation = "/home/boladji/Bureau/test_instructions/opt/patient_2/newNames/"

log_list = os.listdir(location)

old_names = ['CCC_EXP0_1.txt', 'NONE_EXP0_10.txt', 'CCC_EXP0_9.txt',
             'NONE_EXP0_7.txt', 'NONE_EXP0_3.txt', 'NONE_EXP0_2.txt',
             'NONE_EXP0_9.txt', 'NONE_EXP0_5.txt', 'NONE_EXP0_8.txt',
             'CCC_EXP0_8.txt', 'CCC_EXP0_2.txt', 'CCC_EXP0_5.txt',
             'CCC_EXP0_7.txt', 'CCC_EXP0_3.txt', 'NONE_EXP0_6.txt',
             'NONE_EXP0_1.txt', 'CCC_EXP0_4.txt', 'CCC_EXP0_6.txt']

new_names = ['CCC_EXP0_1.txt', 'NONE_EXP0_9.txt', 'CCC_EXP0_9.txt',
             'NONE_EXP0_6.txt', 'NONE_EXP0_3.txt', 'NONE_EXP0_2.txt',
             'NONE_EXP0_8.txt', 'NONE_EXP0_4.txt', 'NONE_EXP0_7.txt',
             'CCC_EXP0_8.txt', 'CCC_EXP0_2.txt', 'CCC_EXP0_5.txt',
             'CCC_EXP0_7.txt', 'CCC_EXP0_3.txt', 'NONE_EXP0_5.txt',
             'NONE_EXP0_1.txt', 'CCC_EXP0_4.txt', 'CCC_EXP0_6.txt']

#print(log_list)
for i in range(len(old_names)):
    os.rename(location + old_names[i], newlocation + new_names[i])