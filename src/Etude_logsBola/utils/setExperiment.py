import random

set = [1,2,3,4,5,6,7,8,9]

set1 = [2, 5, 6, 9, 1, 7, 4, 3, 8]
set2 = [8, 7, 4, 2, 9, 6, 3, 1, 5]
set3 = [8, 5, 2, 3, 7, 4, 1, 6, 9]
set4 = [4, 2, 8, 1, 7, 6, 9, 5, 3]
set5 = [9, 7, 2, 1, 3, 8, 6, 4, 5]

test_set1 = [7, 4, 1, 3, 5]
test_set2 = [4, 5, 6, 7, 8]
test_set3 = [1, 8, 4, 9, 7]

# ====== Choose experiment for patient =====
# All experiment will have the following order :
# NONE - controlMODE1 - controlMODE2 - controlMODE1 - controlMODE2
# Once the number of the first trial is chosen, the rest is in the cycle order
# ===================================
 
controlMODE = ["CCC","MYO"]
n = random.randint(1,5)

print("Begin trials with set" + str(n))
print("First Control mode : " + random.choice(controlMODE))
