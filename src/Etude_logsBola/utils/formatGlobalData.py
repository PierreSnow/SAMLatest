from LogStudy import *

set1 = [2, 5, 6, 9, 1, 7, 4, 3, 8, 4, 2, 8, 1, 7, 6, 9, 5, 3, 8, 5, 2, 3, 7, 4, 1, 6, 9]
TARGETS_IDX = {}
for number in range(1,10):
    index = [i+1 for i,e in enumerate(set1) if e==number]
    TARGETS_IDX[number] = index

def computeGlobalData(datatype):
    pass