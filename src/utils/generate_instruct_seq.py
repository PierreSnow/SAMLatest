# -*- coding: utf-8 -*-
"""
Created on Tue Mar 05 10:07:59 2024
@author: smick
"""
# %% IMPORTS
# - Built-in
from itertools import combinations, product
# - Third-party
# - Local


# %% CONSTANTS
N_EMG = 6
EMG_GROUPS = [[0, 1], [2, 4], [3, 5]]
OUTPUT_FILENAME = "instructSeq.txt"


# %% METHODS


# %% MAIN
if __name__ == "__main__":
    ## Generate the sequence, as a list of tuples
    # Single-site contractions
    seq = [(n, ) for n in range(N_EMG)]
    # Double-site contractions
    for pair in combinations(EMG_GROUPS, 2):
        seq.extend(product(*pair))
    # Check contents
    print(seq)

    ## Write it in a file
    with open(OUTPUT_FILENAME, "w") as ofile:
        for tup in seq:
            ofile.write("".join((str(elem) for elem in tup)) + "\n")