# -*- coding: utf-8 -*-
"""
Created on Tue Mar 05 10:07:59 2024
@author: smick
"""
# %% IMPORTS
# - Built-in
from itertools import combinations, product
from random import shuffle, choice
# - Third-party
# - Local


# %% CONSTANTS
N_EMG = 8
EMG_GROUPS = [[0, 1], [2, 4], [3, 5], [6, 7]]


# %% METHODS
def generate_single(n_blocks):
    assert(n_blocks > 0)

    base = [(n, ) for n in range(N_EMG)]
    seq = base.copy()
    shuffle(seq)

    curr_blocks = 1
    while curr_blocks < n_blocks:
        block = base.copy()
        shuffle(block)
        if seq[-1] != block[0]:
            seq.extend(block)
            curr_blocks += 1

    return seq

def generate_comb(n_blocks):
    assert(n_blocks > 0)

    base = []
    for pair in combinations(EMG_GROUPS[:3], 2):  # Exclude lateral upper arm sites
        base.extend(product(*pair))

    seq = [(-1, )]  # "Mock" first element to pass continuity check
    curr_blocks = 0
    while curr_blocks < n_blocks:
        block = base.copy()
        shuffle(block)
        if check_block(block) and check_tuples(seq[-1], block[0]):
            seq.extend(block)
            curr_blocks += 1

    return seq[1:]  # Remove mock first element

def generate_bic_tric(n_blocks):
    assert(n_blocks > 0)

    # Include only upper arm: single sites and same-side combined sites
    base = [(0, ), (1, ), (6, ), (7, ), (0, 7), (1, 6)]

    seq = [(-1, )]
    curr_blocks = 0
    while curr_blocks < n_blocks:
        block = base.copy()
        shuffle(block)
        if check_block(block) and check_tuples(seq[-1], block[0]):
            seq.extend(block)
            curr_blocks += 1

    return seq[1:]

def generate_mixed():
    # Single-site contractions
    seq = [(n, ) for n in range(N_EMG)]
    # Double-site contractions
    for pair in combinations(EMG_GROUPS, 2):
        seq.extend(product(*pair))

    # TODO: shuffle properly

    return seq

def check_block(b):
    for ind in range(len(b) - 2):
        if not check_tuples(b[ind], b[ind + 1]):
            return False

    return True

def check_tuples(t1, t2):
    for item in t1:
        if item in t2:
            return False

    return True

def write_to_file(seq, filename):
    with open(filename + ".txt", "w") as ofile:
        for tup in seq:
            ofile.write("".join((str(elem) for elem in tup)) + "\n")


# %% MAIN
if __name__ == "__main__":
    # Sequences are generated as lists of tuples
    s = generate_single(5)
    print("Single\n", s, "\n")
    write_to_file(s, "seqSingle5")

    s = generate_comb(3)
    print("Combined\n", s, "\n")
    write_to_file(s, "seqComb3")

    s = generate_bic_tric(3)
    print("Bic-tric\n", s, "\n")
    write_to_file(s, "seqBicTric3")
