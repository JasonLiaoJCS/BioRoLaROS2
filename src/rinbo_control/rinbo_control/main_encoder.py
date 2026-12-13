"""Main-axis conversion for six R-Slip drives, Hall entry mean 2026-12-13.

The direction is chosen by the caller. ABAD servo units are independent.
See tools/check_main_encoder.py for agreement across packages and profiles.
"""
import math

COUNTS_PER_TURN = 54984.33
COUNTS_PER_RAD = COUNTS_PER_TURN / math.tau
