#!/bin/bash
#
# 
# --- To Set Script as Executable ---
# sudo chmod +x initial_setup.sh
# ___________________________________

cd 
source ~/klippy-env/bin/activate
which python3
pip3 install pandas numpy
cd && cd FeedForwardFilamentCorrection/ && python3 installer.py && cd && service klipper restart