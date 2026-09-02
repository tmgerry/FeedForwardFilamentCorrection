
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
cd && cd Feed-Forward-Filament-Diameter/ && python3 klipper-internal-files/installer.py && cd && service klipper restart