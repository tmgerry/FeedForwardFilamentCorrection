# To Run this scrip and restart klipper execute the following command-
##
## cd && cd FeedForwardFilamentCorrection/ && python3 installer.py && cd && sudo service klipper restart


import shutil
import os
home_dir = os.path.expanduser("~")
print(home_dir)
print("Updating Git Repo")
os.system('git pull')
print("Syncing Modules")



# tmag sensor
dst = f"{home_dir}/klipper/klippy/extras/tmag5273_filament_width_sensor.py"
src = "klipper-internal-files/extras/tmag5273_filament_width_sensor.py"
shutil.copyfile(src, dst)
print("...")

# tmag5273 temp sensor
dst = f"{home_dir}/klipper/klippy/extras/tmag5273_temp.py"
src = "klipper-internal-files/extras/tmag5273_temp.py"
shutil.copyfile(src, dst)
print("...")

# sen5x air quality sensor
dst = f"{home_dir}/klipper/klippy/extras/sen5x.py"
src = "klipper-internal-files/extras/sen5x.py"
shutil.copyfile(src, dst)
print("...")

# temperature sensors.cfg
dst = f"{home_dir}/klipper/klippy/extras/temperature_sensors.cfg"
src = "klipper-internal-files/extras/temperature_sensors.cfg"
shutil.copyfile(src, dst)
print("...")

# statistics
dst = f"{home_dir}/klipper/klippy/extras/statistics.py"
src = "klipper-internal-files/extras/statistics.py"
shutil.copyfile(src, dst)
print("...")

# gcode_move
dst = f"{home_dir}/klipper/klippy/extras/gcode_move.py"
src = "klipper-internal-files/extras/gcode_move.py"
shutil.copyfile(src, dst)
print("...")

# motion_report
dst = f"{home_dir}/klipper/klippy/extras/motion_report.py"
src = "klipper-internal-files/extras/motion_report.py"
shutil.copyfile(src, dst)
print("...")

# data logger py
dst = f"{home_dir}/klipper/scripts/motan/data_logger.py"
src = "klipper_data_logger/data_logger.py"
shutil.copyfile(src, dst)
print("....")

# data logger shell script
dst = f"{home_dir}/data_logger.sh"
src = "klipper_data_logger/data_logger.sh"
shutil.copyfile(src, dst)
print("...")

# Display Mods
dst = f"{home_dir}/klipper/klippy/extras/display/display.cfg"
src = "klipper-internal-files/extras/display.cfg"
shutil.copyfile(src, dst)
print("....")


# sht30 sensor
dst = f"{home_dir}/klipper/klippy/extras/sht3x.py"
src = "klipper-internal-files/extras/sht3x.py"
shutil.copyfile(src, dst)
print("...")


# acs38700 Power Sensor
dst = f"{home_dir}/klipper/klippy/extras/acs37800.py"
src = "klipper-internal-files/extras/acs37800.py"
shutil.copyfile(src, dst)
print("...")

#thermal camera (main loop)
dst = f"{home_dir}/klipper/klippy/extras/thermal_motion.py"
src = "thermal_camera/thermal_motion_motionReport.py"
shutil.copyfile(src, dst)
print("...")

#thermal camera Toolhead (modified lookahead buffer time)
dst = f"{home_dir}/klipper/klippy/toolhead.py"
src = "thermal_camera/toolhead_thermal.py"
shutil.copyfile(src, dst)
print("...")

# ina228 Power Sensor
dst = f"{home_dir}/klipper/klippy/extras/ina228.py"
src = "klipper-internal-files/extras/ina228.py"
shutil.copyfile(src, dst)
print("...")


# telemetry_server.py
dst = f"{home_dir}/klipper/klippy/extras/telemetry_server.py"
src = "klipper-internal-files/extras/telemetry_server.py"
shutil.copyfile(src, dst)
print("...")

# load_cell.py
dst = f"{home_dir}/klipper/klippy/extras/load_cell.py"
src = "klipper-internal-files/extras/load_cell.py"
shutil.copyfile(src, dst)
print("...")

# adc temperature install
dst = f"{home_dir}/klipper/klippy/extras/adc_temperature.py"
src = "klipper-internal-files/extras/adc_temperature.py"
shutil.copyfile(src, dst)
print("...")


# telemetry server subprocess
dst = f"{home_dir}/klipper/klippy/extras/telemetry_server_auto.py"
src = "klipper-internal-files/extras/telemetry_server_auto.py"
shutil.copyfile(src, dst)
print("...")


print("Completed, custom Klipper Modules up to date!")
