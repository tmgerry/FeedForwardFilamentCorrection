import shutil
import os
home_dir = os.path.expanduser("~")
print(home_dir)
print("Updating Git Repo")
os.system('git pull')
print("Syncing Modules")


config_folder = "printer_data/config"


# printer config
dst = f"{home_dir}/{config_folder}/printer.cfg"
src = "printer_configurations/mk3/printer.cfg"
shutil.copyfile(src, dst)
print("...")


# diameter_sensor config
dst = f"{home_dir}/{config_folder}/diameter_sensor.cfg"
src = "printer_configurations/mk3/diameter_sensor.cfg"
shutil.copyfile(src, dst)
print("...")