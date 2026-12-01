# Colorado State University - Prawel Lab

![CSU Logo](/docs/figures/csu_logo.png)

# Hardware Setup

## Diameter Sensors

### Component Tolerance Checks

Ensuring that the undersized 3mm dowel pins are compatible with the specific bearings used in the diameter sensor is critical for a smooth assembly process. Verify this compatibility by sliding the bearing onto the 3mm pin. The fit should exhibit minimal play, and the bearing should slide onto the pin with negligible force. (Note: The pins will require force when installed into the printed parts due to an interference fit.) 

If the pin binds at any point, that specific pin and bearing are incompatible. 

> **Note:** Incompatible pairs do not need to be discarded immediately. A slightly oversized pin can often be matched with an oversized bearing during a later assembly.

### Printed Parts

Preform files to reference for how to print sensors and what settings to use are available [here](../CAD/diameter_sensors/preform_files). 

## Replacing TMAG5273 with Alternate Address IC

Each printer requires two sensors. However, the sensors sourced from SparkFun share the same default I2C address. To resolve this, the integrated circuit (IC) on one of the two sensor development boards must be replaced with an IC configured to a different address.

1. Secure one of the Hall effect sensor boards. Using a hot air rework station, carefully desolder and remove the IC. Use tweezers to secure the IC during removal to prevent it from being misplaced (though the removed IC will ultimately be discarded).

> **Caution:** Do not attempt to remove the IC before the solder on all pins has fully reflowed. Premature removal will rip the solder pads from the printed circuit board (PCB), rendering the board unusable.

<table>
  <tr>
    <td><img src="/docs/figures/soldering_1.jpg" alt="Sensor assembly 1" width="331.5" height="321"></td>
    <td><img src="/docs/figures/soldering_2.jpg" alt="Sensor assembly 2" width="321" height="325"></td>
  </tr>
</table>

2. Use solder wick and a soldering iron to remove residual solder from the PCB pads. Clean the surface thoroughly with 99% isopropyl alcohol (IPA).

3. Using the soldering iron, tin the surface mount pads on the PCB. Apply enough solder to form small, convex domes on each pad. Ensure that no solder bridges exist between adjacent pads.

4. Align the replacement IC on the tinned pads using tweezers. Ensure the IC is oriented correctly: the number "1" on the chip (marked "52X1", which may require magnification or adequate lighting to read) must face the through-hole pins. Apply heat with the hot air station while gently holding the IC in place. Once the solder reflows, the IC will settle onto the pads. Remove the heat source, hold the IC steady until the solder solidifies, and then release.

5. Verify that no solder bridges have formed between the IC pins or pads. Ensure the IC is seated squarely on the PCB with its pins centered on their respective pads.

6. If performing this process in bulk, the sensor can be connected to a microcontroller loaded with the calibration firmware (programmed to connect to address `0x78`). Pass a small magnet around the sensor to verify correct functionality.

<img width="317.25" height="305.5" alt="Sensor body assembly soldering" src="/docs/figures/soldering_3.jpg" />

## Sensor Assembly

3D-printed sensor components may exhibit rough surface finishes. If necessary, smooth the mating surfaces using a circular wet-sanding technique on a flat surface. Rigid 10k parts require extra caution to post-process as they contain glass fibers. Removal as little material as possible.

### Lever Assembly 

**Required Components:** Sensor lever (2x), magnet (2x), 16mm dowel pin (2x), bearing (6x), cyanoacrylate (super glue), Knipex adjustable wrench/arbor press.

1. Insert a bearing into the central notch of the sensor lever.

<img width="297.25" height="287.75" alt="Lever assembly 1" src="/docs/figures/sensor_lever_1.jpg" />

   Press the bearing in until it is fully seated; it should be flush and not protrude into the through-hole when viewed from the side.

<table>
  <tr>
    <td><img src="/docs/figures/sensor_lever_2.jpg" alt="Lever assembly 2" width="312.25" height="308"></td>
    <td><img src="/docs/figures/sensor_lever_3.jpg" alt="Lever assembly 3" width="312.25" height="308"></td>
  </tr>
</table>

2. Align a 16mm dowel pin with the lever's pivot hole and the bearing.

<img width="237.5" height="236" alt="Lever assembly 4" src="/docs/figures/sensor_lever_4.jpg" />

   Use a flat tool, such as the side of an Knipex adjustable wrench, to press the pin fully into the lever assembly.

<img width="395.75" height="242.75" alt="Lever assembly 5" src="/docs/figures/sensor_lever_5.jpg" />

   Ensure the pin is flush with the exterior surface.

3. Position a bearing into one of the lever’s side mounting holes. 

4. Press the bearing in until flush, ensuring it does not protrude. Repeat this process on the opposite side to complete the lever assembly.

<img width="346.5" height="349.25" alt="Lever assembly 6" src="/docs/figures/sensor_lever_6.jpg" />

5. Ensure that the magnet used in this step is oriented properly. Another TMAG sensor connected to a microcontroller with calibration firmware can be used to verify this but you want the magnet to generate a positive reading on the sensor as it gets closer.

6. Apply a small drop of cyanoacrylate adhesive into the recess at the tip of the sensor lever and seat the magnet.

<table>
  <tr>
    <td><img src="/docs/figures/sensor_lever_7.jpg" alt="Lever assembly 7" width="403.5" height="353.75"></td>
    <td><img src="/docs/figures/sensor_lever_8.jpg" alt="Lever assembly 8" width="348.75" height="348.5"></td>
  </tr>
</table>

7. Repeat steps 1–5 for the second lever.


### Sensor Body Assembly 

1. Properly sand and post process the sensor to ensure that the sensor fitment in the bracket is correct. The Form Prints tend to come out extra tall compared to as designed dimensions so this sanding is critical to ensure a smooth filament path through the whole system. The fitment of this step can be verified by test  A sensor that requires more sanding is shown below.

<img width="400" height="300" alt="Sensor body assembly 1" src="/docs/figures/sensor_base_11.png" />

2. Apply a small drop of cyanoacrylate glue to the exterior of the heat set insert. Press or tap the inserts into the four mounting holes on the bottom of the sensor body. *(Note, these are NOT being applied to the Formlabs printed part with heat)* Driving them with an extra screw can facilitate this process. The inserts should be seated as deeply as the cavity allows.

<img width="307.75" height="307.75" alt="Sensor body assembly 1" src="/docs/figures/sensor_base_1.jpg" />

3. Insert a bearing into the designated recess on the bottom of the sensor body.

<img width="352" height="337" alt="Sensor body assembly 2" src="/docs/figures/sensor_base_2.jpg" />

   Press the dowel pin completely into place until fully seated. If this step requires an excessive amount of force, insert one of the dowel pins into a hand drill, and drill the pin into the whole 1-2 times to increase the hole size without removing excess material. Repeat this step as necessary. Pins should require force to press in to ensure accurate measurements from the sensor. 

<img width="300.75" height="280.75" alt="Sensor body assembly 3" src="/docs/figures/sensor_base_3.jpg" />

4. Apply cyanoacrylate adhesive to the alignment bosses on the top of the sensor body and press the assembled TMAG5273 sensor board into place.

<table>
  <tr>
    <td><img src="/docs/figures/sensor_base_4.jpg" alt="Sensor body assembly 4" width="346.75" height="346.5"></td>
    <td><img src="/docs/figures/sensor_base_5.jpg" alt="Sensor body assembly 5" width="346.75" height="346.75"></td>
  </tr>
</table>

5. Position one of the lever assemblies into the cavity of the sensor body. Align the pivot holes and press a dowel pin through the sensor body and the lever's side bearings.

<table>
  <tr>
    <td><img src="/docs/figures/sensor_base_6.jpg" alt="Sensor body assembly 6" width="326" height="324.25"></td>
    <td><img src="/docs/figures/sensor_base_7.jpg" alt="Sensor body assembly 7" width="362.75" height="325.75"></td>
  </tr>
</table>

6. Insert the spring into the designated channel at the front of the sensor. Thread the set screw into the channel behind the spring to secure it (the drive socket of the screw should face outward).

<table>
  <tr>
    <td><img src="/docs/figures/sensor_base_8.jpg" alt="Sensor body assembly 8" width="338.25" height="338.25"></td>
    <td><img src="/docs/figures/sensor_base_9.jpg" alt="Sensor body assembly 9" width="338.25" height="338.25"></td>
  </tr>
</table>

7. Repeat steps 4–5 for the second sensor.

8. The input side of the sensor corresponds to the location of the IC. Prepare three segments of PTFE tubing:
   * **Segment 1:** Bridges the two sensors. Cut to length to fit the output of the first sensor and the input of the second.
   * **Segment 2:** Feeds the input of the first sensor. Cut so it does not protrude excessively.
   * **Segment 3:** Exits the output of the second, upper, sensor. (The sensor with **0x78** address) Cut so it does not protrude excessively.

9. Using an appropriately sized drill bit, (we use a center drill) chamfer the inner diameter of both ends of all three PTFE segments to create a smooth filament guide funnel. Do not glue the PTFE tubes into the sensor body.

<img width="510.75" height="344.75" alt="Sensor body assembly 10" src="/docs/figures/sensor_base_10.jpg" />

### Sensor Calibration

Sensor calibration requires the modules to be removed from the printer and placed on a clean surface in an environment matching the operating temperature of the printer's final location. Thermal expansion can influence the sensor readings and calibration accuracy; significant temperature deltas will skew results. 

The calibration area must be free of stray magnetic fields, as the sensors rely on magnetic field variations to measure diameter. Devices with strong permanent magnets (e.g., laptops, phones) should be kept at a safe distance. (Note: While the extruder motor is near the sensor during standard operation and does not typically interfere, calibrating directly on top of a laptop chassis can induce errors).

**Calibration Gauges -**

* (1x) 0.0665 Class Z No Go Gauge ([McMASTER-CARR](https://www.mcmaster.com/23065A674-23065A305/))
* (1x) 0.0690 Class Z No Go Gauge ([McMASTER-CARR](https://www.mcmaster.com/23065A674-23065A069/))
* (1x) 0.0710 Class Z No Go Gauge ([McMASTER-CARR](https://www.mcmaster.com/23065A674-23065A071/))

![Sensor Calibration](/docs/figures/calibration_image_1.jpg)

**Setup**

With both sensors removed from the printer and connected to a microcontroller via Qwiic connectors (daisy-chaining is acceptable for this process), flash the calibration firmware to the RP2040 microcontroller using the provided Arduino sketch: `<!-- TODO: Insert Link to Arduino Sketch -->`.

Depending on the sensor being calibrated, uncomment either `uint8_t i2cAddress = 0x22;` or `uint8_t i2cAddress = 0x78;` in the firmware prior to flashing.

Sensors must not have any PTFE tubing guides installed during this step, as they will over-constrain the calibration pins inside the sensor and invalidate the measurements.

**Calibration Procedure**

1. Open the respective `.csv` file for the sensor being calibrated (e.g., `sensor_00.csv`). Examples are included in this repository.
2. Verify that the file header reads `0.071,0.069,0.0665`, corresponding to the calibration gauges used.
3. Each sensor requires an identical number of samples collected per print. Configure your Arduino IDE interface as shown below: 
   
   ![Calibration Arduino IDE](/docs/figures/calibration_arduino_ide.png)

4. Place the first calibration gauge into the sensor. Ensure the gauge rests entirely between the two measurement bearings but is not pushed past the operational bounds of the sensor.
5. Wait for the readings to stabilize, ensuring your hands are removed from the pin to prevent thermal or physical interference.
6. Once stable, clear the serial terminal and wait for it to populate with new sensor data. (Ensure auto-scroll is disabled.)
7. Highlight the contents of the terminal, copy the data, and paste it into the open `.csv` file. 
8. Remove the calibration pin and re-insert it.
9. Repeat this process three times **for each pin** (yielding nine discrete datasets total), appending the new data below the previous entries. The calibration script will average these chunks to establish an accurate calibration curve.
10. When collecting data for the subsequent pin sizes, paste the data under the corresponding column header. While order is not strictly critical, calibrating sequentially reduces the risk of manual data entry errors.
11. Once data collection is complete for both sensors, save the `.csv` files and execute the calibration script.
12. **For multi-printer setups:** Duplicate the `calibration_script` folder and rename it using zero-padded numbering (e.g., `calibration_script_printer_01`). Inside the folder, rename each sensor's `.csv` file to reflect its unique serial number (e.g., Printer 30 would use `sensor_59.csv` and `sensor_60.csv`). Update the `data_import` block within the script to reference the correct file names.
13. Verify that the calibration results are satisfactory, paying close attention to the lower limit and signal noise measurements.

## Mounting Hardware

### Printed Parts

The sensors are mounted to the printer using three FDM-printed parts. These parts should be printed with PETG filament using Prusa's default 0.2mm layer height "SPEED" profile with 15% infill.

1. Using a heated soldering iron, press heat-set inserts into the base: four on top (excluding the center hole) and three on the arms.

<table>
  <tr>
    <td><img src="/docs/figures/bracket_1.png" alt="Sensor Bracket 1" width="300" height="400"></td>
    <td><img src="/docs/figures/bracket_2.png" alt="Sensor Bracket 2" width="300" height="400"></td>
  </tr>
</table>

2. Remove the back plate of the extruder and replace it with the custom back plate. The three original screws should be reused in the same positions.

<img width="300" height="400" alt="Sensor bracket assembly 3" src="/docs/figures/bracket_3.png" />

3. Fit the base plate onto the extruder head, aligning the filament input holes and matching the arms to the back plate. Secure the back plate and base together using three screws.

4. Position the diameter sensor bracket using the four corner holes, and tighten the screws.

<img width="300" height="400" alt="Sensor bracket assembly 4" src="/docs/figures/bracket_4.png" />

5. Connect a medium-length Qwiic cable (three are included per kit) to the right side of the bottom sensor. Connect the other end of this cable to the right side of the upper sensor. On the left side of the upper sensor, connect a short Qwiic cable. This completes the sensor daisy chain.

6. Ensure the PTFE tubing is attached and properly bridges the connection between both sensors.

7. With the bracket mounted to the printer, tuck the Qwiic cable into the pocket and over the lip as shown below. Route the other Qwiic connector cable out through the back hole of the sensor bracket.

<img width="300" height="400" alt="Sensor bracket assembly 5" src="/docs/figures/bracket_5.png" />

8. Secure both diameter sensors using eight M3 x 8mm screws.

9. Slot the microcontroller into the back of the bracket. Attach the short Qwiic cable to the bottom connector and the USB-C cable to the top connector.

<img width="300" height="400" alt="Sensor bracket assembly 6" src="/docs/figures/bracket_6.png" />

10. Thread a zip tie through the tab and around the USB-C cable, then tighten and trim it. The natural strain of the cable helps keep the microcontroller secured during printing, but a small dab of hot glue can be added for additional security.

<img width="300" height="400" alt="Sensor bracket assembly 7" src="/docs/figures/bracket_7.png" />


# Electronics Setup

## Raspberry Pi Setup

Install **64-bit Raspberry Pi OS Lite** (No GUI).

**Required Components:** Raspberry Pi, microSD card, and an appropriate power supply.

### Klipper Software Installation

1. Open an SSH terminal to the Raspberry Pi. Follow the instructions on the [KIAUH (Klipper Installation And Update Helper) repository](https://github.com/dw-0/kiauh) to download the script.
2. Launch KIAUH by executing `./kiauh/kiauh.sh` in the terminal.

<img width="482" height="488" alt="KIAUH Main Menu" src="/docs/figures/kiauh_1.png" />

3. Enter `1` to access the Installation menu. 

<img width="472" height="319.5" alt="KIAUH Installation Menu" src="/docs/figures/kiauh_2.png" />

4. You will need to install **Klipper (1)**, **Moonraker (2)**, and **Mainsail (3)**.
5. Press `1` to install Klipper. When prompted for the number of instances, enter `1`. If warned that the "current user is not in the group," enter `y` to proceed. Upon completion, you will return to the Installation menu.
6. Press `2` to install Moonraker.
7. Press `3` to install Mainsail. When prompted to "use special macros" (the standard Mainsail config file), enter `y`. When asked for the port Mainsail should be served on, press `Enter` to accept the default.
8. Once all installations are complete, press `b` to return to the KIAUH main menu, which will now display your installed components.

<img width="458.5" height="480.5" alt="KIAUH Installed Status" src="/docs/figures/kiauh_3.png" />



## Misc. Setup Steps

### Allowing Remote Connections via Tailscale 

*(Applicable only if Tailscale is utilized for remote printer management)*

1. Execute `sudo nano printer_data/config/moonraker.conf`
2. Append `100.0.0.0/8` to the `trusted_clients` block as shown below:

```ini
[authorization]
trusted_clients:
    10.2.0.0/16
    10.0.0.0/8
    100.0.0.0/8
    127.0.0.0/8
    169.254.0.0/16
    172.16.0.0/12
    192.168.0.0/16
    FC00::/7
    FE80::/10
    ::1/128
cors_domains:
    *.lan
    *.local
    *://localhost
    *://localhost:*
    *://my.mainsail.xyz
    *://app.fluidd.xyz
```


### Adding packages to klipper environment

These packages are required to run essential add-ons and are not included in the default klipper python environment.

1. run the following command `source klippy-env/bin/activate && pip3 install numpy scipy pandas`


### Running the Add-on/Extras installer

An installer python script, `installer.py` is included in this repository, and copies over all the custom klipper extras into the active klipper installation. To use it follow these instructions - 

1. run `cd` to navigate to the home directory
2. run `git clone https://github.com/tmgerry/FeedForwardFilamentCorrection` to clone the repository - If you get an error like `fatal: destination path 'FeedForwardFilamentCorrection' already exists and is not an empty directory.` that just means you already have the repository downloaded, and you can go on to step 3. If you prefer, you can run `cd && rm -rf FeedForwardFilamentCorrection/` to remove the folder, and repeat this step for a clean install.
3. run `cd && cd FeedForwardFilamentCorrection/ && python3 installer.py && cd && sudo service klipper restart` to complete the add on installation

## Klipper Firmware Installation

### Prusa XBuddy Board Firmware Flashing Procedure

1. Remove the "appendix seal" on the mainboard to ensure the board is able to be flashed. This only needs to be done once per printer, and the instructions to do so are here - [Appendix Seal Prusa Instructions](https://help.prusa3d.com/article/flashing-custom-firmware-core-one-l-core-one-mk4-s-mk3-9-s-mk3-5-s_814967)
1. Power off the printer, and short out the two `DFU BOOT` labeled through hole pads (Shown underneath the screwdriver, and to the right of the orange circle, in the prusa link above)
1. Power on the printer
1. Run `lsusb` in terminal and ensure there is a "DFU MODE" labeled device
1. Remove whatever is shorting out the pins, the board will stay in DFU mode until it reboots next
1. Open terminal on raspberry pi
1. run in shell `cd klipper`
1. run in shell `make clean`
1. run in shell `make menuconfig` and the config menu will open, set the following options
   1. Check `Enable Extra low-level configuration options`
   1. Micro-controller architecture `(STMicroelectronics STM32)`
   1. Processor model `(STM32F407)`
   1. Bootloader Offset `(No bootloader)`
   1. Clock reference `(12 MHz Crystal)`
   1. Communication interface `(USB (on PA11/PA12))`
   1. Leave `Optimize stepper code for 'step on both edges'` checked
1. Press `Q` to save and exit
1. run in shell `make`, a bunch of lines saying "Compiling out/src......" will appear.
1. At the end, if successful, you should see a line saying `Creating bin file out/klipper.bin` This is the firmware file we want to upload to the prusa MK4.
1. Next you will run the following command to upload the newly compiled firmware `sudo dfu-util -a 0 -s 0x08000000:leave -D ~/klipper/out/klipper.bin` where `~/klipper/out/klipper.bin` is the location of your firmware binary file (if you are using a standard klipper installation this path should be correct)
1. Restart the printer using the power switch
1. Firmware is now flashed and the Prusa MK4 is ready to be used in klipper. The screen will be black.

### Diameter Sensor MCU Firmware Install

*This step should be completed* ***after*** *sensor calibration if a dedicated calibration RP2040 Pro Micro is not available, as the calibration firmware will override the klipper firmware.*

This klipper add on requires a secondary microcontroller to communicate with the magnetic sensors over I2C. This microcontroller requires klipper firmware to be installed. The Sparkfun RP2040 Pro Micro has been extensively tested and validated to be compatible.

![Sparkfun RP2040 Pro Micro](https://www.sparkfun.com/media/catalog/product/cache/a793f13fd3d678cea13d28206895ba0c/1/8/18288-SparkFun_Pro_Micro_-_RP2040-01.jpg)

Sparkfun uses a different flash chip on their board than a standard RP2040 pico so the procedure will be the same as standard Raspberry Pi Picos except for minor setting changes in the config.

1. Open terminal on raspberry pi with klipper installed
1. run in shell `cd klipper`
1. run in shell `make clean`
1. run in shell `make menuconfig` and the config menu will open, set the following options
   1. Check the `Enable extra low-level configuration options` box.
   1. microcontroller architecture `Raspberry Pi RP2040`
   1. No bootloader offset
   1. Flash Chip - `GENERIC_03H with CLKDIV 4`
   1. Communication Interface - `USBSERIAL`
1. Press `Q` to save and exit
1. run in shell `make`, a bunch of lines saying "Compiling out/src......" will appear.
1. At the end you should see a line saying `Creating uf2 file out/klipper.uf2` This is the firmware file we want to upload to the pi.
1. Copy the file from above, to your computer. SFTP is convenient and easy for this.
1. Plug in the microcontroller to your computer while holding down the reset button, a removable usb-drive should appear in your file browser.
1. Drag the `klipper.uf2` file onto the picos removable drive, it will quickly disappear and restart.
1. Firmware is now flashed and the pico is ready to be used in klipper.



## Additional Klipper Setup Steps

### SciPy install for LoadCell 
   1. SciPy python package required in the klipper enviorment and will cause an error if missing:
   1. In linux/pi terminal navigate to the klipper enviorment bin file using 'cd ~/klippy-env/bin'
   1. Install the SciPy package using './python -m pip install scipy'
   1. Restart the klipper service using 'sudo systemctl restart klipper'



# Printer Configuration and Tuning

There are several tuning and configuration steps required for each printer.

## PID Tuning

1. Run the following command (In the klipper console) to PID tune the extruder `PID_CALIBRATE HEATER=extruder TARGET=230`

1. Wait for the tuning process to complete than run the command `SAVE_CONFIG` to save these results to the firmware file

1. Run the following command (In the klipper console) to PID tune the heated bed `PID_CALIBRATE HEATER=heater_bed TARGET=80`

1. Wait for the tuning process to complete than run the command `SAVE_CONFIG` to save these results to the firmware file

## Sensorless homing Tuning

If a printer does not home well with the example configuration, some fine tuning must be done to get the TMC2130 stallguard thresholds set correctly. In the printer.cfg these can be found under the stepper driver config blocks like `[tmc2130 stepper_y]` as setting `driver_SGT: 0`.

Complete documentation for this process is availaible in the [Klipper Documentation](https://www.klipper3d.org/TMC_Drivers.html#configure-printercfg-for-sensorless-homing) Homing speed should be kept the same as the example configuration, but stall guard thresholds can be tuned.

## Loading Diameter Sensor Calibration Values

Calibration values created from the 3 point calibration R script must be imported into the diameter_sensor.cfg file. These configuration values are critical, and must match the correct physical sensor. **Sensor 2** referenced in the config by `cal_slope_2` and `cal_intercept_2` is the sensor with a modified IC that has address `0x78`, **Sensor 2** in the config is the sensor that is above 

Below is the code snippet from `diamter_sensor.cfg` that must be filled out with the sensor serial number you are using and the calibration values from that sensor.

```
[tmag5273_filament_width_sensor]
# Calibration
sensor_1_serial_num: 0
cal_slope_1: -1.385324e-05  # Sensor 0
cal_intercept_1: 2.069541   # Sensor 0	

sensor_1_serial_num: 1
cal_slope_2: -1.374351e-05  # Sensor 1
cal_intercept_2: 2.067393   # Sensor 1
```

## Setting Diameter MCU ID

The diameter sensor ID must be set in the `diameter_sensor.cfg` file for the sensors to connect properly. Below is a code snippet from the top of the file. The `<replace_with_your_id>` should be replaced with diameter sensor MCU device id which can be found by running `ls /dev/serial/by-id/` in the linux terminal. The resulting device ID should look something like `usb-Klipper_rp2040_45474150568D352A-if00`.

```
# Include the following line in your printer.cfg file
#
# [include diameter_sensor.cfg] # comment out if no diameter sensor is connected
# 

[mcu diameter_sensor_mcu]
serial: /dev/serial/by-id/<replace_with_your_id>

[tmag5273_filament_width_sensor]
# Calibration
sensor_1_serial_num: <replace_with_sens_1_serial>
cal_slope_1: -1.385324e-05  # Sensor 0
```

# Miscellaneous Information

Below is information collected that is important.

## Nextruder (Extruder)

### Heater Safety Interlock -
The xBuddy board has a HEATER_ENABLE pin (seen on left side of page 1 of the schematics) which must be High in order to turn on and off the extruder. Klipper has no systems in place to handle this stepper motor "Enable" style pin for extruder heat, so this pin must be configured as a `Output_Pin` in klipper configuration in order for it to be high on startup, and fail safe to low.
This "HEATER_ENABLE" pin can be called by `PG10` for use in klipper configurations, and in the schematic it is labeled as `PG10_HEATER-ENABLE` in the schematics

### Thermistor Hardware Filter Switch??
Pin PE14 seems to activate some hardware filter/pullups that affect temp readings from both the Hot end and Heat break thermistor. These are currently being ignored.

### Load Cell Probe Accuracy -
With the following configuration - Running `PROBE_ACCURACY` Test yielded these results - 

```
[load_cell_probe]
sensor_type: hx717
sclk_pin: PG1
dout_pin: PE7
counts_per_gram: 87.944082
reference_tare_counts: 559000  # 552000 @ ambient, 566000 @ 170C
sensor_orientation: inverted
force_safety_limit: 4000
drift_filter_cutoff_frequency: 0.8
buzz_filter_cutoff_frequency: 120
notch_filter_frequencies: 60
z_offset: 0.
speed: 2.0
lift_speed: 5.0
samples: 1
sample_retract_dist: 0.3
samples_tolerance: 0.005
samples_tolerance_retries: 3
```

Results - 

```
probe accuracy results: maximum 0.030000, minimum 0.025000, range 0.005000, average 0.027000, median 0.027500, standard deviation 0.001871
```
