# Telemetry Server for Klipper - Automatic Logging

import os
import threading
import queue
import logging
import time
import traceback
import numpy as np
from datetime import datetime
import json
import zipfile

class TelemetryServerAuto:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        
        self.sample_rate = config.getint("sample_rate", 50, minval=5)
        self.interval = 1.0 / self.sample_rate
        
        # Internal Logging state
        self.is_printing = False
        self.output_dir = os.path.expanduser("~/klipper_logs_completed/")
        os.makedirs(self.output_dir, exist_ok=True)
        
        # Custom Module Lookup
        self.power_sensor_name = config.get("power_sensor_name", None)
        self.power_sensor = None
        self.width_sensor_name = config.get("width_sensor_name", None)
        self.debug_mode = config.getboolean("debug_mode", False)
        self.gcode_console_info = config.getboolean("gcode_console_info", False)
        self.mk3_fan_tracking = config.getboolean("mk3_fan_tracking", False)
        self.mk4_fan_tracking = config.getboolean("mk4_fan_tracking", False)
        self.mk4_thermal_project_fan_tracking = config.getboolean("mk4_thermal_project_fan_tracking", False)
        self.sd_card_flush_time = config.get("sd_card_flush_time", 5)
        self.compress_logs = config.getboolean("compress_logs", True)
        self.delete_csv_after_zip = config.getboolean("delete_csv_after_zip", True)

        self.width_sensor = None
        self.env_sensor = None
        
        self.data_queue = queue.Queue(maxsize=500) 
        self.is_shutdown = False
                
        # Object placeholders
        self.current_header = ""
        self.initialize_logs = True
        self.lc_last_time = None      # time of the newest load cell sample already logged
        self.last_error_time = 0.0
        self.gcode_file_name = "NA"
        self.bed_mesh_params = "NA"
        self.config_data = "NA"
        self.gcode = None
        self.print_stats = None
        self.toolhead = None
        self.motion_report = None
        self.extruder = None
        self.heater_bed = None
        self.steppers = []
        # self.logging_toggle = False
        
        # Start the background file logger thread
        self.server_thread = threading.Thread(target=self._run_file_logger)
        self.server_thread.daemon = True
        self.server_thread.start()

        # Register Klipper events
        self.printer.register_event_handler("klippy:ready", self.handle_ready)
        self.printer.register_event_handler("klippy:shutdown", self.handle_shutdown)
        self.printer.register_event_handler("klippy:disconnect", self.handle_disconnect)
        
        self.timer = self.reactor.register_timer(self._sample_timer)

    def handle_ready(self):
        self.print_stats = self.printer.lookup_object("print_stats", default=None)
        self.display_status = self.printer.lookup_object("display_status", default=None)
        self.toolhead = self.printer.lookup_object("toolhead", default=None)
        self.gcode_move = self.printer.lookup_object("gcode_move", default=None)
        self.extruder_stepper = self.printer.lookup_object("extruder_stepper", default=None)
        self.motion_report = self.printer.lookup_object("motion_report", default=None)
        self.extruder = self.printer.lookup_object("extruder", default=None)
        self.heater_bed = self.printer.lookup_object("heater_bed", default=None)
        self.load_cell_probe = self.printer.lookup_object("load_cell_probe", default=None)
        self.ambient_temp_old = self.printer.lookup_object("temperature_sensor ambient_temperature", default=None)
        self.ambient_hum_old = self.printer.lookup_object("sht3x ambient_temperature", default=None)
        self.bed_mesh = self.printer.lookup_object("bed_mesh", default=None)
        self.configfile = self.printer.lookup_object('configfile', default=None)
        self.gcode = self.printer.lookup_object('gcode')

        
        self.env_sensor = self.printer.lookup_object("sen5x sen5x", default=None)

        # Lookup the custom sensors if a name was provided in the config
        if self.power_sensor_name:
            self.power_sensor = self.printer.lookup_object(self.power_sensor_name, default=None)
            
        if self.width_sensor_name:
            self.width_sensor = self.printer.lookup_object(self.width_sensor_name, default=None)

        if self.mk3_fan_tracking:
            self.part_fan = self.printer.lookup_object("fan", default=None)
            self.heatsink_fan = self.printer.lookup_object("heater_fan nozzle_cooling_fan", default=None)

        if self.mk4_thermal_project_fan_tracking:
            self.part_fan = self.printer.lookup_object("fan", default=None)
            self.heatsink_fan = self.printer.lookup_object("temperature_fan heatsink_fan", default=None)

        if self.mk4_fan_tracking:
            self.part_fan = self.printer.lookup_object("fan", default=None)
            self.heatsink_fan = self.printer.lookup_object("temperature_fan heatsink_fan", default=None)
            
        
        if self.toolhead:
            self.steppers = self.toolhead.get_kinematics().get_steppers()
            
        self.reactor.update_timer(self.timer, self.reactor.NOW)

    # --- Shutdown Handling ---
    def handle_shutdown(self):
        self._trigger_exit("Klipper Emergency Stop / Error")

    def handle_disconnect(self):
        self._trigger_exit("Klipper Disconnected")

    def _trigger_exit(self, base_reason):
        if self.is_shutdown:
            return
        self.is_shutdown = True
        
        state_msg, _ = self.printer.get_state_message()
        if state_msg and "Ready" not in state_msg:
            reason = f"{base_reason} - {state_msg.strip()}"
        else:
            reason = base_reason
            
        exit_msg = f"EXIT:{reason}\n"
        
        while not self.data_queue.empty():
            try:
                self.data_queue.get_nowait()
            except queue.Empty:
                break
                
        try:
            self.data_queue.put_nowait(exit_msg)
        except queue.Full:
            pass
            
        logging.info(f"Telemetry Server: Sent exit signal -> {reason}")

    # -------------------------------------------------------------------------
    # MAIN THREAD (Grabs data at 50Hz)
    # -------------------------------------------------------------------------
    def _sample_timer(self, eventtime):
        time_start = time.time()
        
        if self.is_shutdown or not self.print_stats:
            return eventtime + 1.0

        if not self.debug_mode:
            state = self.print_stats.state
            if state not in ["printing", "paused"]:
                if self.is_printing:
                    self.bed_mesh_params = self._extract_bedmesh()
                    try:
                        self.data_queue.put_nowait(f"EXIT: Print finished/stopped (State: {state})\n")
                    except queue.Full:
                        pass
                    self.is_printing = False
                    self.initialize_logs = True
                    self.lc_last_time = None
                return eventtime + 1.0
            
            self.is_printing = True

        try:
            # ---------------------------------------------------------
            # DATA COLLECTION DICTIONARY 
            # ---------------------------------------------------------
            data = {}
            data["timestamp"] = f"{eventtime:.5f}"
            data["timestamp_2"] = f"{time_start}"
            data["m117_command"] = f"{self.display_status.get_status(eventtime).get('message', 'NA')}"

            # 1. Cartesian position
            if self.motion_report:
                pos = self.motion_report.get_status(eventtime).get("live_position", [0.0, 0.0, 0.0, 0.0])
            else:
                pos = [0.0, 0.0, 0.0, 0.0]
            
            data["x_mot_pos"] = f"{pos[0]:.5f}"
            data["y_mot_pos"] = f"{pos[1]:.5f}"
            data["z_mot_pos"] = f"{pos[2]:.5f}"
            data["e_mot_pos"] = f"{pos[3]:.5f}"
        
            # --- Toolhead Position ----
            t_pos = self.toolhead.get_position()
            data["x_tool_pos"] = f"{t_pos[0]:.5f}"
            data["y_tool_pos"] = f"{t_pos[1]:.5f}"
            data["z_tool_pos"] = f"{t_pos[2]:.5f}"
            data["e_tool_pos"] = f"{t_pos[3]:.5f}"

            # --- GCODE Position ----
            g_pos = self.gcode_move.get_status(eventtime).get("gcode_position", [0.0, 0.0, 0.0, 0.0])
            data["x_gcode_pos"] = f"{g_pos[0]:.5f}"
            data["y_gcode_pos"] = f"{g_pos[1]:.5f}"
            data["z_gcode_pos"] = f"{g_pos[2]:.5f}"
            data["e_gcode_pos"] = f"{g_pos[3]:.5f}"

            # --- Raw Steppers ---
            step_pos = [0.0, 0.0, 0.0]
            for i in range(min(3, len(self.steppers))):
                step_pos[i] = self.steppers[i].get_commanded_position()
            data["stepper_0"] = f"{step_pos[0]:.5f}"
            data["stepper_1"] = f"{step_pos[1]:.5f}"
            data["stepper_2"] = f"{step_pos[2]:.5f}"

            # --- Heater Temperatures ---
            ext_temp_smoothed = ext_temp_last = ext_temp_target = ext_temp_last_time = 0.0
            bed_temp_smoothed = bed_temp_last = bed_temp_target = bed_temp_last_time =  0.0

            if self.extruder and hasattr(self.extruder, 'heater'):
                ext_temp_last = self.extruder.heater.last_temp
                ext_temp_smoothed = self.extruder.heater.smoothed_temp
                ext_temp_target = self.extruder.heater.target_temp
                ext_temp_last_time = self.extruder.heater.last_temp_time
                ext_last_pwm = self.extruder.heater.last_pwm_value
                data["ext_temp_last_time"] = f"{ext_temp_last_time:.6f}"
                data["ext_temp_last"] = f"{ext_temp_last:.4f}"
                data["ext_temp_smoothed"] = f"{ext_temp_smoothed:.4f}"
                data["ext_temp_target"] = f"{ext_temp_target:.4f}"
                data["ext_last_pwm"] = f"{ext_last_pwm:.4f}"
            
            if self.heater_bed and hasattr(self.heater_bed, 'heater'):
                bed_temp_last = self.heater_bed.heater.last_temp
                bed_temp_smoothed = self.heater_bed.heater.smoothed_temp
                bed_temp_target = self.heater_bed.heater.target_temp
                bed_temp_last_time = self.heater_bed.heater.last_temp_time
                data["bed_temp_last_time"] = f"{bed_temp_last_time:.6f}"
                data["bed_temp_last"] = f"{bed_temp_last:.4f}"
                data["bed_temp_smoothed"] = f"{bed_temp_smoothed:.4f}"
                data["bed_temp_target"] = f"{bed_temp_target:.4f}"

            # --- Fan Stats ---            
            if self.mk3_fan_tracking:
                heatsink_fan_status = self.heatsink_fan.get_status(eventtime) if self.heatsink_fan else {}
                part_fan_status = self.part_fan.get_status(eventtime) if self.part_fan else {}
                errorstate = "NA"
                data['heatsink_fan_rpm']  = f"{heatsink_fan_status.get('rpm', errorstate)}"
                data['heatsink_fan_pwr']  = f"{heatsink_fan_status.get('speed', errorstate)}"
                data['part_fan_rpm']    = f"{part_fan_status.get('rpm', errorstate)}"
                data['part_fan_pwr']    = f"{part_fan_status.get('speed', errorstate)}"

            if self.mk4_thermal_project_fan_tracking:
                heatsink_fan_status = self.heatsink_fan.get_status(eventtime) if self.heatsink_fan else {}
                part_fan_status = self.part_fan.get_status(eventtime) if self.part_fan else {}
                errorstate = "NA"
                data['heatsink_fan_rpm']    = f"{heatsink_fan_status.get('rpm', errorstate)}"
                data['heatsink_fan_pwr']    = f"{heatsink_fan_status.get('speed', errorstate)}"
                data['part_fan_pwr']    = f"{part_fan_status.get('speed', errorstate)}"

            if self.mk4_fan_tracking:
                heatsink_fan_status = self.heatsink_fan.get_status(eventtime) if self.heatsink_fan else {}
                part_fan_status = self.part_fan.get_status(eventtime) if self.part_fan else {}
                errorstate = "NA"
                data['heatsink_fan_pwr']  = f"{heatsink_fan_status.get('speed', errorstate)}"
                data['heatsink_temperature']  = f"{heatsink_fan_status.get('temperature', errorstate)}"
                data['part_fan_rpm']    = f"{part_fan_status.get('rpm', errorstate)}"
                data['part_fan_pwr']    = f"{part_fan_status.get('speed', errorstate)}"


            # --- INA228 Power Sensor ---
            if self.power_sensor:
                p_state = self.power_sensor.get_status(eventtime)
                data["pwr_mtr_ext_vbus"] = f"{p_state.get('voltage', None):.5f}"
                data["pwr_mtr_ext_curr"] = f"{p_state.get('current', None):.5f}"
                data["pwr_mtr_ext_watts"] = f"{p_state.get('power', None):.5f}"
                data["pwr_mtr_ext_shunt_v"] = f"{p_state.get('shunt_voltage', None):.6f}"
                data["pwr_mtr_ext_temp"] = f"{p_state.get('temperature', None):.3f}"
                data["pwr_mtr_ext_en"] = f"{p_state.get('energy', None):.6f}"
                data["pwr_mtr_ext_chg"] = f"{p_state.get('charge', None):.6f}"
                
            # --- TMAG5273 Width Sensor ---
            if self.width_sensor:
                w_state = self.width_sensor.get_status(eventtime)
                data["dia_1"] = f"{w_state.get('sen_1_diameter', None):.5f}"
                data["dia_2"] = f"{w_state.get('sen_2_diameter', None):.5f}"
                data["dia_1_e_pos"] = f"{w_state.get('sen_1_diameter_e_pos', None):.5f}"
                data["dia_2_e_pos"] = f"{w_state.get('sen_2_diameter_e_pos', None):.5f}"
                data["dia_1_temp"] = f"{w_state.get('sen_1_temp', None):.3f}"
                data["dia_2_temp"] = f"{w_state.get('sen_2_temp', None):.3f}"
                data["last_flow_rate"] = f"{w_state.get('last_flow_rate', None):.4f}"
                data["sample_time"] = f"{w_state.get('sample_time', None):.8f}"
                data["buffer_time"] = f"{w_state.get('buffer_time', None):.8f}"
                data["extruder_time"] = f"{w_state.get('extruder_time', None):.8f}"
                data["overall_time"] = f"{w_state.get('overall_time', None):.8f}"
                data["sen_1_buffer"] = f"{w_state.get('sen_1_buffer', None):.8f}"
                data["sen_2_buffer"] = f"{w_state.get('sen_2_buffer', None):.8f}"

            # --- SEN5X Sensor ---
            if self.env_sensor:
                error_state = None
                env_state = self.env_sensor.get_status(eventtime)
                data["sen5x_temperature"] = f"{env_state.get('temperature', error_state):.5f}"
                data["sen5x_humidity"] = f"{env_state.get('humidity', error_state):.5f}"
                data["sen5x_voc_index"] = f"{env_state.get('voc_index', error_state):.5f}"
                data["sen5x_nox_index"] = f"{env_state.get('nox_index', error_state):.5f}"
                data["sen5x_typical_particle_size"] = f"{env_state.get('typical_particle_size', error_state):.5f}"
                data["sen5x_mass_pm1_0"] = f"{env_state.get('mass_pm1_0', error_state):.5f}"
                data["sen5x_mass_pm2_5"] = f"{env_state.get('mass_pm2_5', error_state):.5f}"
                data["sen5x_mass_pm4_0"] = f"{env_state.get('mass_pm4_0', error_state):.5f}"
                data["sen5x_mass_pm10_0"] = f"{env_state.get('mass_pm10_0', error_state):.5f}"
                data["sen5x_count_pm0_5"] = f"{env_state.get('count_pm0_5', error_state):.5f}"
                data["sen5x_count_pm1_0"] = f"{env_state.get('count_pm1_0', error_state):.5f}"
                data["sen5x_count_pm2_5"] = f"{env_state.get('count_pm2_5', error_state):.5f}"
                data["sen5x_count_pm4_0"] = f"{env_state.get('count_pm4_0', error_state):.5f}"
                data["sen5x_count_pm10_0"] = f"{env_state.get('count_pm10_0', error_state):.5f}"

            # --- Old Environmental Sensor ---
            if self.ambient_temp_old:
                error_state = "NA"
                ambient_temp_status = self.ambient_temp_old.get_status(eventtime)
                data["ambient_temp"] = f"{ambient_temp_status.get('temperature', error_state):.5f}"
            if self.ambient_hum_old: 
                error_state = "NA"
                ambient_hum_status = self.ambient_hum_old.get_status(eventtime)
                data["ambient_humidity"] = f"{ambient_hum_status.get('humidity', error_state):.5f}"

            # --- Load Cell Logs ---
            if self.load_cell_probe:
                error_state = "NA"
                    
                load_cell_buffer = self.load_cell_probe._load_cell._telemetry_buffer
                load_cell_status = self.load_cell_probe._load_cell.get_status(eventtime)

                if load_cell_buffer is not None and len(load_cell_buffer) > 0:
                    # Only take samples newer than the last one logged. Walk the deque
                    # from the newest end and stop at the first already-logged sample.
                    new_samples = []
                    for s in reversed(load_cell_buffer):
                        if self.lc_last_time is not None and s[0] <= self.lc_last_time:
                            break
                        new_samples.append(s)
                    new_samples.reverse()

                    # If the oldest sample still in the deque is newer than the last one we
                    # logged, the deque wrapped between ticks and samples were lost
                    dropped = 0
                    if self.lc_last_time is not None and load_cell_buffer[0][0] > self.lc_last_time:
                        sps = self.load_cell_probe._load_cell.sensor.get_samples_per_second()
                        dropped = max(0, int(round((load_cell_buffer[0][0] - self.lc_last_time) * sps)) - 1)

                    if new_samples:
                        self.lc_last_time = new_samples[-1][0]

                    # New samples only, as [[time, grams, counts, tare_counts], ...]
                    # Quoted so the commas inside the list stay in one CSV field
                    data["load_cell_buffer"] = '"[' + ",".join(
                        f"[{s[0]:.6f},{s[1]:.3f},{s[2]},{s[3]}]" if s[1] is not None
                        else f"[{s[0]:.6f},null,{s[2]},{s[3]}]"
                        for s in new_samples) + ']"'
                    data["load_cell_new_samples"] = f"{len(new_samples)}"
                    data["load_cell_dropped_samples"] = f"{dropped}"
                    load_cell_force = np.mean([s[1] for s in load_cell_buffer])
                    data["load_cell_force_g_avg"] = f"{load_cell_force}"
                else:
                    data["load_cell_buffer"] = '"[]"'
                    data["load_cell_new_samples"] = "0"
                    data["load_cell_dropped_samples"] = "0"
                    data["load_cell_force_g_avg"] = f"err"
                    
                data["load_cell_calibrated"] = f"{load_cell_status.get('is_calibrated', error_state)}"
                data["load_cell_counts_per_g"] = f"{load_cell_status.get('counts_per_gram', error_state)}"
                data["load_cell_reference_tare_counts"] = f"{load_cell_status.get('reference_tare_counts', error_state)}"
                data["load_cell_tare_counts"] = f"{load_cell_status.get('tare_counts', error_state)}"

            time_end = time.time()
            data["data_acquisition_time"] = f"{time_end-time_start}"
            
            # ---------------------------------------------------------
            # Automatically generate header and payload string
            # ---------------------------------------------------------
            if self.initialize_logs:
                self.current_header = ",".join(data.keys()) + "\n"
                self.gcode_file_name = self.print_stats.get_status(eventtime).get('filename', 'NA')
                self.config_data = self._extract_config(eventtime)
                # Lock out until the next print starts
                self.initialize_logs = False
            
            data_str = ",".join(data.values()) + "\n"
            self.data_queue.put_nowait(data_str)

        except queue.Full:
            if self.gcode_console_info:
                self.gcode.respond_info("Telemetry Server: Queue Full")
            pass 
        except Exception as e:
            logging.error(f"Telemetry loop error: {e} extended_info: {traceback.format_exc()}")
            if time.time() - self.last_error_time > 5.0:
                if self.gcode and self.gcode_console_info:
                    self.gcode.respond_info(f"Telemetry loop error: {e} extended_info: {traceback.format_exc()}")
                self.last_error_time = time.time()

        return eventtime + self.interval


    def _extract_config(self, eventtime):
        if self.configfile:
            try:
                # 'config' returns raw config key-values as strings; 'settings' returns resolved runtime values
                config_dict = self.configfile.get_status(eventtime).get('config', {})
                config_data = json.dumps(config_dict)
            except Exception as e:
                config_data = f"Error reading config: {e}"
                self.gcode.respond_info(f"Telemetry Server Error: error reading config - {e}")
        else:
            config_data = "NA"
        return config_data

    def _extract_bedmesh(self):
        if self.bed_mesh and getattr(self.bed_mesh, 'z_mesh', None) is not None:
            try:
                z_mesh = self.bed_mesh.z_mesh
                params = z_mesh.get_mesh_params()
                outdict = {
                    'mesh_min': (params.get('min_x'), params.get('min_y')),
                    'mesh_max': (params.get('max_x'), params.get('max_y')),
                    'z_positions': z_mesh.get_probed_matrix()
                }
                bed_mesh_params = json.dumps(outdict)
            except Exception as e:
                bed_mesh_params = f"Error reading mesh: {e}"
                self.gcode.respond_info(f"Telemetry Server Error: error reading bedmesh - {e}")
        else:
            bed_mesh_params = "NA"
        return bed_mesh_params

    # -------------------------------------------------------------------------
    # BACKGROUND THREAD (Handles Disk I/O cleanly)
    # -------------------------------------------------------------------------
    def _run_file_logger(self):
        logging.info(f"Telemetry Server: Background file logger ready. Target dir: {self.output_dir}")
        

        while True:
            # Block until data is available (meaning a print has started)
            first_line = self.data_queue.get()
            
            # If the queue contained a stray EXIT signal while idle, ignore it
            if first_line.startswith("EXIT:"):
                continue

            # Wait briefly for the main thread to populate the CSV header
            while not self.current_header and not self.is_shutdown:
                time.sleep(0.01)

            # Print has started, create a new timestamped file
            timestamp = datetime.now().strftime("%Y_%m_%d_%I_%M_%p")
            clean_gcode_name = os.path.basename(self.gcode_file_name).replace(" ", "_")
            
            if self.debug_mode:
                filename = os.path.join(self.output_dir, f"{timestamp}_DEBUG.csv")
            else:
                filename = os.path.join(self.output_dir, f"{timestamp}_{clean_gcode_name}.csv")
            
            logging.info(f"Telemetry Server: Print started! Saving logs to {filename}")
            if self.gcode_console_info:
                self.safe_respond_info(f"Telemetry Server: Print started! Saving logs to {filename}")
            
            try:
                with open(filename, "w") as f:
                    # Write metadata section safely
                    if self.current_header:
                        f.write("# --- Start of Build Metadata ---\n")
                        f.write(f'# GCODE File Name: "{self.gcode_file_name}"\n')
                        f.write(f'# Printer Config: "{self.config_data}"\n')
                        f.write("# --- Start of Build Metadata ---\n")
                        f.write(self.current_header)

                    # Write the first line of data we already pulled from the queue
                    f.write(first_line)
                    
                    # Stream all subsequent data directly to the disk
                    last_flush_time = time.time()      
                    while True:
                        line = self.data_queue.get()
                        
                        # Check for stop signal injected by _sample_timer or _trigger_exit
                        if line.startswith("EXIT:"):
                            f.write("# --- End of Build Metadata ---\n")
                            f.write(f'# Bed Mesh Params: "{self.bed_mesh_params}"\n')
                            f.write(f'# GCODE File Name: "{self.gcode_file_name}"\n')
                            f.write("# --- End of Build Metadata ---\n")
                            reason = line.split(":", 1)[1].strip() if ":" in line else "Unknown"
                            logging.info(f"Telemetry Server Background Thread: Closed log cleanly. Reason: {reason}")
                            if self.gcode_console_info:
                                self.safe_respond_info(f"Telemetry Server Background Thread: Closed log cleanly. Reason: {reason}")
                            break
                            
                        # Write data line
                        f.write(line)
                        
                        current_time = time.time()
                        if current_time - last_flush_time > self.sd_card_flush_time:
                            f.flush()
                            last_flush_time = current_time
                        
            except Exception as e:
                logging.error(f"Telemetry Server Background Thread: File writing error: {e}")
                if self.gcode_console_info:
                    self.safe_respond_info(f"Telemetry Server Background Thread: File writing error: {e}")

            # CSV is closed: compress it in its own thread so the logger is
            # immediately free for the next print
            if self.compress_logs and os.path.isfile(filename):
                zip_thread = threading.Thread(target=self._compress_log, args=([filename],))
                zip_thread.daemon = False  # let an in-progress zip finish if Klipper exits
                zip_thread.start()

    # -------------------------------------------------------------------------
    # COMPRESSION THREAD (one per finished log)
    # -------------------------------------------------------------------------
    def _compress_log(self, csv_paths):
        # One zip per print, named after the main log, holding every file for that print
        zip_path = os.path.splitext(csv_paths[0])[0] + ".zip"
        tmp_path = zip_path + ".part"
        try:
            t0 = time.time()
            # Write to a temp name first so a half-written zip is never mistaken for a good one
            with zipfile.ZipFile(tmp_path, "w", compression=zipfile.ZIP_DEFLATED, compresslevel=6) as zf:
                for csv_path in csv_paths:
                    zf.write(csv_path, arcname=os.path.basename(csv_path))
            # Verify the archive before touching the original CSVs
            with zipfile.ZipFile(tmp_path, "r") as zf:
                bad = zf.testzip()
            if bad is not None:
                raise RuntimeError(f"zip verification failed on {bad}")
            os.replace(tmp_path, zip_path)

            csv_size = sum(os.path.getsize(p) for p in csv_paths)
            zip_size = os.path.getsize(zip_path)
            if self.delete_csv_after_zip:
                for csv_path in csv_paths:
                    os.remove(csv_path)

            names = ", ".join(os.path.basename(p) for p in csv_paths)
            msg = (f"Telemetry Server: Compressed {names} -> "
                   f"{os.path.basename(zip_path)} ({csv_size/1e6:.1f} MB -> {zip_size/1e6:.1f} MB, "
                   f"{time.time()-t0:.1f} s)")
            logging.info(msg)
            if self.gcode_console_info:
                self.safe_respond_info(msg)
        except Exception as e:
            # Leave the original CSVs in place if anything went wrong
            try:
                if os.path.exists(tmp_path):
                    os.remove(tmp_path)
            except OSError:
                pass
            logging.error(f"Telemetry Server: Compression failed for {csv_paths}: {e}")
            if self.gcode_console_info:
                self.safe_respond_info(f"Telemetry Server: Compression failed for {csv_paths}: {e}")

    def safe_respond_info(self, msg):
        """Schedules a gcode console response on Klipper's main reactor thread."""
        if self.gcode and self.gcode_console_info:
            self.reactor.register_async_callback(
                lambda eventtime: self.gcode.respond_info(msg)
            )

    # def cmd_telemetry_server_begin(self):
    #     self.logging_toggle = True

    # def cmd_telemetry_server_end(self):
    #     self.logging_toggle = False
    
    # def _load_commands_init(self):
    #         """Register Custom GCODE Commands with Klipper
    #         """
    #         self.gcode = self.printer.lookup_object('gcode')
    #         self.gcode.register_command('TELEMETRY_SERVER_BEGIN', self.cmd_telemetry_server_begin)
    #         self.gcode.register_command('TELEMETRY_SERVER_END', self.cmd_telemetry_server_end)


def load_config(config):
    return TelemetryServerAuto(config)