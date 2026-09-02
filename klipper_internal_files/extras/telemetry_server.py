# Telemetry Server for Klipper

import os
import socket
import threading
import queue
import logging
import time
import traceback
import numpy as np

class TelemetryServer:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        
        self.sample_rate = config.getfloat("sample_rate", 50.0, minval=1.0)
        self.interval = 1.0 / self.sample_rate
        self.socket_path = config.get("socket_path", "/tmp/klipper_telemetry.sock")
        
        # Custom Module Lookup
        self.power_sensor_name = config.get("power_sensor_name", None)
        self.power_sensor = None
        
        self.width_sensor_name = config.get("width_sensor_name", None)
        self.debug_mode = config.getboolean("debug_mode", False)
        self.fan_tracking = config.getboolean("fan_tracking", False)
        self.temp_fan_tracking = config.getboolean("temp_fan_tracking", False)

        self.width_sensor = None



        self.env_sensor = None
        
        self.data_queue = queue.Queue(maxsize=50) 
        self.client_connected = False
        self.is_shutdown = False
        
        self.current_header = ""
        
        # Object placeholders
        self.print_stats = None
        self.toolhead = None
        self.motion_report = None
        self.extruder = None
        self.heater_bed = None
        self.steppers = []
        
        
        # Start the background socket server thread
        self.server_thread = threading.Thread(target=self._run_socket_server)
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
        
        self.env_sensor = self.printer.lookup_object("sen5x sen5x", default=None)

        # Lookup the custom sensors if a name was provided in the config
        if self.power_sensor_name:
            self.power_sensor = self.printer.lookup_object(self.power_sensor_name, default=None)
            
        if self.width_sensor_name:
            self.width_sensor = self.printer.lookup_object(self.width_sensor_name, default=None)

        if self.fan_tracking:
            self.part_fan = self.printer.lookup_object("fan", default=None)
            self.nozzle_fan = self.printer.lookup_object("heater_fan nozzle_cooling_fan", default=None)

        if self.temp_fan_tracking:
            self.temp_fan = self.printer.lookup_object("temperature_fan nozzle_cooling_fan", default=None)
        
        if self.toolhead:
            self.steppers = self.toolhead.get_kinematics().get_steppers()

        

        # For Load Cell Collector style data logging, Probably not the way to do this efficiently.
        # if self.load_cell_probe:
        #     # Initialize Load Cell Collector Class
        #     self.load_cell_collector = self.load_cell_probe._load_cell.get_collector()
        #     # Begin Load Cell Data Collection
        #     self.load_cell_collector.start_collecting()

            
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
        if self.is_shutdown:
            return 0.0
            
        if not self.client_connected or not self.print_stats:
            return eventtime + 1.0

        if self.debug_mode:
            pass
        else:
            state = self.print_stats.state
            if state not in ["printing", "paused"]:
                return eventtime + 1.0
        

        try:
            # ---------------------------------------------------------
            # DATA COLLECTION DICTIONARY 
            # (Adding new sensors here automatically updates the client)
            # ---------------------------------------------------------
            data = {}
            data["timestamp"] = f"{eventtime:.5f}"
            data["timestamp_2"] = f"{time_start}"
            data["gcode_file"] = f"{self.print_stats.get_status(eventtime).get('filename', 'NA')}"
            data["m117_command"] = f"{self.display_status.get_status(eventtime).get('message', 'NA')}"


            # 1. Cartesian position
            if self.motion_report:
                pos = self.motion_report.get_status(eventtime).get("live_position", [0.0, 0.0, 0.0, 0.0])
                # vel = self.motion_report.get_status(eventtime).get("live_velocity", [0.0, 0.0, 0.0])
                # vel.append(self.motion_report.get_status(eventtime).get("live_extruder_velocity", [0.0]))
            
            else:
                pos = [0.0, 0.0, 0.0, 0.0]
                vel = [0.0, 0.0, 0.0, 0.0]
            
            data["x_mot_pos"] = f"{pos[0]:.5f}"
            data["y_mot_pos"] = f"{pos[1]:.5f}"
            data["z_mot_pos"] = f"{pos[2]:.5f}"
            data["e_mot_pos"] = f"{pos[3]:.5f}"

            # data["x_vel"] = f"{vel[0]:.5f}"
            # data["y_vel"] = f"{vel[1]:.5f}"
            # data["z_vel"] = f"{vel[2]:.5f}"
            # data["e_vel"] = f"{vel[3]:.5f}"
        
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

            # Commenting out as this is redundant to above
            # step_mcu_pos = [0.0, 0.0, 0.0]
            # for i in range(min(3, len(self.steppers))):
            #     step_mcu_pos[i] = self.steppers[i].get_mcu_position()
                
            # data["stepper_mcu_0"] = f"{step_mcu_pos[0]:.0f}"
            # data["stepper_mcu_1"] = f"{step_mcu_pos[1]:.0f}"
            # data["stepper_mcu_2"] = f"{step_mcu_pos[2]:.0f}"
            # # data["stepper_3"] = self.extruder_stepper.find_past_position(eventtime) # This was causing errors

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
                bed_temp_last = self.heater_bed.heater.smoothed_temp
                bed_temp_smoothed = self.heater_bed.heater.smoothed_temp
                bed_temp_target = self.heater_bed.heater.smoothed_temp
                bed_temp_last_time = self.heater_bed.heater.last_temp_time
                data["bed_temp_last_time"] = f"{bed_temp_last_time:.6f}"
                data["bed_temp_last"] = f"{bed_temp_last:.4f}"
                data["bed_temp_smoothed"] = f"{bed_temp_smoothed:.4f}"
                data["bed_temp_target"] = f"{bed_temp_target:.4f}"






            # --- Fan Stats ---

            if self.temp_fan_tracking:
                if self.temp_fan:
                    temp_fan_status = self.temp_fan.get_status(eventtime)
                errorstate = "NA"
                data['temp_fan_rpm']    = f"{temp_fan_status.get('rpm', errorstate)}"
                data['temp_fan_pwr']    = f"{temp_fan_status.get('speed', errorstate)}"

            
            if self.fan_tracking:
                if self.nozzle_fan:
                    nozzle_fan_status = self.nozzle_fan.get_status(eventtime)
                if self.part_fan:
                    part_fan_status = self.part_fan.get_status(eventtime)
                errorstate = "NA"
                data['nozzle_fan_rpm']  = f"{nozzle_fan_status.get('rpm', errorstate):.2f}"
                data['nozzle_fan_pwr']  = f"{nozzle_fan_status.get('speed', errorstate):.5f}"
                data['part_fan_rpm']    = f"{part_fan_status.get('rpm', errorstate):.2f}"
                data['part_fan_pwr']    = f"{part_fan_status.get('speed', errorstate):.5f}"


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
                    
                raw_load_cell_buffer = self.load_cell_probe._load_cell._telemetry_buffer
                load_cell_status = self.load_cell_probe._load_cell.get_status(eventtime)
                
                # Create a working copy for filtering
                load_cell_buffer = raw_load_cell_buffer

                # Check for repeat values and strip them using the time column (index 0)
                if getattr(self, "load_cell_buffer_old", None) is not None and len(self.load_cell_buffer_old) > 0 and load_cell_buffer:
                    # Get the last timestamp from the previous buffer
                    last_time = self.load_cell_buffer_old[-1][0]
                    # Keep only rows where the time is strictly greater than the last recorded time
                    load_cell_buffer = [row for row in load_cell_buffer if row[0] > last_time]

                # Only process if we have new data after filtering
                if load_cell_buffer:
                    data["load_cell_buffer"] = f'"{load_cell_buffer}"'
                    
                    # Convert the filtered buffer to a numpy array
                    load_cell_buffer_np = np.array(load_cell_buffer)
                    
                    # Calculate mean on grams (column 1)
                    load_cell_force = np.mean(load_cell_buffer_np[:, 1])
                    data["load_cell_force_g_avg"] = f"{load_cell_force}"
                else:
                    # Triggers if the buffer is None OR if all data was filtered out as overlapping
                    data["load_cell_buffer"] = f'"err"'
                    data["load_cell_force_g_avg"] = f"err"
                    
                # Update the old buffer using the RAW telemetry so the next cycle has the latest timestamps to check against
                if raw_load_cell_buffer:
                    self.load_cell_buffer_old = raw_load_cell_buffer

                data["load_cell_calibrated"] = f"{load_cell_status.get('is_calibrated', error_state)}"
                data["load_cell_counts_per_g"] = f"{load_cell_status.get('counts_per_gram', error_state)}"
                data["load_cell_reference_tare_counts"] = f"{load_cell_status.get('reference_tare_counts', error_state)}"
                data["load_cell_tare_counts"] = f"{load_cell_status.get('tare_counts', error_state)}"

            

            time_end = time.time()
            data["data_acquisition_time"] = f"{time_end-time_start}"
            # ---------------------------------------------------------
            # Automatically generate header and payload string
            # ---------------------------------------------------------
            # Update the global header so the socket server knows the columns
            self.current_header = ",".join(data.keys()) + "\n"
            
            # Combine the values into our CSV payload
            data_str = ",".join(data.values()) + "\n"
            self.data_queue.put_nowait(data_str)

            
        except queue.Full:
            pass 
        except Exception as e:
            logging.error(f"Telemetry loop error: {e} extended_info: {traceback.format_exc()}")
            # logging.error(f"Telemetry loop error: {e} extended_info:")

        return eventtime + self.interval

    # -------------------------------------------------------------------------
    # BACKGROUND THREAD
    # -------------------------------------------------------------------------
    def _run_socket_server(self):
        if os.path.exists(self.socket_path):
            os.remove(self.socket_path)
            
        server = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        server.bind(self.socket_path)
        server.listen(1)
        logging.info(f"Telemetry Server listening on {self.socket_path}")

        while True:
            conn, addr = server.accept()
            self.client_connected = True
            self.is_shutdown = False
            logging.info("Telemetry Server: Logger client connected.")
            
            while not self.data_queue.empty():
                self.data_queue.get()

            # Wait briefly for the 50Hz timer to generate the first header
            while not self.current_header and not self.is_shutdown:
                time.sleep(0.01)

            # INJECT THE DYNAMIC CSV HEADER!
            if self.current_header:
                conn.sendall(self.current_header.encode('utf-8'))

            try:
                while True:
                    data = self.data_queue.get()
                    conn.sendall(data.encode('utf-8'))
                    
                    if data.startswith("EXIT:"):
                        break
            except (BrokenPipeError, ConnectionResetError):
                logging.info("Telemetry Server: Logger client disconnected.")
            finally:
                self.client_connected = False
                conn.close()

def load_config(config):
    return TelemetryServer(config)