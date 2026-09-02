# SEN5X i2c based air quality sensor support

import logging
from . import bus

SEN5X_I2C_ADDR = 0x69

SEN5X_CMD = {
    'START_MEASUREMENT':      [0x00, 0x21],
    'STOP_MEASUREMENT':       [0x01, 0x04],
    'READ_DATA_READY':        [0x02, 0x02],
    'READ_MEASURED_VALUES':   [0x03, 0xC4], # Returns Mass + Gas
    'READ_PM_VALUES':         [0x04, 0x13], # Returns Mass + Number Conc + TPS
    'DEVICE_RESET':           [0xD3, 0x04],
}

class SEN5X:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.name = config.get_name().split()[-1]
        self.reactor = self.printer.get_reactor()
        self.i2c = bus.MCU_I2C_from_config(
            config, default_addr=SEN5X_I2C_ADDR, default_speed=100000)
        self.report_time = config.getint('sen5x_report_time', 2, minval=1)
        
        # Extended data storage
        self.mass_pm = [0.] * 4   # 1.0, 2.5, 4.0, 10.0
        self.num_pm = [0.] * 5    # 0.5, 1.0, 2.5, 4.0, 10.0
        self.tps = 0.             # Typical Particle Size
        self.temp = 9.
        self.humidity = 0.
        self.voc = 0.
        self.nox = 0.

        self.sample_timer = self.reactor.register_timer(self._sample_sen5x)
        self.printer.add_object("sen5x " + self.name, self)
        self._load_commands_init()
        # self.gcode = self.printer.lookup_object('gcode')
        self.printer.register_event_handler("klippy:connect", self.handle_connect)


    def handle_connect(self):
        self._init_sen5x()
        self.reactor.update_timer(self.sample_timer, self.reactor.NOW)

    def _init_sen5x(self):
        # serial_number = self.i2c.i2c_read([0xD033], 48)
        # serial_number = self.i2c.i2c_read([0xD1, 0x00], 2)
        # self.gcode.respond_info(f"Serial_Number: {serial_number}")
        self.reactor.pause(self.reactor.monotonic() + 0.2) # Matches delay(200)
        self.i2c.i2c_write(SEN5X_CMD['DEVICE_RESET'])
        self.reactor.pause(self.reactor.monotonic() + 0.2) # Matches delay(200)
        self.i2c.i2c_write(SEN5X_CMD['START_MEASUREMENT'])
        self.reactor.pause(self.reactor.monotonic() + 0.05) # Matches delay(50)

    def _sample_sen5x(self, eventtime):
        try:
            # Check data ready (returns padding, ready_flag, crc)
            res = self.read_reg(SEN5X_CMD['READ_DATA_READY'], 3)
            if not res[1]: 
                return eventtime + 1.0

            # 1. Read Gas/Env Data (Command 0x03C4)
            res_gas = self.read_reg(SEN5X_CMD['READ_MEASURED_VALUES'], 24)
            d_gas = res_gas

            def get_val(buf, idx, scale=10.0, signed=False):
                base = idx * 3 # Skip CRC (every 3rd byte)
                val = (buf[base] << 8) | buf[base+1]
                
                if signed:
                    if val == 0x7FFF: return 0.0 # INT_INVALID
                    if val > 32767: val -= 65536
                else:
                    if val == 0xFFFF: return 0.0 # UINT_INVALID

                return val / scale

            # Parse Signed Values (Indices 4,5,6,7 in 0x03C4 buffer)
            self.humidity = get_val(d_gas, 4, 100.0, True)
            self.temp = get_val(d_gas, 5, 200.0, True)
            self.voc = get_val(d_gas, 6, 10.0, True)
            self.nox = get_val(d_gas, 7, 10.0, True)

            # 2. Read PM Data (Command 0x0413)
            self.i2c.i2c_write(SEN5X_CMD['READ_PM_VALUES'])
            self.reactor.pause(self.reactor.monotonic() + 0.05) # Matches delay(50)
            res_pm = self.i2c.i2c_read([], 30)
            d_pm = bytearray(res_pm['response'])

            # Mass concentrations (Indices 0-3)
            for i in range(4):
                self.mass_pm[i] = get_val(d_pm, i, 10.0)
            
            # Number concentrations (Indices 4-8)
            for i in range(5):
                self.num_pm[i] = get_val(d_pm, i + 4, 10.0)
            
            # Typical Particle Size (Index 9)
            self.tps = get_val(d_pm, 9, 1000.0)

            # 3. Log all data points
            # self.gcode.respond_info("SEN5X %s: Temp=%.2f Hum=%.2f VOC=%.1f NOx=%.1f TPS=%.3f | "
            #     "Mass(1/2.5/4/10): %.1f/%.1f/%.1f/%.1f | "
            #     "Count(0.5/1/2.5/4/10): %.1f/%.1f/%.1f/%.1f/%.1f" % (
            #         self.name, self.temp, self.humidity, self.voc, self.nox, self.tps,
            #         self.mass_pm[0], self.mass_pm[1], self.mass_pm[2], self.mass_pm[3],
            #         self.num_pm[0], self.num_pm[1], self.num_pm[2], self.num_pm[3], self.num_pm[4]
            #     )
            # )

            # self.gcode.respond_info(f"Temp: {self.temp:.10f}")
            # serial_number = self.read_reg([0xD1, 0x00], 2)
            # self.gcode.respond_info(f"Serial_Number: {serial_number}")
            # logging.debug(
            #     "SEN5X %s: Temp=%.2f Hum=%.2f VOC=%.1f NOx=%.1f TPS=%.3f | "
            #     "Mass(1/2.5/4/10): %.1f/%.1f/%.1f/%.1f | "
            #     "Count(0.5/1/2.5/4/10): %.1f/%.1f/%.1f/%.1f/%.1f" % (
            #         self.name, self.temp, self.humidity, self.voc, self.nox, self.tps,
            #         self.mass_pm[0], self.mass_pm[1], self.mass_pm[2], self.mass_pm[3],
            #         self.num_pm[0], self.num_pm[1], self.num_pm[2], self.num_pm[3], self.num_pm[4]
            #     )
            # )

        except Exception:
            # logging.exception("sen5x: Error reading data")
            
            return self.reactor.NEVER
        # serial_number = self.read_reg([0xD1, 0x00], 2)
        # self._read_serial_num()
        return eventtime + self.report_time

    def get_status(self, eventtime):
        return {
            'temperature': round(self.temp, 2),
            'humidity': round(self.humidity, 2),
            'voc_index': round(self.voc, 1),
            'nox_index': round(self.nox, 1), #
            'typical_particle_size': round(self.tps, 3),
            
            # Mass Concentrations
            'mass_pm1_0': round(self.mass_pm[0], 1), #
            'mass_pm2_5': round(self.mass_pm[1], 1), #
            'mass_pm4_0': round(self.mass_pm[2], 1), #
            'mass_pm10_0': round(self.mass_pm[3], 1), #
            
            # Number Concentrations
            'count_pm0_5': round(self.num_pm[0], 1),
            'count_pm1_0': round(self.num_pm[1], 1),
            'count_pm2_5': round(self.num_pm[2], 1),
            'count_pm4_0': round(self.num_pm[3], 1),
            'count_pm10_0': round(self.num_pm[4], 1),
        }
    
    def read_reg(self, reg, length, delay=0.05):
            self.i2c.i2c_write(reg)
            self.reactor.pause(self.reactor.monotonic() + delay)
            params = self.i2c.i2c_read([], length)
            return params['response']


    def _read_serial_num(self):
        self.i2c.i2c_write([0xD0, 0x33])
        self.reactor.pause(self.reactor.monotonic() + 0.05)
        serial_number = self.i2c.i2c_read([], 48)
        raw_data = bytearray(serial_number['response'])
        serial_bytes = bytearray()
        # Iterate over the data in chunks of 3 (Data, Data, CRC)
        for i in range(0, len(raw_data), 3):
            # Append the first two data bytes, skip the third (CRC)
            serial_bytes.append(raw_data[i])     # MSB
            serial_bytes.append(raw_data[i+1])   # LSB
            
        # Convert to string and strip null terminators
        try:
            # Decode ASCII and remove trailing null bytes (0x00)
            serial_str = serial_bytes.decode('ascii').rstrip('\x00')
            self.gcode.respond_info(f"SEN5x Serial Number: {serial_str}")
        except UnicodeDecodeError:
            self.gcode.respond_info(f"SEN5x Error: Could not decode serial data: {serial_bytes.hex()}")


    def cmd_return_sensor_data(self, gcmd):
        self.gcode.respond_info("SEN5X %s: Temp=%.2f Hum=%.2f VOC=%.1f NOx=%.1f TPS=%.3f | "
            "Mass(1/2.5/4/10): %.1f/%.1f/%.1f/%.1f | "
            "Count(0.5/1/2.5/4/10): %.1f/%.1f/%.1f/%.1f/%.1f" % (
                self.name, self.temp, self.humidity, self.voc, self.nox, self.tps,
                self.mass_pm[0], self.mass_pm[1], self.mass_pm[2], self.mass_pm[3],
                self.num_pm[0], self.num_pm[1], self.num_pm[2], self.num_pm[3], self.num_pm[4]
            )
        )


    def _load_commands_init(self):
        """Register Custom GCODE Commands with Klipper
        """
        self.gcode = self.printer.lookup_object('gcode')
        self.gcode.register_command('QUERY_PARTICLE_SENSOR', self.cmd_return_sensor_data)

def load_config_prefix(config):
    return SEN5X(config)