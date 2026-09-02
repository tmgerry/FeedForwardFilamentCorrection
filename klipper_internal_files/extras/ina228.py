# Support for Adafruit INA228 I2C Power Monitor
# Based on the Adafruit CircuitPython INA228 Library
#
# This file may be distributed under the terms of the GNU GPLv3 license.

import logging
from . import bus

INA228_I2C_ADDR = 0x40

# Register Definitions
REG_CONFIG = 0x00
REG_ADC_CONFIG = 0x01
REG_SHUNT_CAL = 0x02
REG_SHUNT_TEMPCO = 0x03
REG_VSHUNT = 0x04
REG_VBUS = 0x05
REG_DIETEMP = 0x06
REG_CURRENT = 0x07
REG_POWER = 0x08
REG_ENERGY = 0x09
REG_CHARGE = 0x0A
REG_DIAG_ALRT = 0x0B
REG_SOVL = 0x0C
REG_SUVL = 0x0D
REG_BOVL = 0x0E
REG_BUVL = 0x0F
REG_TEMP_LIMIT = 0x10
REG_PWR_LIMIT = 0x11
REG_MANUFACTURER_ID = 0x3E
REG_DEVICE_ID = 0x3F

class INA228:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.name = config.get_name().split()[-1]
        self.reactor = self.printer.get_reactor()
        self.gcode = self.printer.lookup_object('gcode')
        
        # Initialize I2C bus
        self.i2c = bus.MCU_I2C_from_config(
            config, default_addr=INA228_I2C_ADDR, default_speed=100000)
            
        # Core Configurations (Matched to Adafruit Example)
        self.report_time = config.getfloat('report_time', 0.02, minval=0.02)
        self.shunt_resistor = config.getfloat('shunt_resistor', 0.015, minval=0.0) # 15mOhm
        self.max_current = config.getfloat('max_current', 10.0, minval=0.0)        # 10A Max
        self.adc_range = config.getint('adc_range', 0, minval=0, maxval=1)         # 0 = 163.84mV
        
        # ADC Configuration (Matched to Adafruit Example)
        self.avg_count = config.getint('averaging_count', 2, minval=0, maxval=7) # 2 = 16 averages
        self.vbus_ct = config.getint('vbus_conv_time', 5, minval=0, maxval=7)    # 2 = 150us
        self.vsh_ct = config.getint('shunt_conv_time', 5, minval=0, maxval=7)    # 3 = 280us
        self.vt_ct = config.getint('temp_conv_time', 5, minval=0, maxval=7)      # 5 = 1052us (Default)
        self.mode = config.getint('mode', 15, minval=0, maxval=15)               # 15 = Continuous All
        
        # Optional Alert Limits
        self.bus_ovl = config.getfloat('alert_bus_overvoltage', None)
        self.bus_uvl = config.getfloat('alert_bus_undervoltage', None)
        self.shunt_ovl = config.getfloat('alert_shunt_overvoltage', None)
        self.shunt_uvl = config.getfloat('alert_shunt_undervoltage', None)
        self.temp_limit = config.getfloat('alert_temp_limit', None)
        self.power_limit = config.getfloat('alert_power_limit', None)

        # Mathematical LSB Scaling Variables
        self.current_lsb = self.max_current / 524288.0
        self.shunt_cal = int(13107.2 * 1e6 * self.current_lsb * self.shunt_resistor)
        
        self.temp_lsb = 7.8125 / 1000.0  # Celsius
        self.vbus_lsb = 195.3125 / 1000000.0 # Volts
        self.vshunt_lsb = (312.5 if self.adc_range == 0 else 78.125) / 1000000000.0 # Volts
        self.power_lsb = self.current_lsb * 3.2 # Watts
        self.energy_lsb = self.power_lsb * 16.0 # Joules
        self.charge_lsb = self.current_lsb # Coulombs
        
        # Internal sensor state output
        self.state = {
            'voltage': 0.0,
            'current': 0.0,
            'power': 0.0,
            'temperature': 0.0,
            'shunt_voltage': 0.0,
            'energy': 0.0,
            'charge': 0.0
        }
        
        self.timer = self.reactor.register_timer(self._report_status)
        self.printer.register_event_handler("klippy:connect", self.handle_connect)
        
        # Register custom GCode Commands for the INA228
        self.gcode.register_mux_command(
            "INA228_RESET_ACCUMULATORS", "SENSOR", self.name,
            self.cmd_INA228_RESET_ACCUMULATORS,
            desc="Reset energy and charge accumulators on INA228")
            
        self.gcode.register_mux_command(
            "GETPOWERSTATUS", "SENSOR", self.name,
            self.cmd_INA228_REPORT_STATUS,
            desc="Report current status of INA228 sensor to console")

        self.gcode.register_mux_command(
            "GETPOWERID", "SENSOR", self.name,
            self.cmd_INA228_GET_ID,
            desc="Read Manufacturer and Device ID from INA228")

    def handle_connect(self):
        self._init_sensor()
        self.reactor.update_timer(self.timer, self.reactor.NOW)
        
    def _init_sensor(self):
        # 1. Reset the device (Bit 15)
        self._write_reg16(REG_CONFIG, 0x8000)
        
        # 2. Configure ADCRANGE (Bit 4)
        config_val = (self.adc_range << 4)
        self._write_reg16(REG_CONFIG, config_val)
        
        # 3. ADC Configuration setup 
        adc_config = (self.mode << 12) | (self.vbus_ct << 9) | (self.vsh_ct << 6) | (self.vt_ct << 3) | self.avg_count
        self._write_reg16(REG_ADC_CONFIG, adc_config)
        
        # 4. Calibration (Mandatory for Power, Current, Charge and Energy calculations)
        self._write_reg16(REG_SHUNT_CAL, self.shunt_cal)
        
        # 5. Apply Optional Alert Thresholds
        if self.bus_ovl is not None:
            self._write_reg16(REG_BOVL, int(self.bus_ovl / 0.003125))
        if self.bus_uvl is not None:
            self._write_reg16(REG_BUVL, int(self.bus_uvl / 0.003125))
        if self.shunt_ovl is not None:
            lsb = 5e-6 if self.adc_range == 0 else 1.25e-6
            self._write_reg16(REG_SOVL, int(self.shunt_ovl / lsb) & 0xFFFF)
        if self.shunt_uvl is not None:
            lsb = 5e-6 if self.adc_range == 0 else 1.25e-6
            self._write_reg16(REG_SUVL, int(self.shunt_uvl / lsb) & 0xFFFF)
        if self.temp_limit is not None:
            self._write_reg16(REG_TEMP_LIMIT, int(self.temp_limit / self.temp_lsb) & 0xFFFF)
        if self.power_limit is not None:
            self._write_reg16(REG_PWR_LIMIT, int(self.power_limit / (256 * self.power_lsb)))

    # --- Hardware I2C Abstraction Handlers ---
    def _read_reg16(self, reg):
        res = self.i2c.i2c_read([reg], 2)
        params = bytearray(res['response'])
        return (params[0] << 8) | params[1]

    def _read_reg16_signed(self, reg):
        val = self._read_reg16(reg)
        if val & 0x8000:
            val -= 0x10000
        return val

    def _read_reg24(self, reg):
        res = self.i2c.i2c_read([reg], 3)
        params = bytearray(res['response'])
        return (params[0] << 16) | (params[1] << 8) | params[2]
        
    def _read_reg24_data_unsigned(self, reg):
        # 20-bit data in a 24-bit register, shifted by 4
        return self._read_reg24(reg) >> 4

    def _read_reg24_data_signed(self, reg):
        # 20-bit two's complement data in a 24-bit register, shifted by 4
        val = self._read_reg24(reg) >> 4
        if val & 0x80000:
            val -= 0x100000
        return val

    def _read_reg40(self, reg):
        res = self.i2c.i2c_read([reg], 5)
        params = bytearray(res['response'])
        return (params[0] << 32) | (params[1] << 24) | (params[2] << 16) | (params[3] << 8) | params[4]

    def _write_reg16(self, reg, val):
        data = [reg, (val >> 8) & 0xFF, val & 0xFF]
        self.i2c.i2c_write(data)

    def _report_status(self, eventtime):
        try:
            vbus = self._read_reg24_data_unsigned(REG_VBUS) * self.vbus_lsb
            vshunt = self._read_reg24_data_signed(REG_VSHUNT) * self.vshunt_lsb
            current = self._read_reg24_data_signed(REG_CURRENT) * self.current_lsb
            
            # Power uses the complete 24 bits
            power = self._read_reg24(REG_POWER) * self.power_lsb
            
            temp = self._read_reg16_signed(REG_DIETEMP) * self.temp_lsb
            energy = self._read_reg40(REG_ENERGY) * self.energy_lsb
            charge = self._read_reg40(REG_CHARGE) * self.charge_lsb
            
            self.state = {
                'voltage': vbus,
                'shunt_voltage': vshunt,
                'current': current,
                'power': power,
                'temperature': temp,
                'energy': energy,
                'charge': charge
            }
        except Exception as e:
            logging.error(f"INA228 read error: {e}")
            
        return eventtime + self.report_time

    def get_status(self, eventtime):
        return self.state
        
    def cmd_INA228_RESET_ACCUMULATORS(self, gcmd):
        try:
            config_val = self._read_reg16(REG_CONFIG)
            config_val |= (1 << 14) # Set the RSTACC bit
            self._write_reg16(REG_CONFIG, config_val)
            gcmd.respond_info(f"INA228 {self.name}: Accumulators reset.")
        except Exception as e:
            gcmd.respond_info(f"INA228 {self.name} error resetting accumulators: {e}")

    def cmd_INA228_REPORT_STATUS(self, gcmd):
        try:
            # Format the output from the tracked state dictionary
            msg = (
                f"--- INA228 '{self.name}' Status ---\n"
                f"Voltage: {self.state['voltage']:.3f} V\n"
                f"Current: {self.state['current']:.3f} A\n"
                f"Power: {self.state['power']:.3f} W\n"
                f"Shunt Voltage: {self.state['shunt_voltage'] * 1000:.3f} mV\n"
                f"Die Temp: {self.state['temperature']:.2f} C\n"
                f"Energy: {self.state['energy']:.3f} J\n"
                f"Charge: {self.state['charge']:.3f} C"
            )
            gcmd.respond_info(msg)
        except Exception as e:
            gcmd.respond_info(f"INA228 {self.name} error reporting status: {e}")

    def cmd_INA228_GET_ID(self, gcmd):
        try:
            # Read the 16-bit registers
            mfg_id = self._read_reg16(REG_MANUFACTURER_ID)
            dev_id = self._read_reg16(REG_DEVICE_ID)
            
            # The top 12 bits are the Device ID, the bottom 4 bits are the revision
            device = dev_id >> 4
            revision = dev_id & 0x0F
            
            msg = (
                f"--- INA228 '{self.name}' Hardware Info ---\n"
                f"Manufacturer ID: 0x{mfg_id:04X}\n"
                f"Device ID: 0x{device:03X} (Raw Register: 0x{dev_id:04X})\n"
                f"Silicon Revision: {revision}"
            )
            gcmd.respond_info(msg)
        except Exception as e:
            gcmd.respond_info(f"INA228 {self.name} error reading IDs: {e}")

def load_config_prefix(config):
    return INA228(config)