# Allegro MicroSystems ACS37800 power monitor IC I2C driver
# Translated from SparkFun C++ Library to Klipper

import logging
from . import bus

ACS37800_I2C_ADDR = 0x60

# Register Definitions
REG_EEPROM_0F = 0x0F
REG_SHADOW_1F = 0x1F

REG_VOLATILE_20 = 0x20
REG_VOLATILE_21 = 0x21
REG_VOLATILE_22 = 0x22
REG_VOLATILE_2A = 0x2A
REG_VOLATILE_2C = 0x2C
REG_VOLATILE_2D = 0x2D
REG_VOLATILE_2F = 0x2F

# Customer Access Code for writing to shadow/EEPROM
CUSTOMER_ACCESS_CODE = 0x4F70656E

class acs37800:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.name = config.get_name().split()[-1]
        self.reactor = self.printer.get_reactor()
        
        # Initialize I2C bus
        self.i2c = bus.MCU_I2C_from_config(
            config, default_addr=ACS37800_I2C_ADDR, default_speed=100000)
        self.report_time = config.getfloat('report_time', 1.0, minval=0.1)
        
        # Hardware calibration configuration
        self.sense_res = config.getfloat('sense_resistor', 8200.0)
        self.divider_res = config.getfloat('divider_resistor', 2000000.0)
        self.current_range = config.getfloat('current_range', 30.0)

        # Optional Sensor Configuration
        self.samples = config.getint('samples', None, minval=0, maxval=1023)
        self.bypass_n_en = config.getboolean('bypass_n_enable', None)

        # Pre-calculate multipliers
        self.res_multiplier = (self.divider_res + self.sense_res) / self.sense_res
        self.lsb_per_mw = 3.08 * (30.0 / self.current_range)
        self.lsb_per_mvar = 6.15 * (30.0 / self.current_range)
        self.lsb_per_mva = 6.15 * (30.0 / self.current_range)

        # Extended data storage
        self.vrms = 0.0
        self.irms = 0.0
        self.pactive = 0.0
        self.preactive = 0.0
        self.papparent = 0.0
        self.pfactor = 0.0
        self.posangle = False
        self.pospf = False
        self.vinst = 0.0
        self.iinst = 0.0
        self.pinst = 0.0
        
        # Error Flags
        self.err_vzerocrossout = False
        self.err_faultout = False
        self.err_faultlatched = False
        self.err_overvoltage = False
        self.err_undervoltage = False

        self.sample_timer = self.reactor.register_timer(self._sample_sensor)
        self.printer.add_object("acs37800 " + self.name, self)
        self._load_commands_init()
        self.printer.register_event_handler("klippy:connect", self.handle_connect)

    def handle_connect(self):
        self._init_sensor()
        self.reactor.update_timer(self.sample_timer, self.reactor.NOW)

    def _init_sensor(self):
        try:
            _ = self._read_reg32(REG_VOLATILE_20)
        except Exception:
            logging.exception("acs37800: Failed to communicate with sensor during initialization")
            raise self.printer.command_error(
                "acs37800: I2C connection failed. Check wiring and I2C address."
            )

        if self.samples is not None or self.bypass_n_en is not None:
            self._configure_sensor()

    def _configure_sensor(self):
        try:
            self._write_reg32(REG_VOLATILE_2F, CUSTOMER_ACCESS_CODE)
            val_1f = self._read_reg32(REG_SHADOW_1F)

            if self.bypass_n_en is not None:
                val_1f &= ~(1 << 24)
                if self.bypass_n_en:
                    val_1f |= (1 << 24)

            if self.samples is not None:
                val_1f &= ~(0x3FF << 14)
                val_1f |= ((self.samples & 0x3FF) << 14)

            self._write_reg32(REG_SHADOW_1F, val_1f)
            self._write_reg32(REG_VOLATILE_2F, 0)
            self.reactor.pause(self.reactor.monotonic() + 0.1)
        except Exception:
            logging.exception("acs37800: Failed to write configuration to shadow registers")

    def _to_signed_16(self, val):
        return val - 65536 if val > 32767 else val

    def _read_reg32(self, reg, delay=0.05):
        self.i2c.i2c_write([reg])
        self.reactor.pause(self.reactor.monotonic() + delay)
        params = self.i2c.i2c_read([], 4)
        res = bytearray(params['response'])
        if len(res) == 4:
            return res[0] | (res[1] << 8) | (res[2] << 16) | (res[3] << 24)
        return 0

    def _write_reg32(self, reg, val, delay=0.05):
        data = [reg, val & 0xFF, (val >> 8) & 0xFF, (val >> 16) & 0xFF, (val >> 24) & 0xFF]
        self.i2c.i2c_write(data)
        self.reactor.pause(self.reactor.monotonic() + delay)

    def _sample_sensor(self, eventtime):
        try:
            # 1. VRMS and IRMS (0x20)
            val_20 = self._read_reg32(REG_VOLATILE_20)
            self.vrms = ((val_20 & 0xFFFF) / 55000.0) * 250.0 / 1000.0 * self.res_multiplier
            self.irms = (self._to_signed_16((val_20 >> 16) & 0xFFFF) / 55000.0) * self.current_range

            # 2. Active/Reactive Power (0x21)
            val_21 = self._read_reg32(REG_VOLATILE_21)
            self.pactive = (self._to_signed_16(val_21 & 0xFFFF) / self.lsb_per_mw) * self.res_multiplier / 1000.0
            self.preactive = (((val_21 >> 16) & 0xFFFF) / self.lsb_per_mvar) * self.res_multiplier / 1000.0

            # 3. Apparent Power, PF, and Angles (0x22)
            val_22 = self._read_reg32(REG_VOLATILE_22)
            self.papparent = ((val_22 & 0xFFFF) / self.lsb_per_mva) * self.res_multiplier / 1000.0
            self.pfactor = self._to_signed_16(((val_22 >> 16) & 0x7FF) << 5) / 32768.0
            self.posangle = bool((val_22 >> 27) & 0x1)
            self.pospf = bool((val_22 >> 28) & 0x1)

            # 4. Instantaneous V & I (0x2A)
            val_2a = self._read_reg32(REG_VOLATILE_2A)
            self.vinst = (self._to_signed_16(val_2a & 0xFFFF) / 27500.0) * 250.0 / 1000.0 * self.res_multiplier
            self.iinst = (self._to_signed_16((val_2a >> 16) & 0xFFFF) / 27500.0) * self.current_range

            # 5. Instantaneous Power (0x2C)
            val_2c = self._read_reg32(REG_VOLATILE_2C)
            self.pinst = (self._to_signed_16(val_2c & 0xFFFF) / self.lsb_per_mw) * self.res_multiplier / 1000.0

            # 6. Error Flags (0x2D)
            val_2d = self._read_reg32(REG_VOLATILE_2D)
            self.err_vzerocrossout = bool(val_2d & 0x1)
            self.err_faultout = bool((val_2d >> 1) & 0x1)
            self.err_faultlatched = bool((val_2d >> 2) & 0x1)
            self.err_overvoltage = bool((val_2d >> 3) & 0x1)
            self.err_undervoltage = bool((val_2d >> 4) & 0x1)

        except Exception:
            return eventtime + 2.0 

        return eventtime + self.report_time

    def get_status(self, eventtime):
        return {
            'voltage_rms': round(self.vrms, 3),
            'current_rms': round(self.irms, 3),
            'power_active': round(self.pactive, 3),
            'power_reactive': round(self.preactive, 3),
            'power_apparent': round(self.papparent, 3),
            'power_factor': round(self.pfactor, 3),
            'pos_angle': self.posangle,
            'pos_pf': self.pospf,
            'voltage_inst': round(self.vinst, 3),
            'current_inst': round(self.iinst, 3),
            'power_inst': round(self.pinst, 3),
            'error_flags': {
                'vzerocrossout': self.err_vzerocrossout,
                'faultout': self.err_faultout,
                'faultlatched': self.err_faultlatched,
                'overvoltage': self.err_overvoltage,
                'undervoltage': self.err_undervoltage
            }
        }

    def cmd_return_sensor_data(self, gcmd):
        msg = (
            "ACS37800 {name}:\n"
            "  VRMS: {vrms:.2f}V | IRMS: {irms:.2f}A\n"
            "  Active: {pactive:.2f}W | Reactive: {preactive:.2f}VAR | Apparent: {papparent:.2f}VA\n"
            "  PF: {pf:.2f} (Pos Angle: {posangle}, Pos PF: {pospf})\n"
            "  Inst: V={vinst:.2f}V I={iinst:.2f}A P={pinst:.2f}W\n"
            "  Errors: Fault={fault} OV={ov} UV={uv}"
        ).format(
            name=self.name,
            vrms=self.vrms, irms=self.irms,
            pactive=self.pactive, preactive=self.preactive, papparent=self.papparent,
            pf=self.pfactor, posangle=self.posangle, pospf=self.pospf,
            vinst=self.vinst, iinst=self.iinst, pinst=self.pinst,
            fault=self.err_faultout, ov=self.err_overvoltage, uv=self.err_undervoltage
        )
        self.gcode.respond_info(msg)

    def cmd_set_i2c_address(self, gcmd):
        """Burns a new I2C address to the ACS37800 EEPROM."""
        new_addr = gcmd.get_int('NEW_ADDRESS', None)
        if new_addr is None or not (8 <= new_addr <= 119):
            self.gcode.respond_info("Error: NEW_ADDRESS must be between 8 and 119.")
            return

        try:
            # 1. Open customer access
            self._write_reg32(REG_VOLATILE_2F, CUSTOMER_ACCESS_CODE)
            
            # 2. Read EEPROM 0x0F
            val_0f = self._read_reg32(REG_EEPROM_0F)
            
            # 3. Modify Address (Bits 2-8) and Disable DIO address pins (Bit 9)
            val_0f &= ~(0x7F << 2) # Clear bits 2-8
            val_0f |= (new_addr & 0x7F) << 2
            val_0f |= (1 << 9) # Set i2c_dis_slv_addr bit
            
            # 4. Write back to EEPROM and close access
            self._write_reg32(REG_EEPROM_0F, val_0f, delay=0.1) # Longer delay for EEPROM
            self._write_reg32(REG_VOLATILE_2F, 0)
            
            self.gcode.respond_info(f"ACS37800 {self.name}: I2C address successfully changed to {new_addr} ({hex(new_addr)}). PLEASE REBOOT THE SENSOR POWER!")
        except Exception as e:
            self.gcode.respond_info(f"Failed to set I2C address: {str(e)}")

    def _load_commands_init(self):
        self.gcode = self.printer.lookup_object('gcode')
        self.gcode.register_command('QUERY_POWER_MONITOR', self.cmd_return_sensor_data)
        self.gcode.register_command('ACS37800_SET_I2C_ADDRESS', self.cmd_set_i2c_address)

def load_config_prefix(config):
    return acs37800(config)