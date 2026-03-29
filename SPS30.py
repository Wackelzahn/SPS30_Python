# Node-RED function node – Sensirion SPS30 Particulate Matter Sensor
# Interface : I²C, address 0x69 (SEL pin pulled to GND)
# TX        : smbus write_i2c_block_data  → correct 16-bit command framing
# RX        : os.read() on raw I²C fd    → pure single-transaction read
# Output    : IEEE754 float, all PM mass/number concentrations + TPS

import smbus
import os
import fcntl
import time
import struct

ADDR      = 0x69
BUS_ID    = 1
I2C_SLAVE = 0x0703

CMD_STOP_MEASUREMENT     = 0x0104
CMD_START_MEASUREMENT    = 0x0010
CMD_READ_DATA_READY_FLAG = 0x0202
CMD_READ_MEASURED_VALUES = 0x0300
CMD_READ_SERIAL_NUMBER   = 0xD033
CMD_READ_VERSION         = 0xD100
CMD_READ_DEVICE_STATUS   = 0xD206

OUTPUT_FORMAT_FLOAT      = 0x0300  # IEEE754 big-endian floats

STATUS_FAN_SPEED_WARNING = (1 << 21)
STATUS_LASER_ERROR       = (1 << 5)
STATUS_FAN_ERROR         = (1 << 4)

def crc8(data: bytes) -> int:
    """CRC-8, polynomial 0x31, init 0xFF — per SPS30 datasheet section 6.2"""
    crc = 0xFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc << 1) ^ 0x31) & 0xFF if (crc & 0x80) else (crc << 1) & 0xFF
    return crc

class SPS30:
    def __init__(self):
        self.bus = smbus.SMBus(BUS_ID)
        self.fd  = os.open(f"/dev/i2c-{BUS_ID}", os.O_RDWR)
        fcntl.ioctl(self.fd, I2C_SLAVE, ADDR)

    def close(self):
        try:
            self.bus.close()
        except:
            pass
        try:
            os.close(self.fd)
        except:
            pass

    def _send(self, cmd: int, data: bytes = b''):
        """
        TX via smbus:
        write_i2c_block_data(addr, CMD_MSB, [CMD_LSB, D0, D1, CRC, ...])
        → [ADDR+W][CMD_MSB][CMD_LSB][D0][D1][CRC]...
        """
        cmd_msb = (cmd >> 8) & 0xFF
        cmd_lsb =  cmd       & 0xFF
        payload = [cmd_lsb]
        for i in range(0, len(data), 2):
            chunk = data[i:i+2]
            payload += list(chunk) + [crc8(chunk)]
        self.bus.write_i2c_block_data(ADDR, cmd_msb, payload)

    def _recv(self, n_wire_bytes: int) -> bytes:
        """
        RX via raw fd:
        os.read() → [START][ADDR+R][n bytes][STOP]
        No register byte prepended — sensor streams data immediately.
        CRC verified per 2-byte word, stripped data bytes returned.
        """
        time.sleep(0.005)
        raw = os.read(self.fd, n_wire_bytes)
        if len(raw) != n_wire_bytes:
            raise ValueError(
                f"Short read: got {len(raw)}, expected {n_wire_bytes}")
        result = bytearray()
        for i in range(0, n_wire_bytes, 3):
            chunk        = raw[i:i+2]
            received_crc = raw[i+2]
            computed_crc = crc8(chunk)
            if received_crc != computed_crc:
                raise ValueError(
                    f"CRC error at byte {i}: "
                    f"got 0x{received_crc:02X}, expected 0x{computed_crc:02X}")
            result += chunk
        return bytes(result)

    def _cmd(self, cmd: int, data: bytes = b'', n_rx: int = 0) -> bytes:
        self._send(cmd, data)
        return self._recv(n_rx) if n_rx > 0 else b''

    def stop(self):
        self._cmd(CMD_STOP_MEASUREMENT)
        time.sleep(0.05)

    def start(self):
        self._cmd(CMD_START_MEASUREMENT, struct.pack('>H', OUTPUT_FORMAT_FLOAT))
        time.sleep(0.1)

    def data_ready(self) -> bool:
        data = self._cmd(CMD_READ_DATA_READY_FLAG, n_rx=3)
        return struct.unpack('>H', data)[0] == 0x0001

    def read_values(self) -> dict:
        """60 wire bytes = 10 floats × (4 data + 2 CRC) bytes"""
        data   = self._cmd(CMD_READ_MEASURED_VALUES, n_rx=60)
        values = struct.unpack('>10f', data)
        return {
            "pm1_0_ug": round(values[0], 2),  # Mass concentration PM1.0  [µg/m³]
            "pm2_5_ug": round(values[1], 2),  # Mass concentration PM2.5  [µg/m³]
            "pm4_0_ug": round(values[2], 2),  # Mass concentration PM4.0  [µg/m³]
            "pm10_ug":  round(values[3], 2),  # Mass concentration PM10   [µg/m³]
            "pm0_5_n":  round(values[4], 2),  # Number concentration PM0.5 [#/cm³]
            "pm1_0_n":  round(values[5], 2),  # Number concentration PM1.0 [#/cm³]
            "pm2_5_n":  round(values[6], 2),  # Number concentration PM2.5 [#/cm³]
            "pm4_0_n":  round(values[7], 2),  # Number concentration PM4.0 [#/cm³]
            "pm10_n":   round(values[8], 2),  # Number concentration PM10  [#/cm³]
            "tps_um":   round(values[9], 3),  # Typical particle size      [µm]
        }

    def read_serial(self) -> str:
        data = self._cmd(CMD_READ_SERIAL_NUMBER, n_rx=48)
        return data.rstrip(b'\x00').decode('ascii', errors='replace')

    def read_version(self) -> str:
        data = self._cmd(CMD_READ_VERSION, n_rx=3)
        return f"{data[0]}.{data[1]}"

    def read_status(self) -> dict:
        data   = self._cmd(CMD_READ_DEVICE_STATUS, n_rx=6)
        status = struct.unpack('>I', data)[0]
        return {
            "fan_speed_warning": bool(status & STATUS_FAN_SPEED_WARNING),
            "laser_error":       bool(status & STATUS_LASER_ERROR),
            "fan_error":         bool(status & STATUS_FAN_ERROR),
        }

def read_sps30() -> dict:
    sensor = SPS30()
    try:
        sensor.stop()   # clean slate — safe even if already idle

        serial = sensor.read_serial()
        fw_ver = sensor.read_version()

        sensor.start()

        # Fan needs up to ~8s to spin up and stabilise
        timeout       = 15.0
        poll_interval = 1.0
        elapsed       = 0.0
        ready         = False
        while elapsed < timeout:
            time.sleep(poll_interval)
            elapsed += poll_interval
            if sensor.data_ready():
                ready = True
                break

        if not ready:
            sensor.stop()
            return {"error": "Timeout waiting for data-ready flag"}

        values = sensor.read_values()
        status = sensor.read_status()
        sensor.stop()

        return {
            **values,
            **status,
            "firmware_version": fw_ver,
            "serial_number":    serial,
        }

    except Exception as e:
        return {"error": str(e)}

    finally:
        sensor.close()

msg = {"payload": read_sps30()}
return msg
