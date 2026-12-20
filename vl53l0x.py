# vl53l0x.py - 피코(MicroPython) 전용 VL53L0X 거리 센서 드라이버 (수정본)
# 사용법:
#   from machine import I2C, Pin
#   from vl53l0x import VL53L0X
#   i2c = I2C(0, sda=Pin(8), scl=Pin(9))
#   tof = VL53L0X(i2c)
#   tof.start()
#   dist = tof.read()   # mm 단위 거리
import time

_IO_TIMEOUT = 1000
_SYSRANGE_START = const(0x00)
_MSRC_CONFIG = const(0x60)
_FINAL_RATE_RTN_LIMIT = const(0x44)
_SYSTEM_SEQUENCE = const(0x01)
_SPAD_REF_START = const(0x4f)
_SPAD_ENABLES = const(0xb0)
_REF_EN_START_SELECT = const(0xb6)
_SPAD_NUM_REQUESTED = const(0x4e)
_INTERRUPT_GPIO = const(0x0a)
_INTERRUPT_CLEAR = const(0x0b)
_GPIO_MUX_ACTIVE_HIGH = const(0x84)
_RESULT_INTERRUPT_STATUS = const(0x13)
_RESULT_RANGE_STATUS = const(0x14)


class TimeoutError(RuntimeError):
    pass


class VL53L0X:
    def __init__(self, i2c, address=0x29):
        self.i2c = i2c
        self.address = address
        self._started = False
        self.init()

    # 1바이트 읽기/쓰기
    def _reg8(self, register, value=None):
        if value is None:
            return self.i2c.readfrom_mem(self.address, register, 1)[0]
        self.i2c.writeto_mem(self.address, register, bytes([value & 0xff]))

    # 2바이트(16비트) 읽기/쓰기 (빅엔디언)
    def _reg16(self, register, value=None):
        if value is None:
            data = self.i2c.readfrom_mem(self.address, register, 2)
            return (data[0] << 8) | data[1]
        self.i2c.writeto_mem(self.address, register,
                             bytes([(value >> 8) & 0xff, value & 0xff]))

    def _flag(self, register, bit, value=None):
        data = self._reg8(register)
        mask = 1 << bit
        if value is None:
            return bool(data & mask)
        if value:
            data |= mask
        else:
            data &= ~mask
        self._reg8(register, data)

    def _config(self, *pairs):
        for register, value in pairs:
            self._reg8(register, value)

    def init(self):
        self._config(
            (0x88, 0x00), (0x80, 0x01), (0xff, 0x01), (0x00, 0x00),
        )
        self._stop_variable = self._reg8(0x91)
        self._config(
            (0x00, 0x01), (0xff, 0x00), (0x80, 0x00),
        )
        self._flag(_MSRC_CONFIG, 1, True)
        self._flag(_MSRC_CONFIG, 4, True)
        self._reg16(_FINAL_RATE_RTN_LIMIT, int(0.25 * (1 << 7)))
        self._reg8(_SYSTEM_SEQUENCE, 0xff)

        spad_count, is_aperture = self._spad_info()
        data = bytearray(6)
        self.i2c.readfrom_mem_into(self.address, _SPAD_ENABLES, data)
        self._config(
            (0xff, 0x01), (_SPAD_REF_START, 0x00), (_SPAD_NUM_REQUESTED, 0x2c),
            (0xff, 0x00), (_REF_EN_START_SELECT, 0xb4),
        )
        spads_enabled = 0
        for i in range(48):
            if (i < 12 and is_aperture) or spads_enabled >= spad_count:
                data[i // 8] &= ~(1 << (i % 8))
            elif data[i // 8] & (1 << (i % 8)):
                spads_enabled += 1
        self.i2c.writeto_mem(self.address, _SPAD_ENABLES, data)

        self._config(
            (0xff, 0x01), (0x00, 0x00), (0xff, 0x00), (0x09, 0x00),
            (0x10, 0x00), (0x11, 0x00), (0x24, 0x01), (0x25, 0xff),
            (0x75, 0x00), (0xff, 0x01), (0x4e, 0x2c), (0x48, 0x00),
            (0x30, 0x20), (0xff, 0x00), (0x30, 0x09), (0x54, 0x00),
            (0x31, 0x04), (0x32, 0x03), (0x40, 0x83), (0x46, 0x25),
            (0x60, 0x00), (0x27, 0x00), (0x50, 0x06), (0x51, 0x00),
            (0x52, 0x96), (0x56, 0x08), (0x57, 0x30), (0x61, 0x00),
            (0x62, 0x00), (0x64, 0x00), (0x65, 0x00), (0x66, 0xa0),
            (0xff, 0x01), (0x22, 0x32), (0x47, 0x14), (0x49, 0xff),
            (0x4a, 0x00), (0xff, 0x00), (0x7a, 0x0a), (0x7b, 0x00),
            (0x78, 0x21), (0xff, 0x01), (0x23, 0x34), (0x42, 0x00),
            (0x44, 0xff), (0x45, 0x26), (0x46, 0x05), (0x40, 0x40),
            (0x0e, 0x06), (0x20, 0x1a), (0x43, 0x40), (0xff, 0x00),
            (0x34, 0x03), (0x35, 0x44), (0xff, 0x01), (0x31, 0x04),
            (0x4b, 0x09), (0x4c, 0x05), (0x4d, 0x04), (0xff, 0x00),
            (0x44, 0x00), (0x45, 0x20), (0x47, 0x08), (0x48, 0x28),
            (0x67, 0x00), (0x70, 0x04), (0x71, 0x01), (0x72, 0xfe),
            (0x76, 0x00), (0x77, 0x00), (0xff, 0x01), (0x0d, 0x01),
            (0xff, 0x00), (0x80, 0x01), (0x01, 0xf8), (0xff, 0x01),
            (0x8e, 0x01), (0x00, 0x01), (0xff, 0x00), (0x80, 0x00),
        )
        self._reg8(_INTERRUPT_GPIO, 0x04)
        self._flag(_GPIO_MUX_ACTIVE_HIGH, 4, False)
        self._reg8(_INTERRUPT_CLEAR, 0x01)
        self._reg8(_SYSTEM_SEQUENCE, 0xe8)

        self._reg8(_SYSTEM_SEQUENCE, 0x01)
        self._calibrate(0x40)
        self._reg8(_SYSTEM_SEQUENCE, 0x02)
        self._calibrate(0x00)
        self._reg8(_SYSTEM_SEQUENCE, 0xe8)

    def _spad_info(self):
        self._config(
            (0x80, 0x01), (0xff, 0x01), (0x00, 0x00), (0xff, 0x06),
        )
        self._flag(0x83, 3, True)
        self._config(
            (0xff, 0x07), (0x81, 0x01), (0x80, 0x01),
            (0x94, 0x6b), (0x83, 0x00),
        )
        for _ in range(_IO_TIMEOUT):
            if self._reg8(0x83):
                break
            time.sleep_ms(1)
        else:
            raise TimeoutError()
        self._reg8(0x83, 0x01)
        value = self._reg8(0x92)
        self._config((0x81, 0x00), (0xff, 0x06))
        self._flag(0x83, 3, False)
        self._config(
            (0xff, 0x01), (0x00, 0x01), (0xff, 0x00), (0x80, 0x00),
        )
        count = value & 0x7f
        is_aperture = bool((value >> 7) & 0x01)
        return count, is_aperture

    def _calibrate(self, vhv_init_byte):
        self._reg8(_SYSRANGE_START, 0x01 | vhv_init_byte)
        for _ in range(_IO_TIMEOUT):
            if self._reg8(_RESULT_INTERRUPT_STATUS) & 0x07:
                break
            time.sleep_ms(1)
        else:
            raise TimeoutError()
        self._reg8(_INTERRUPT_CLEAR, 0x01)
        self._reg8(_SYSRANGE_START, 0x00)

    def start(self):
        self._config(
            (0x80, 0x01), (0xff, 0x01), (0x00, 0x00),
            (0x91, self._stop_variable),
            (0x00, 0x01), (0xff, 0x00), (0x80, 0x00),
        )
        self._reg8(_SYSRANGE_START, 0x02)
        self._started = True

    def read(self):
        if not self._started:
            self.start()
        for _ in range(_IO_TIMEOUT):
            if self._reg8(_RESULT_RANGE_STATUS) & 0x01:
                break
            time.sleep_ms(1)
        else:
            raise TimeoutError()
        # 거리값은 RESULT_RANGE_STATUS + 10 위치에 16비트로 있음
        value = self._reg16(_RESULT_RANGE_STATUS + 10)
        self._reg8(_INTERRUPT_CLEAR, 0x01)
        return value