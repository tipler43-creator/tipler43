# bmp280_pico.py - 피코(MicroPython) 전용 BMP280 드라이버
from machine import I2C
import time

class BMP280:
    def __init__(self, i2c, addr=0x76):
        self.i2c = i2c
        self.addr = addr
        # 보정계수 읽기
        c = self.i2c.readfrom_mem(self.addr, 0x88, 24)
        self.T1 = c[0] | c[1] << 8
        self.T2 = self._s16(c[2] | c[3] << 8)
        self.T3 = self._s16(c[4] | c[5] << 8)
        self.P1 = c[6] | c[7] << 8
        self.P2 = self._s16(c[8] | c[9] << 8)
        self.P3 = self._s16(c[10] | c[11] << 8)
        self.P4 = self._s16(c[12] | c[13] << 8)
        self.P5 = self._s16(c[14] | c[15] << 8)
        self.P6 = self._s16(c[16] | c[17] << 8)
        self.P7 = self._s16(c[18] | c[19] << 8)
        self.P8 = self._s16(c[20] | c[21] << 8)
        self.P9 = self._s16(c[22] | c[23] << 8)
        # 센서 동작 설정
        self.i2c.writeto_mem(self.addr, 0xF4, bytes([0x3F]))
        time.sleep(0.1)

    def _s16(self, v):
        return v - 65536 if v > 32767 else v

    def _read_raw(self):
        d = self.i2c.readfrom_mem(self.addr, 0xF7, 6)
        p = (d[0] << 16 | d[1] << 8 | d[2]) >> 4
        t = (d[3] << 16 | d[4] << 8 | d[5]) >> 4
        return t, p

    def read(self):
        t_raw, p_raw = self._read_raw()
        # 온도
        v1 = (t_raw / 16384.0 - self.T1 / 1024.0) * self.T2
        v2 = ((t_raw / 131072.0 - self.T1 / 8192.0) ** 2) * self.T3
        t_fine = v1 + v2
        temp = t_fine / 5120.0
        # 기압
        v1 = t_fine / 2.0 - 64000.0
        v2 = v1 * v1 * self.P6 / 32768.0
        v2 = v2 + v1 * self.P5 * 2.0
        v2 = v2 / 4.0 + self.P4 * 65536.0
        v1 = (self.P3 * v1 * v1 / 524288.0 + self.P2 * v1) / 524288.0
        v1 = (1.0 + v1 / 32768.0) * self.P1
        if v1 == 0:
            return temp, 0
        p = 1048576.0 - p_raw
        p = (p - v2 / 4096.0) * 6250.0 / v1
        v1 = self.P9 * p * p / 2147483648.0
        v2 = p * self.P8 / 32768.0
        p = p + (v1 + v2 + self.P7) / 16.0
        return temp, p   # 온도(℃), 기압(Pa)
