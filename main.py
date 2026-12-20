# main.py - VL53L0X 거리 센서 실시간 측정 대시보드 (세트 B)
# 드라이버 포함 · AP 모드 · 인터넷 불필요 · 보조배터리로 자동 실행
import network
import socket
import time
import json
from machine import I2C, Pin

# ===== 설정 (여기만 수정) =====
WIFI_NAME = "PICO-2"           # 세트 B 와이파이 이름 (A와 다르게!)
WIFI_PASS = "12345678"         # 비밀번호 (8자 이상)
OFFSET_MM = 40                 # 거리 보정값 (측정이 40mm 크게 나와서 빼줌)
# =============================

# ---------------- VL53L0X 드라이버 ----------------
_IO_TIMEOUT = 2000
_SYSRANGE_START = 0x00
_MSRC_CONFIG = 0x60
_FINAL_RATE_RTN_LIMIT = 0x44
_SYSTEM_SEQUENCE = 0x01
_SPAD_REF_START = 0x4f
_SPAD_ENABLES = 0xb0
_REF_EN_START_SELECT = 0xb6
_SPAD_NUM_REQUESTED = 0x4e
_INTERRUPT_GPIO = 0x0a
_INTERRUPT_CLEAR = 0x0b
_GPIO_MUX_ACTIVE_HIGH = 0x84
_RESULT_INTERRUPT_STATUS = 0x13
_RESULT_RANGE_STATUS = 0x14


class VL53L0X:
    def __init__(self, i2c, address=0x29):
        self.i2c = i2c
        self.address = address
        self.init()

    def _reg8(self, register, value=None):
        if value is None:
            return self.i2c.readfrom_mem(self.address, register, 1)[0]
        self.i2c.writeto_mem(self.address, register, bytes([value & 0xff]))

    def _reg16(self, register, value=None):
        if value is None:
            d = self.i2c.readfrom_mem(self.address, register, 2)
            return (d[0] << 8) | d[1]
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
        self._config((0x88, 0x00), (0x80, 0x01), (0xff, 0x01), (0x00, 0x00))
        self._stop_variable = self._reg8(0x91)
        self._config((0x00, 0x01), (0xff, 0x00), (0x80, 0x00))
        self._flag(_MSRC_CONFIG, 1, True)
        self._flag(_MSRC_CONFIG, 4, True)
        self._reg16(_FINAL_RATE_RTN_LIMIT, int(0.25 * (1 << 7)))
        self._reg8(_SYSTEM_SEQUENCE, 0xff)
        spad_count, is_aperture = self._spad_info()
        data = bytearray(6)
        self.i2c.readfrom_mem_into(self.address, _SPAD_ENABLES, data)
        self._config((0xff, 0x01), (_SPAD_REF_START, 0x00),
                     (_SPAD_NUM_REQUESTED, 0x2c), (0xff, 0x00),
                     (_REF_EN_START_SELECT, 0xb4))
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
            (0x8e, 0x01), (0x00, 0x01), (0xff, 0x00), (0x80, 0x00))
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
        self._config((0x80, 0x01), (0xff, 0x01), (0x00, 0x00), (0xff, 0x06))
        self._flag(0x83, 3, True)
        self._config((0xff, 0x07), (0x81, 0x01), (0x80, 0x01),
                     (0x94, 0x6b), (0x83, 0x00))
        for _ in range(_IO_TIMEOUT):
            if self._reg8(0x83):
                break
            time.sleep_ms(1)
        self._reg8(0x83, 0x01)
        value = self._reg8(0x92)
        self._config((0x81, 0x00), (0xff, 0x06))
        self._flag(0x83, 3, False)
        self._config((0xff, 0x01), (0x00, 0x01), (0xff, 0x00), (0x80, 0x00))
        return value & 0x7f, bool((value >> 7) & 0x01)

    def _calibrate(self, vhv_init_byte):
        self._reg8(_SYSRANGE_START, 0x01 | vhv_init_byte)
        for _ in range(_IO_TIMEOUT):
            if self._reg8(_RESULT_INTERRUPT_STATUS) & 0x07:
                break
            time.sleep_ms(1)
        self._reg8(_INTERRUPT_CLEAR, 0x01)
        self._reg8(_SYSRANGE_START, 0x00)

    def read(self):
        self._config((0x80, 0x01), (0xff, 0x01), (0x00, 0x00),
                     (0x91, self._stop_variable),
                     (0x00, 0x01), (0xff, 0x00), (0x80, 0x00))
        self._reg8(_SYSRANGE_START, 0x01)
        for _ in range(_IO_TIMEOUT):
            if not (self._reg8(_SYSRANGE_START) & 0x01):
                break
            time.sleep_ms(1)
        for _ in range(_IO_TIMEOUT):
            if self._reg8(_RESULT_INTERRUPT_STATUS) & 0x07:
                break
            time.sleep_ms(1)
        else:
            return 0
        value = self._reg16(_RESULT_RANGE_STATUS + 10)
        self._reg8(_INTERRUPT_CLEAR, 0x01)
        return value
# ---------------- 드라이버 끝 ----------------

# 센서 준비
i2c = I2C(0, sda=Pin(8), scl=Pin(9))
print("센서 초기화 중...")
tof = VL53L0X(i2c)
print("초기화 완료")

# AP 모드 와이파이 켜기
ap = network.WLAN(network.AP_IF)
ap.config(essid=WIFI_NAME, password=WIFI_PASS)
ap.active(True)
while not ap.active():
    time.sleep(0.5)
print("와이파이 켜짐:", WIFI_NAME)
print("접속 주소: http://" + ap.ifconfig()[0])

# 웹페이지
HTML = """<!DOCTYPE html>
<html lang="ko">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0, maximum-scale=1.0">
<title>거리 센서 실시간 측정</title>
<style>
  * { box-sizing: border-box; margin: 0; padding: 0; }
  :root { --bg:#eef2f7; --card:#fff; --ink:#1b2430; --muted:#8592a6;
          --line:#e4e9f0; --dist:#7048c4; }
  body { font-family:-apple-system,"Segoe UI","Malgun Gothic",sans-serif;
         background:var(--bg); color:var(--ink); padding:18px 16px 28px;
         -webkit-font-smoothing:antialiased; }
  .head { text-align:center; margin-bottom:18px; }
  .head h1 { font-size:22px; font-weight:800; letter-spacing:-0.4px; }
  .head .sub { font-size:13px; color:var(--muted); margin-top:4px; letter-spacing:0.5px; }
  .head .clock { font-size:13px; color:var(--muted); margin-top:2px;
                 font-variant-numeric:tabular-nums; }
  .big { background:var(--card); border:1px solid var(--line); border-radius:20px;
         padding:26px 20px; text-align:center; margin-bottom:14px; position:relative;
         overflow:hidden; box-shadow:0 6px 18px rgba(27,36,48,0.05); }
  .big::before { content:""; position:absolute; left:0; top:0; bottom:0; width:6px;
                 background:var(--dist); }
  .big .label { font-size:16px; color:var(--muted); font-weight:600; }
  .big .main { display:flex; align-items:baseline; justify-content:center; gap:8px;
               margin-top:6px; }
  .big .value { font-size:72px; font-weight:800; line-height:1; color:var(--dist);
                font-variant-numeric:tabular-nums; letter-spacing:-2px; }
  .big .unit { font-size:26px; color:var(--muted); font-weight:700; }
  .big .arrow { font-size:30px; font-weight:800; }
  .big .cm { font-size:15px; color:var(--muted); margin-top:8px;
             font-variant-numeric:tabular-nums; }
  .up { color:#e2564d; } .down { color:#2f9e8f; } .flat { color:#b3bccb; }
  .mm { display:flex; gap:12px; margin-bottom:14px; }
  .mm .box { flex:1; background:var(--card); border:1px solid var(--line);
             border-radius:14px; padding:12px; text-align:center; }
  .mm .l { font-size:12px; color:var(--muted); font-weight:600; }
  .mm .v { font-size:22px; font-weight:800; margin-top:3px;
           font-variant-numeric:tabular-nums; }
  .chart { background:var(--card); border:1px solid var(--line); border-radius:18px;
           padding:14px 14px 8px; box-shadow:0 6px 18px rgba(27,36,48,0.05); }
  .chart .ct { font-size:14px; font-weight:700; margin-bottom:6px; }
  .chart .ct .dot { display:inline-block; width:9px; height:9px; border-radius:50%;
                    background:var(--dist); margin-right:6px; vertical-align:middle; }
  svg { width:100%; height:200px; display:block; }
</style>
</head>
<body>
  <div class="head">
    <h1>레이저 거리 센서 실시간 측정</h1>
    <div class="sub">Raspberry Pi Pico 2 W &nbsp;|&nbsp; VL53L0X (ToF)</div>
    <div class="clock" id="clock">--:--:--</div>
  </div>

  <div class="big">
    <div class="label">거리</div>
    <div class="main">
      <span class="value" id="d">--</span><span class="unit">mm</span>
      <span class="arrow flat" id="da">-</span>
    </div>
    <div class="cm" id="cm">-- cm</div>
  </div>

  <div class="mm">
    <div class="box"><div class="l">가장 가까웠던</div><div class="v" id="dmin">--</div></div>
    <div class="box"><div class="l">가장 멀었던</div><div class="v" id="dmax">--</div></div>
  </div>

  <div class="chart">
    <div class="ct"><span class="dot"></span>거리 변화 (mm)</div>
    <svg viewBox="0 0 300 100" preserveAspectRatio="none">
      <path id="area" fill="#7048c4" fill-opacity="0.10" stroke="none"></path>
      <polyline id="line" fill="none" stroke="#7048c4" stroke-width="2.5"
                stroke-linejoin="round" stroke-linecap="round"></polyline>
    </svg>
  </div>

<script>
  var MAX=40, data=[], prev=null, mn=null, mx=null, TH=8;
  function draw(){
    if(data.length<2) return;
    var lo=Math.min.apply(null,data), hi=Math.max.apply(null,data);
    if(hi-lo<1){hi=lo+1;}
    var pad=(hi-lo)*0.15; lo-=pad; hi+=pad;
    var pts=[];
    for(var i=0;i<data.length;i++){
      var x=(i/(MAX-1))*300;
      var y=92-((data[i]-lo)/(hi-lo))*84;
      pts.push(x.toFixed(1)+","+y.toFixed(1));
    }
    document.getElementById("line").setAttribute("points",pts.join(" "));
    var lastX=((data.length-1)/(MAX-1))*300;
    document.getElementById("area").setAttribute("d",
      "M0,100 L"+pts.join(" L")+" L"+lastX.toFixed(1)+",100 Z");
  }
  function update(){
    var xhr=new XMLHttpRequest();
    xhr.open("GET","/data",true);
    xhr.onreadystatechange=function(){
      if(xhr.readyState==4 && xhr.status==200){
        var v=JSON.parse(xhr.responseText).dist;
        document.getElementById("d").textContent=v;
        document.getElementById("cm").textContent=(v/10).toFixed(1)+" cm";
        var a=document.getElementById("da");
        if(prev!==null){
          if(v>prev+TH){a.textContent="\u25B2";a.className="arrow up";}
          else if(v<prev-TH){a.textContent="\u25BC";a.className="arrow down";}
          else{a.textContent="\u2013";a.className="arrow flat";}
        }
        prev=v;
        if(mn===null||v<mn)mn=v;
        if(mx===null||v>mx)mx=v;
        document.getElementById("dmin").textContent=mn;
        document.getElementById("dmax").textContent=mx;
        data.push(v); if(data.length>MAX)data.shift(); draw();
        document.getElementById("clock").textContent=new Date().toLocaleTimeString();
      }
    };
    xhr.send();
  }
  setInterval(update,300);
  update();
</script>
</body>
</html>"""

# 웹서버
addr = socket.getaddrinfo('0.0.0.0', 80)[0][-1]
s = socket.socket()
s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
s.bind(addr)
s.listen(1)
print("웹서버 시작됨. 태블릿에서 접속하세요.")


def send_response(cl, body, content_type):
    body_bytes = body.encode('utf-8') if isinstance(body, str) else body
    header = 'HTTP/1.1 200 OK\r\n'
    header += 'Content-Type: ' + content_type + '\r\n'
    header += 'Content-Length: ' + str(len(body_bytes)) + '\r\n'
    header += 'Connection: close\r\n'
    header += 'Access-Control-Allow-Origin: *\r\n'
    header += '\r\n'
    cl.send(header.encode('utf-8'))
    cl.sendall(body_bytes)


while True:
    try:
        cl, addr = s.accept()
        req = cl.recv(1024)
        req = str(req)
        if '/data' in req:
            raw = tof.read()
            dist = raw - OFFSET_MM if raw > 0 else 0
            if dist < 0:
                dist = 0
            data = {"dist": dist}
            send_response(cl, json.dumps(data), 'application/json')
        else:
            send_response(cl, HTML, 'text/html; charset=utf-8')
        cl.close()
    except Exception as e:
        print("에러:", e)
        try:
            cl.close()
        except:
            pass