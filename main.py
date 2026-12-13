# main.py - BMP280 기압·온도·고도 실시간 대시보드 (AP 모드)
import network
import socket
import time
import json
from machine import I2C, Pin
from bmp280_pico import BMP280

# ===== 설정 (여기만 수정) =====
WIFI_NAME = "PICO-기압"          # 와이파이 이름
WIFI_PASS = "12345678"          # 비밀번호 (8자 이상)
SEA_LEVEL_HPA = 1013.25         # 고도 계산 기준 해수면 기압
# ============================

# 센서 준비
i2c = I2C(0, sda=Pin(8), scl=Pin(9))
bmp = BMP280(i2c)

# AP 모드 와이파이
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
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>기압 실시간 측정</title>
<style>
  * { box-sizing:border-box; margin:0; padding:0; }
  :root { --bg:#eef2f7; --card:#fff; --ink:#1b2430; --muted:#8592a6;
          --line:#e4e9f0; --temp:#e2564d; --press:#3d74b8; --alt:#2f9e8f; }
  body { font-family:-apple-system,"Segoe UI","Malgun Gothic",sans-serif;
         background:var(--bg); color:var(--ink); padding:18px 16px 28px;
         -webkit-font-smoothing:antialiased; max-width:820px; margin:0 auto; }
  .head { text-align:center; margin-bottom:16px; }
  .head h1 { font-size:22px; font-weight:800; letter-spacing:-0.4px; }
  .head .sub { font-size:13px; color:var(--muted); margin-top:4px; }
  .head .clock { font-size:13px; color:var(--muted); margin-top:2px;
                 font-variant-numeric:tabular-nums; }
  .cards { display:flex; gap:10px; margin-bottom:14px; }
  .card { flex:1; background:var(--card); border:1px solid var(--line); border-radius:16px;
          padding:14px; position:relative; overflow:hidden;
          box-shadow:0 6px 18px rgba(27,36,48,0.05); }
  .card::before { content:""; position:absolute; left:0; top:0; bottom:0; width:5px; }
  .card.t::before { background:var(--temp); }
  .card.p::before { background:var(--press); }
  .card.a::before { background:var(--alt); }
  .card .label { font-size:14px; color:var(--muted); font-weight:600; }
  .card .main { display:flex; align-items:baseline; gap:4px; margin-top:4px; }
  .card .value { font-size:34px; font-weight:800; line-height:1;
                 font-variant-numeric:tabular-nums; letter-spacing:-1px; }
  .card.t .value { color:var(--temp); }
  .card.p .value { color:var(--press); }
  .card.a .value { color:var(--alt); }
  .card .unit { font-size:15px; color:var(--muted); font-weight:700; }
  .chart { background:var(--card); border:1px solid var(--line); border-radius:18px;
           padding:14px 14px 8px; margin-bottom:12px; box-shadow:0 6px 18px rgba(27,36,48,0.05); }
  .chart .ct { display:flex; justify-content:space-between; align-items:center;
               font-size:14px; font-weight:700; margin-bottom:6px; }
  .chart .ct .dot { display:inline-block; width:9px; height:9px; border-radius:50%;
                    margin-right:6px; vertical-align:middle; }
  .chart .ct .cur { font-variant-numeric:tabular-nums; color:var(--muted); font-weight:600; }
  svg { width:100%; height:140px; display:block; }
</style>
</head>
<body>
  <div class="head">
    <h1>기압 · 온도 · 고도 실시간 측정</h1>
    <div class="sub">Raspberry Pi Pico 2 W &nbsp;|&nbsp; BMP280</div>
    <div class="clock" id="clock">--:--:--</div>
  </div>

  <div class="cards">
    <div class="card t">
      <div class="label">온도</div>
      <div class="main"><span class="value" id="t">--</span><span class="unit">&#8451;</span></div>
    </div>
    <div class="card p">
      <div class="label">기압</div>
      <div class="main"><span class="value" id="p">--</span><span class="unit">hPa</span></div>
    </div>
    <div class="card a">
      <div class="label">고도</div>
      <div class="main"><span class="value" id="a">--</span><span class="unit">m</span></div>
    </div>
  </div>

  <div class="chart">
    <div class="ct"><span><span class="dot" style="background:#3d74b8;"></span>기압 (hPa)</span>
      <span class="cur" id="pcur">--</span></div>
    <svg viewBox="0 0 300 100" preserveAspectRatio="none">
      <path id="pArea" fill="#3d74b8" fill-opacity="0.10" stroke="none"></path>
      <polyline id="pLine" fill="none" stroke="#3d74b8" stroke-width="2.5"
                stroke-linejoin="round" stroke-linecap="round"></polyline>
    </svg>
  </div>

  <div class="chart">
    <div class="ct"><span><span class="dot" style="background:#e2564d;"></span>온도 (&#8451;)</span>
      <span class="cur" id="tcur">--</span></div>
    <svg viewBox="0 0 300 100" preserveAspectRatio="none">
      <path id="tArea" fill="#e2564d" fill-opacity="0.10" stroke="none"></path>
      <polyline id="tLine" fill="none" stroke="#e2564d" stroke-width="2.5"
                stroke-linejoin="round" stroke-linecap="round"></polyline>
    </svg>
  </div>

<script>
  var MAX=40, tData=[], pData=[];
  function draw(data, lineId, areaId){
    if(data.length<2) return;
    var lo=Math.min.apply(null,data), hi=Math.max.apply(null,data);
    if(hi-lo<0.1){ hi=lo+0.1; lo=lo-0.1; }
    var pad=(hi-lo)*0.2; lo-=pad; hi+=pad;
    var pts=[];
    for(var i=0;i<data.length;i++){
      var x=(i/(MAX-1))*300;
      var y=92-((data[i]-lo)/(hi-lo))*84;
      pts.push(x.toFixed(1)+","+y.toFixed(1));
    }
    document.getElementById(lineId).setAttribute("points",pts.join(" "));
    var lastX=((data.length-1)/(MAX-1))*300;
    document.getElementById(areaId).setAttribute("d",
      "M0,100 L"+pts.join(" L")+" L"+lastX.toFixed(1)+",100 Z");
  }
  function update(){
    var xhr=new XMLHttpRequest();
    xhr.open("GET","/data",true);
    xhr.onreadystatechange=function(){
      if(xhr.readyState==4 && xhr.status==200){
        var d=JSON.parse(xhr.responseText);
        document.getElementById("t").textContent=d.temp;
        document.getElementById("p").textContent=d.press;
        document.getElementById("a").textContent=d.alt;
        document.getElementById("tcur").textContent=d.temp+" \u2103";
        document.getElementById("pcur").textContent=d.press+" hPa";
        pData.push(d.press); tData.push(d.temp);
        if(pData.length>MAX)pData.shift();
        if(tData.length>MAX)tData.shift();
        draw(pData,"pLine","pArea");
        draw(tData,"tLine","tArea");
        document.getElementById("clock").textContent=new Date().toLocaleTimeString();
      }
    };
    xhr.send();
  }
  setInterval(update,1000);
  update();
</script>
</body>
</html>"""

# 웹서버
addr = socket.getaddrinfo('0.0.0.0', 80)[0][-1]
s = socket.socket()
s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
s.bind(addr)
s.listen(5)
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
        cl.settimeout(5.0)
        req = str(cl.recv(1024))
        if '/data' in req:
            temp, press = bmp.read()
            press_hpa = press / 100
            altitude = 44330 * (1 - (press_hpa / SEA_LEVEL_HPA) ** (1 / 5.255))
            data = {"temp": round(temp, 1),
                    "press": round(press_hpa, 1),
                    "alt": round(altitude, 1)}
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