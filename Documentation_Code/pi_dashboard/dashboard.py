#!/usr/bin/env python3
"""
@file dashboard.py
@brief Web dashboard for the motor control (Raspberry Pi 4).

@details
Start:  @c python3 dashboard.py     (optional arguments: see @ref main)
Open:   @c http://<IP-of-the-Pi>:8080   in a browser (also from a phone/tablet)

What the program does
---------------------
1. RECEIVE: listens with UDP on two IEEE-1722 streams
   - MESSWERT (measured values) from ESP1: actual speed, actual angle and
     (message 0x103) the motor-shaft speed plus gearbox ratio
   - REGLER (controller) from ESP2: active setpoint, motor drive, status
2. SEND: sends the setpoint entered by the user 10 times per second as the
   SOLLWERT stream to ESP2.  The regular sending is intentional: if it stops
   (Pi or WLAN fails), ESP2 brakes the motor by itself after 1 second.
3. WEB PAGE: a small web server (Python standard library only, nothing to
   install) delivers one HTML page with input, dials and a history plot.

Threading model
---------------
Four activities run in parallel (see the section headers below):

| Activity          | Function          | Task                                   |
|-------------------|-------------------|----------------------------------------|
| worker thread 1   | @ref empfangs_thread | receive MESSWERT / REGLER from the ESPs |
| worker thread 2   | @ref sende_thread    | send SOLLWERT to ESP2 every 100 ms      |
| worker thread 3   | @ref verlauf_thread  | record a history point every 200 ms     |
| main thread       | @ref main            | HTTP server (one extra thread per request, @c ThreadingHTTPServer) |

All of them share the dictionary @ref zustand and the list @ref verlauf.
Every access happens inside @c "with lock:" (the single mutex @ref lock), so
no thread ever sees half-written values.  The worker threads are daemon
threads and end together with the main program.

REST interface of the web server (JSON)
---------------------------------------
- <b>GET /</b>             : the HTML page (@ref SEITE)
- <b>GET /api/status</b>   : copy of @ref zustand plus the history; fields:
  | field                | meaning                                              |
  |----------------------|------------------------------------------------------|
  | modus, sollwert      | what the user has set (0 off, 1 rpm, 2 angle; U/min or degree) |
  | ist_rpm              | actual speed of the OUTPUT shaft (U/min)             |
  | ist_winkel           | actual angle of the OUTPUT shaft (degree, multi-turn)|
  | motor_rpm            | speed of the motor shaft before the gearbox (U/min)  |
  | uebersetzung         | gearbox ratio (30:1 -> 30.0; no gearbox -> 1.0)      |
  | messwert_zeit        | Unix time of the last packet from ESP1               |
  | regler_modus         | mode the controller is really running (0/1/2)        |
  | regler_soll          | setpoint the controller is following (after the ramp)|
  | ausgang_prozent      | motor drive in percent PWM (-100..+100)              |
  | sicherheit           | @c true = safety shutdown active in ESP2             |
  | regler_zeit          | Unix time of the last packet from ESP2               |
  | verlauf              | list of history points {t, rpm, winkel, soll, modus} |
  | rpm_max              | end of the speed scale at the output (MOTOR_MAX_RPM / ratio) |
  | esp1_ok, esp2_ok     | @c true if a packet arrived within the last 0.5 s    |
- <b>POST /api/sollwert</b> : body @c {"modus": 1, "sollwert": 1500}; answer
  @c {"ok": true, "modus": ..., "sollwert": ...} (value after limiting) or
  HTTP 400 with @c {"fehler": "..."} for invalid input.

Message formats on the wire are defined in @c common/motor_protocol.h; the
numbers below must match @c common/projekt_config.h of the ESPs.
"""
import argparse
import json
import select
import socket
import struct
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from avtp_motor import Empfaenger, Sender

# ---------------------------------------------------------------------------
# Settings  (same values as in common/projekt_config.h and
# common/motor_protocol.h of the ESPs)
# ---------------------------------------------------------------------------
## IPv4 address of ESP2 (target of the SOLLWERT packets); can be changed with --esp2-ip.
IP_ESP2 = "192.168.4.52"
## UDP port: Pi -> ESP2, SOLLWERT stream (setpoint).
PORT_SOLLWERT = 17221      # Pi -> ESP2
## UDP port: ESP1 -> Pi, MESSWERT stream (measured values).
PORT_MESSWERT = 17222      # ESP1 -> Pi
## UDP port: ESP2 -> Pi, REGLER stream (controller status).
PORT_REGLER = 17223        # ESP2 -> Pi

## 64-bit stream ID of the SOLLWERT stream (Pi -> ESP2).
STREAM_ID_SOLLWERT = 0xAABBCCDD01000001
## 64-bit stream ID of the MESSWERT stream (ESP1 -> Pi).
STREAM_ID_MESSWERT = 0xAABBCCDD02000001
## 64-bit stream ID of the REGLER stream (ESP2 -> Pi).
STREAM_ID_REGLER = 0xAABBCCDD03000001

## CAN ID of the setpoint message: mode (1 byte) + setpoint (int32, centi units).
MSG_ID_SOLLWERT = 0x100
## CAN ID of the measured values: output-shaft speed + angle (2 x int32, centi units).
MSG_ID_MESSWERT = 0x101
## CAN ID of the controller status: mode, setpoint, drive, status bits.
MSG_ID_REGLER = 0x102
## CAN ID of ESP1's motor-shaft speed + gearbox ratio (x1000), display only.
MSG_ID_MOTORDREHZAHL = 0x103    # ESP1: motor speed + gearbox ratio

## Operating modes (same values as MODE_* in common/motor_protocol.h):
## 0 = motor off / brake, 1 = speed control, 2 = angle control.
MODE_AUS, MODE_DREHZAHL, MODE_WINKEL = 0, 1, 2
## Mode number -> readable name; also used to validate the mode of a POST request.
MODE_NAMEN = {MODE_AUS: "AUS", MODE_DREHZAHL: "DREHZAHL", MODE_WINKEL: "WINKEL"}

## Maximum speed of the MOTOR shaft in U/min (rpm).  At the gearbox output it is
## smaller by the gear ratio (motor 3000 U/min at 30:1 -> output 100 U/min).
## ESP1 reports the ratio itself, so it does not have to be entered here.
## Used for the input limit and the dial scale.
MOTOR_MAX_RPM = 3000.0
## Input limit for the angle setpoint in degrees (36000 = 100 revolutions).
MAX_WINKEL = 36000.0       # input limit for the angle (degrees)
## Interval of the SOLLWERT packets in seconds (10 packets per second).
SENDE_PERIODE_S = 0.1      # send the setpoint 10 times per second
## Number of points kept for the plot (300 x 0.2 s = 60 s).
VERLAUF_PUNKTE = 300       # number of points in the plot (300 x 0.2 s = 60 s)
## Interval between two history points in seconds.
VERLAUF_PERIODE_S = 0.2

# ---------------------------------------------------------------------------
# Shared state (used by several threads -> lock)
# ---------------------------------------------------------------------------
## The one mutex protecting @ref zustand and @ref verlauf (always use "with lock:").
lock = threading.Lock()
## Shared state of the whole program.  Written by the receive thread (values
## from the ESPs) and by the HTTP handler (user setpoint); read by the send
## thread, the history thread and the HTTP handler.  Units: see the field
## table in the file description.
zustand = {
    # what the user has set (is sent to ESP2)
    "modus": MODE_AUS,
    "sollwert": 0.0,            # U/min or degree, depending on the mode
    # what comes from ESP1
    "ist_rpm": 0.0,
    "ist_winkel": 0.0,
    "motor_rpm": 0.0,           # speed of the motor shaft (before the gearbox)
    "uebersetzung": 1.0,        # gearbox 30:1 -> 30.0, no gearbox -> 1.0
    "messwert_zeit": 0.0,       # time of the last reception (time.time())
    # what comes from ESP2
    "regler_modus": MODE_AUS,
    "regler_soll": 0.0,
    "ausgang_prozent": 0.0,
    "sicherheit": False,
    "regler_zeit": 0.0,
}
## Ring buffer (list, newest last) of history points {t, rpm, winkel, soll, modus}
## for the plot; at most VERLAUF_PUNKTE entries.
verlauf = []                    # list of measuring points for the plot


def sollwert_paket_daten(modus, sollwert):
    """
    @brief Build the 8 data bytes of the SOLLWERT message (format: motor_protocol.h).
    @param modus    Operating mode (MODE_AUS / MODE_DREHZAHL / MODE_WINKEL).
    @param sollwert Setpoint in U/min or degree, depending on @p modus.
    @return 8 bytes: byte 0 = mode, bytes 1..4 = setpoint as little-endian
            int32 in 1/100 units ("centi"), bytes 5..7 = 0 (filler).
    """
    centi = int(round(sollwert * 100))
    return struct.pack("<Bi3x", modus, centi)       # 1 + 4 + 3 filler bytes = 8


# ---------------------------------------------------------------------------
# Thread 1: receive the streams of ESP1 and ESP2
# ---------------------------------------------------------------------------
def empfangs_thread():
    """
    @brief Worker thread 1: receive the streams of ESP1 and ESP2.
    @details
    Opens two UDP sockets (ports PORT_MESSWERT and PORT_REGLER) and waits with
    @c select() (1 s timeout) until a datagram arrives.  Each datagram is
    decoded with an @ref avtp_motor.Empfaenger (which also checks the stream
    ID).  The decoded numbers are converted from centi units to float and
    stored in @ref zustand under the @ref lock together with the reception
    time (used for the green/red connection dots).
    - MESSWERT 0x101 : int32 rpm_centi, int32 winkel_centi
    - MOTORDREHZAHL 0x103 : int32 motor_rpm_centi, int32 ratio x1000
    - REGLER 0x102 : uint8 mode, int32 setpoint_centi, int16 drive in permille,
      uint8 status (bit 0 = safety shutdown)
    Never returns.
    """
    sock_mess = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock_mess.bind(("", PORT_MESSWERT))
    sock_regl = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock_regl.bind(("", PORT_REGLER))
    rx_mess = Empfaenger(STREAM_ID_MESSWERT)
    rx_regl = Empfaenger(STREAM_ID_REGLER)

    while True:
        bereit, _, _ = select.select([sock_mess, sock_regl], [], [], 1.0)
        for s in bereit:
            paket, _adresse = s.recvfrom(256)
            if s is sock_mess:
                erg = rx_mess.lesen(paket)
                if erg and erg[0] == MSG_ID_MESSWERT:
                    rpm_centi, winkel_centi = struct.unpack("<ii", erg[1])
                    with lock:
                        zustand["ist_rpm"] = rpm_centi / 100.0
                        zustand["ist_winkel"] = winkel_centi / 100.0
                        zustand["messwert_zeit"] = time.time()
                elif erg and erg[0] == MSG_ID_MOTORDREHZAHL:
                    # motor speed and gearbox ratio (x1000) from ESP1
                    motor_centi, uebers_milli = struct.unpack("<ii", erg[1])
                    with lock:
                        zustand["motor_rpm"] = motor_centi / 100.0
                        zustand["uebersetzung"] = max(uebers_milli / 1000.0, 0.001)
            else:
                erg = rx_regl.lesen(paket)
                if erg and erg[0] == MSG_ID_REGLER:
                    modus, soll_centi, promille, status = struct.unpack("<BihB", erg[1])
                    with lock:
                        zustand["regler_modus"] = modus
                        zustand["regler_soll"] = soll_centi / 100.0
                        zustand["ausgang_prozent"] = promille / 10.0
                        zustand["sicherheit"] = bool(status & 0x01)
                        zustand["regler_zeit"] = time.time()


# ---------------------------------------------------------------------------
# Thread 2: send the setpoint to ESP2 regularly
# ---------------------------------------------------------------------------
def sende_thread():
    """
    @brief Worker thread 2: send the user's setpoint to ESP2 every SENDE_PERIODE_S.
    @details
    Reads mode and setpoint from @ref zustand and sends them as SOLLWERT
    packet (0x100) to IP_ESP2:PORT_SOLLWERT.  Sending continues even if the
    setpoint did not change - ESP2 uses the arrival of the packets as a
    heartbeat (setpoint timeout = safety shutdown).  A failed send (ESP2 not
    reachable yet) is ignored and retried in the next cycle.  Never returns.
    """
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    tx = Sender(STREAM_ID_SOLLWERT)
    while True:
        with lock:
            modus, sollwert = zustand["modus"], zustand["sollwert"]
        paket = tx.paket(MSG_ID_SOLLWERT, sollwert_paket_daten(modus, sollwert))
        try:
            sock.sendto(paket, (IP_ESP2, PORT_SOLLWERT))
        except OSError:
            # ESP2 currently not reachable (e.g. "No route to host" while it is not
            # in the WLAN yet). Do not abort, just send again in the next cycle.
            pass
        time.sleep(SENDE_PERIODE_S)


# ---------------------------------------------------------------------------
# Thread 3: record the history for the plot (one point every 0.2 s)
# ---------------------------------------------------------------------------
def verlauf_thread():
    """
    @brief Worker thread 3: record one history point every VERLAUF_PERIODE_S.
    @details
    Appends {t (seconds since start), rpm, winkel, soll, modus} to
    @ref verlauf and cuts the list to the newest VERLAUF_PUNKTE entries.
    Never returns.
    """
    t0 = time.time()
    while True:
        with lock:
            punkt = {
                "t": round(time.time() - t0, 1),
                "rpm": zustand["ist_rpm"],
                "winkel": zustand["ist_winkel"],
                "soll": zustand["regler_soll"],
                "modus": zustand["regler_modus"],
            }
            verlauf.append(punkt)
            del verlauf[:-VERLAUF_PUNKTE]
        time.sleep(VERLAUF_PERIODE_S)


# ---------------------------------------------------------------------------
# Web server
# ---------------------------------------------------------------------------
class Handler(BaseHTTPRequestHandler):
    """
    @brief HTTP request handler (one instance per request, in its own thread).
    @details Implements the two GET routes and the one POST route described in
             the file description.  Everything else answers 404.
    """

    def _json(self, daten, code=200):
        """
        @brief Send a JSON answer.
        @param daten Python object that can be serialised with @c json.dumps.
        @param code  HTTP status code (default 200).
        """
        body = json.dumps(daten).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        """
        @brief Handle GET requests.
        @details
        - "/"           : deliver the HTML page (@ref SEITE).
        - "/api/status" : deliver a snapshot of @ref zustand plus the history as
          JSON.  Two fields are added on the fly: @c rpm_max (end of the dial
          scale at the gearbox output) and @c esp1_ok / @c esp2_ok (a packet
          from that ESP arrived within the last 0.5 s).
        - anything else : HTTP 404.
        """
        if self.path == "/":
            body = SEITE.encode()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        elif self.path == "/api/status":
            jetzt = time.time()
            with lock:
                antwort = dict(zustand)
                antwort["verlauf"] = list(verlauf)
            # end of the speed-dial scale: maximum speed at the gearbox output
            antwort["rpm_max"] = MOTOR_MAX_RPM / antwort["uebersetzung"]
            # "connected" if something arrived within the last 0.5 s
            antwort["esp1_ok"] = jetzt - antwort["messwert_zeit"] < 0.5
            antwort["esp2_ok"] = jetzt - antwort["regler_zeit"] < 0.5
            self._json(antwort)
        else:
            self.send_error(404)

    def do_POST(self):
        """
        @brief Handle POST /api/sollwert: the user entered a setpoint in the browser.
        @details
        Expected body: @c {"modus": 1, "sollwert": 1500}.
        Validation: JSON must parse, @c modus must be 0, 1 or 2 (else HTTP 400).
        The value is then limited to +-(MOTOR_MAX_RPM / gearbox ratio) for the
        speed mode or to +-MAX_WINKEL for the angle mode; mode 0 forces the
        setpoint to 0.  The result is stored in @ref zustand and from there
        picked up by @ref sende_thread within 100 ms.
        """
        if self.path != "/api/sollwert":
            self.send_error(404)
            return
        try:
            laenge = int(self.headers.get("Content-Length", 0))
            daten = json.loads(self.rfile.read(laenge))
            modus = int(daten["modus"])
            sollwert = float(daten["sollwert"])
        except (ValueError, KeyError, TypeError):
            self._json({"fehler": "Ungueltige Eingabe"}, 400)
            return
        if modus not in MODE_NAMEN:
            self._json({"fehler": "Unbekannte Betriebsart"}, 400)
            return
        # limit the input to the permitted range
        with lock:
            uebersetzung = zustand["uebersetzung"]
        grenze = MOTOR_MAX_RPM / uebersetzung if modus == MODE_DREHZAHL else MAX_WINKEL
        sollwert = max(-grenze, min(grenze, sollwert))
        if modus == MODE_AUS:
            sollwert = 0.0
        with lock:
            zustand["modus"] = modus
            zustand["sollwert"] = sollwert
        self._json({"ok": True, "modus": modus, "sollwert": sollwert})

    def log_message(self, *args):
        """@brief Suppress the default one-line log entry per request in the console."""
        pass        # no console line per page request


## The complete web page (HTML + CSS + JavaScript) as one string; delivered on
## GET "/".  Raw string, so backslashes in the JavaScript are kept as they are.
## Structure: control card (mode buttons, input, STOP), two dials, tiles with
## controller values, connection dots, history plot, then the script that polls
## /api/status every 250 ms and redraws everything.
SEITE = r"""<!doctype html>
<html lang="de"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Motorsteuerung</title>
<style>
  body{font-family:system-ui,sans-serif;margin:0;background:#101418;color:#e8edf2}
  main{max-width:820px;margin:0 auto;padding:16px}
  h1{font-size:20px;margin:0 0 12px}
  .karte{background:#1a2128;border-radius:10px;padding:14px;margin-bottom:12px}
  .zeile{display:flex;gap:10px;flex-wrap:wrap;align-items:center}
  .gross{font-size:30px;font-weight:600}
  .klein{font-size:13px;color:#8fa0b0}
  .kachel{flex:1;min-width:140px}
  button{font-size:16px;padding:10px 14px;border:0;border-radius:8px;background:#2f6fed;color:#fff;cursor:pointer}
  button.aus{background:#d23c3c}
  button.sek{background:#37424e}
  button.aktiv{outline:3px solid #8fb4ff}
  input{font-size:18px;padding:9px;border-radius:8px;border:1px solid #37424e;background:#0e1216;color:#fff;width:140px}
  .punkt{display:inline-block;width:10px;height:10px;border-radius:50%;background:#d23c3c;margin-right:5px}
  .punkt.ok{background:#3cc46a}
  .warn{color:#ffb454;font-weight:600}
  canvas{width:100%;height:220px;display:block}
  .rund{flex:1;min-width:240px;max-width:360px;text-align:center}
  .rund canvas{height:auto;aspect-ratio:1}
</style></head><body><main>
<h1>Motorsteuerung</h1>

<!-- Control card: choose mode (rpm / angle), enter value, set or stop -->
<div class="karte">
  <div class="zeile">
    <button id="b1" class="sek" onclick="modus(1)">Drehzahl</button>
    <button id="b2" class="sek" onclick="modus(2)">Winkel</button>
    <input id="wert" type="number" step="any" value="0">
    <span id="einheit" class="klein">U/min</span>
    <button onclick="senden()">Setzen</button>
    <button class="aus" onclick="stopp()">STOPP</button>
  </div>
  <div class="klein" style="margin-top:8px">
    Winkel: 360 = eine Umdrehung, 0 = Position beim Einschalten von ESP1.
  </div>
</div>

<!-- Two round instruments (canvas) drawn by rundinstrument() -->
<div class="karte zeile" style="justify-content:center">
  <div class="rund"><div class="klein">Drehzahl Ausgang (U/min)</div><canvas id="rpmdial" width="400" height="400"></canvas></div>
  <div class="rund"><div class="klein">Winkel Ausgang</div><canvas id="winkeldial" width="400" height="400"></canvas></div>
</div>

<!-- Tiles: controller setpoint, motor-shaft speed + gearbox ratio, PWM drive -->
<div class="karte zeile">
  <div class="kachel"><div class="klein">Sollwert im Regler</div><div class="gross" id="soll">-</div><div class="klein" id="sollinfo">-</div></div>
  <div class="kachel"><div class="klein">Motordrehzahl (vor Getriebe)</div><div class="gross" id="motorrpm">-</div><div class="klein" id="getriebe">-</div></div>
  <div class="kachel"><div class="klein">Motor-Ansteuerung</div><div class="gross" id="aus">-</div><div class="klein">% PWM</div></div>
</div>

<!-- Connection dots: green = packets received within the last 0.5 s -->
<div class="karte">
  <span class="punkt" id="p1"></span><span class="klein">ESP1 (Encoder)</span>&nbsp;&nbsp;
  <span class="punkt" id="p2"></span><span class="klein">ESP2 (Regler)</span>
  <span id="warn" class="warn"></span>
</div>

<!-- History plot (canvas) drawn by zeichne() -->
<div class="karte">
  <div class="klein">Verlauf der letzten 60 s (blau = Ist, orange = Soll)</div>
  <canvas id="plot" width="800" height="220"></canvas>
</div>

<script>
// Mode currently selected for the input field: 1 = rpm, 2 = angle.
let aktModus = 1;   // mode selected for the input field

/**
 * Select the mode for the next "Setzen" (set) press: switches the unit label
 * and highlights the chosen button.  Does NOT send anything.
 * @param {number} m 1 = speed (U/min), 2 = angle (Grad)
 */
function modus(m){
  aktModus = m;
  document.getElementById('einheit').textContent = (m==1) ? 'U/min' : 'Grad';
  document.getElementById('b1').classList.toggle('aktiv', m==1);
  document.getElementById('b2').classList.toggle('aktiv', m==2);
}
/**
 * Send mode and setpoint to the server (POST /api/sollwert).
 * @param {number} m mode: 0 off, 1 speed, 2 angle
 * @param {number} w setpoint in U/min or degree
 */
async function post(m, w){
  await fetch('/api/sollwert', {method:'POST', body: JSON.stringify({modus:m, sollwert:w})});
}
/** "Setzen" button: send the entered value with the selected mode (empty/invalid input counts as 0). */
function senden(){ post(aktModus, parseFloat(document.getElementById('wert').value) || 0); }
/** "STOPP" button: set the input to 0 and send mode 0 (motor off). */
function stopp(){ document.getElementById('wert').value = 0; post(0, 0); }
modus(1);


// ---- Round instrument (speedometer) -------------------------------------------
/**
 * Draw one round instrument (speedometer style) on a canvas: scale ring,
 * tick marks with numbers, orange setpoint marker, pointer for the actual
 * value and the value as text in the centre.
 * @param {HTMLCanvasElement} c   target canvas (square)
 * @param {number}  ist   actual value (pointer)
 * @param {?number} soll  setpoint (orange triangle) or null for no marker
 * @param {boolean} ok    false = ESP1 not connected: grey pointer, "-" as text
 * @param {Object}  cfg   settings of this instrument:
 *   cfg.grad(v)    converts a value to degrees (0 = top, clockwise)
 *   cfg.ticks      list of scale ticks [{v, text}]; text present = long tick with label
 *   cfg.text       text in the centre,  cfg.einheit  small line below it
 *   cfg.vollkreis  true = full circle ring (angle), else arc cfg.von .. cfg.bis degrees
 */
function rundinstrument(c, ist, soll, ok, cfg){
  const g = c.getContext('2d'), W = c.width, m = W/2, r = W*0.42;
  const rad = v => (cfg.grad(v) - 90) * Math.PI / 180;   // canvas: 0 rad = right
  g.clearRect(0, 0, W, W);
  // scale ring
  g.lineWidth = 14; g.strokeStyle = '#26303a'; g.beginPath();
  if(cfg.vollkreis) g.arc(m, m, r, 0, 2*Math.PI);
  else g.arc(m, m, r, (cfg.von-90)*Math.PI/180, (cfg.bis-90)*Math.PI/180);
  g.stroke();
  // tick marks and numbers
  g.fillStyle = '#8fa0b0'; g.font = '22px sans-serif'; g.textAlign = 'center'; g.textBaseline = 'middle';
  cfg.ticks.forEach(t => {
    const a = rad(t.v), lang = t.text !== undefined;
    g.lineWidth = lang ? 3 : 1.5; g.strokeStyle = lang ? '#c5d0da' : '#5d6b78';
    g.beginPath();
    g.moveTo(m + Math.cos(a)*(r-(lang?30:20)), m + Math.sin(a)*(r-(lang?30:20)));
    g.lineTo(m + Math.cos(a)*(r-8), m + Math.sin(a)*(r-8));
    g.stroke();
    if(lang) g.fillText(t.text, m + Math.cos(a)*(r-52), m + Math.sin(a)*(r-52));
  });
  // setpoint marker (orange triangle at the outer edge)
  if(soll !== null){
    const a = rad(soll), px = m + Math.cos(a)*(r+16), py = m + Math.sin(a)*(r+16);
    g.fillStyle = '#ffb454'; g.beginPath();
    g.moveTo(px, py);
    g.lineTo(m + Math.cos(a)*(r+2) - Math.sin(a)*9, m + Math.sin(a)*(r+2) + Math.cos(a)*9);
    g.lineTo(m + Math.cos(a)*(r+2) + Math.sin(a)*9, m + Math.sin(a)*(r+2) - Math.cos(a)*9);
    g.closePath(); g.fill();
  }
  // pointer (actual value)
  const a = rad(ist), farbe = ok ? '#5b9bff' : '#55606b';
  g.strokeStyle = farbe; g.lineWidth = 6; g.lineCap = 'round';
  g.beginPath(); g.moveTo(m, m); g.lineTo(m + Math.cos(a)*(r-36), m + Math.sin(a)*(r-36)); g.stroke();
  g.fillStyle = farbe; g.beginPath(); g.arc(m, m, 12, 0, 2*Math.PI); g.fill();
  // number in the centre
  g.fillStyle = '#e8edf2'; g.font = '600 46px system-ui,sans-serif';
  g.fillText(ok ? cfg.text : '-', m, m + r*0.30);
  g.fillStyle = '#8fa0b0'; g.font = '20px sans-serif';
  g.fillText(cfg.einheit, m, m + r*0.30 + 34);
}

// Speed: -MAX ... +MAX U/min, zero is at the top (arc from -135 to +135 degrees).
// MAX comes from the server (motor maximum speed / gearbox ratio), so the
// scale adapts automatically: 3000 without gearbox, 100 at 30:1.
let rpmMax = 3000, rpmTicks = [];
/**
 * Build the scale of the speed dial for +-max.  Picks a "nice" label spacing
 * (1, 2 or 5 times a power of ten) and four ticks per label; fills the
 * globals rpmMax and rpmTicks.
 * @param {number} max end of the scale in U/min at the gearbox output
 */
function rpmSkalaBauen(max){
  // choose a "nice" spacing of the numbers (1, 2 or 5 times a power of ten)
  const roh = max / 2.5, p = Math.pow(10, Math.floor(Math.log10(roh))), m = roh / p;
  const gross = (m < 1.5 ? 1 : m < 3.5 ? 2 : m < 7.5 ? 5 : 10) * p;
  rpmMax = max; rpmTicks = [];
  const n = Math.floor(max / gross * 4);           // number of ticks per side (4 per number)
  for(let i = -n; i <= n; i++){
    const v = i * gross / 4, w = Math.round(v*100)/100;
    rpmTicks.push(i % 4 == 0 ? {v: v, text: Math.abs(w) >= 1000 ? (w/1000)+'k' : String(w)} : {v: v});
  }
}
rpmSkalaBauen(rpmMax);
/**
 * Draw the speed dial (values limited to +-rpmMax; zero at the top).
 * @param {number}  ist       actual speed (U/min)
 * @param {number}  soll      setpoint (U/min)
 * @param {boolean} ok        ESP1 connected?
 * @param {boolean} sollAktiv show the setpoint marker (only in speed mode)
 */
function zeigeRpm(ist, soll, ok, sollAktiv){
  const k = v => Math.max(-rpmMax, Math.min(rpmMax, v));
  rundinstrument(document.getElementById('rpmdial'), k(ist), sollAktiv ? k(soll) : null, ok, {
    grad: v => k(v) / rpmMax * 135, von: -135, bis: 135, ticks: rpmTicks,
    text: ist.toFixed(rpmMax < 200 ? 1 : 0), einheit: 'U/min'
  });
}

// Angle: full circle, 0 degrees at the top, positive clockwise
const winkelTicks = [];
for(let v = 0; v < 360; v += 15)
  winkelTicks.push(v % 90 == 0 ? {v: v, text: String(v)} : {v: v});
const mod360 = v => ((v % 360) + 360) % 360;
/**
 * Draw the angle dial: full circle, 0 degree at the top, clockwise positive;
 * the centre shows the angle modulo 360 and the number of full revolutions.
 * @param {number}  ist       actual angle (degree, multi-turn)
 * @param {number}  soll      setpoint angle (degree)
 * @param {boolean} ok        ESP1 connected?
 * @param {boolean} sollAktiv show the setpoint marker (only in angle mode)
 */
function zeigeWinkel(ist, soll, ok, sollAktiv){
  const umdr = Math.trunc(ist / 360);     // full revolutions since start
  rundinstrument(document.getElementById('winkeldial'), ist, sollAktiv ? soll : null, ok, {
    grad: v => mod360(v), vollkreis: true, ticks: winkelTicks,
    text: mod360(ist).toFixed(1) + '°', einheit: 'Umdrehungen: ' + umdr
  });
}
zeigeRpm(0, 0, false, false); zeigeWinkel(0, 0, false, false);

/**
 * Draw the history plot: actual value (blue) and setpoint (orange) of the last
 * 60 s.  Plots the angle if the controller is in angle mode, else the speed.
 * @param {Array<{t:number,rpm:number,winkel:number,soll:number,modus:number}>} v history from /api/status
 */
function zeichne(v){
  const c = document.getElementById('plot'), g = c.getContext('2d');
  g.clearRect(0,0,c.width,c.height);
  if(v.length < 2) return;
  // draw the quantity that matches the current mode
  const w = v[v.length-1].modus == 2;
  const ist = v.map(p => w ? p.winkel : p.rpm), soll = v.map(p => p.soll);
  const alle = ist.concat(soll);
  let lo = Math.min(...alle, 0), hi = Math.max(...alle, 1);
  if(hi - lo < 1) hi = lo + 1;
  const y = x => c.height - 10 - (x - lo) / (hi - lo) * (c.height - 20);
  const X = i => i / (v.length - 1) * c.width;
  g.strokeStyle = '#37424e'; g.beginPath(); g.moveTo(0,y(0)); g.lineTo(c.width,y(0)); g.stroke();
  [[soll,'#ffb454'],[ist,'#5b9bff']].forEach(([d,f]) => {
    g.strokeStyle = f; g.lineWidth = 2; g.beginPath();
    d.forEach((val,i) => i ? g.lineTo(X(i), y(val)) : g.moveTo(X(i), y(val)));
    g.stroke();
  });
  g.fillStyle = '#8fa0b0'; g.font = '12px sans-serif';
  g.fillText(hi.toFixed(0), 4, 14); g.fillText(lo.toFixed(0), 4, c.height-14);
}

/**
 * Poll /api/status, adapt the dial scale to the gearbox ratio and update all
 * dials, tiles, connection dots, the safety warning and the plot.
 * Called every 250 ms; network errors are ignored (the next call retries).
 */
async function aktualisieren(){
  try{
    const s = await (await fetch('/api/status')).json();
    // adapt the scale to the gearbox (ESP1 reports the ratio)
    if(Math.abs(s.rpm_max - rpmMax) > 1e-6) rpmSkalaBauen(s.rpm_max);
    document.getElementById('motorrpm').textContent = s.esp1_ok ? s.motor_rpm.toFixed(0) : '-';
    document.getElementById('getriebe').textContent = s.uebersetzung == 1 ? 'kein Getriebe' : 'Getriebe ' + s.uebersetzung.toFixed(2).replace(/\.?0+$/, '') + ':1';
    // show the setpoint marker only in the active mode
    zeigeRpm(s.ist_rpm, s.regler_soll, s.esp1_ok, s.esp2_ok && s.regler_modus == 1);
    zeigeWinkel(s.ist_winkel, s.regler_soll, s.esp1_ok, s.esp2_ok && s.regler_modus == 2);
    document.getElementById('soll').textContent = s.esp2_ok ? s.regler_soll.toFixed(1) : '-';
    document.getElementById('sollinfo').textContent = s.esp2_ok ? ['AUS','U/min','Grad'][s.regler_modus] : '-';
    document.getElementById('aus').textContent = s.esp2_ok ? s.ausgang_prozent.toFixed(1) : '-';
    document.getElementById('p1').className = 'punkt' + (s.esp1_ok ? ' ok' : '');
    document.getElementById('p2').className = 'punkt' + (s.esp2_ok ? ' ok' : '');
    document.getElementById('warn').textContent = (s.esp2_ok && s.sicherheit) ?
      '   Sicherheitsabschaltung aktiv (Messwert oder Sollwert fehlt)' : '';
    zeichne(s.verlauf);
  }catch(e){}
}
setInterval(aktualisieren, 250);
</script></main></body></html>
"""


def main():
    """
    @brief Program entry: read the command line, start the threads and the web server.
    @details
    Arguments (all optional; defaults are the constants at the top of the file):
    --esp2-ip, --http-port (default 8080), --port-sollwert, --port-messwert,
    --port-regler.  Starts @ref empfangs_thread, @ref sende_thread and
    @ref verlauf_thread as daemon threads and then serves HTTP in the main
    thread until Ctrl+C.
    """
    global IP_ESP2, PORT_SOLLWERT, PORT_MESSWERT, PORT_REGLER
    ap = argparse.ArgumentParser(description="Web-Dashboard fuer die Motorsteuerung")
    ap.add_argument("--esp2-ip", default=IP_ESP2, help="IP-Adresse von ESP2")
    ap.add_argument("--http-port", type=int, default=8080, help="Port der Webseite")
    ap.add_argument("--port-sollwert", type=int, default=PORT_SOLLWERT)
    ap.add_argument("--port-messwert", type=int, default=PORT_MESSWERT)
    ap.add_argument("--port-regler", type=int, default=PORT_REGLER)
    a = ap.parse_args()
    IP_ESP2, PORT_SOLLWERT = a.esp2_ip, a.port_sollwert
    PORT_MESSWERT, PORT_REGLER = a.port_messwert, a.port_regler

    for ziel in (empfangs_thread, sende_thread, verlauf_thread):
        threading.Thread(target=ziel, daemon=True).start()

    server = ThreadingHTTPServer(("", a.http_port), Handler)
    print(f"Dashboard laeuft: http://<IP-des-Pi>:{a.http_port}   (Beenden mit Strg+C)")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nBeendet.")


if __name__ == "__main__":
    main()
