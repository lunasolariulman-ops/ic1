# Grupo: Luna, Solari, Ulman.

# Conexiones:
# Servo señal (naranja)        → P21
# Servo VCC (rojo)             → 5V
# Servo GND (marrón)           → GND
# Ultrasonico SERVO VCC        → 5V
# Ultrasonico SERVO Trig       → P12
# Ultrasonico SERVO Echo       → P13
# Ultrasonico SERVO GND        → GND
# Ultrasonico ESTACIONAMIENTO VCC   → 5V
# Ultrasonico ESTACIONAMIENTO Trig  → P5
# Ultrasonico ESTACIONAMIENTO Echo  → P4
# Ultrasonico ESTACIONAMIENTO GND   → GND
# Reed Switch                  → P15
# HX711 DOUT                   → P19
# HX711 SCK                    → P18
# HX711 VCC                    → 5V
# HX711 GND                    → GND

import network
import socket
import time
from machine import Pin, PWM
import _thread
import sys

AP_SSID = "ESP32-Server"
AP_PASSWORD = "12345678"

SERVO_PIN              = 21
TRIG_SERVO             = 12
ECHO_SERVO             = 13
TRIG_ESTACIONAMIENTO   = 5
ECHO_ESTACIONAMIENTO   = 4
REED_PIN               = 15
HX711_DOUT             = 19
HX711_SCK              = 18

DETECTION_SERVO        = 20   # cm — distancia activación servo
DETECTION_ESTACION     = 20   # cm — distancia activación estacionamiento
PESO_UMBRAL            = 50   # gramos — ajustar según el objeto/auto de prueba

# ── Hardware ────────────────────────────────────────────────
servo          = PWM(Pin(SERVO_PIN), freq=50)
trig_srv       = Pin(TRIG_SERVO,           Pin.OUT)
echo_srv       = Pin(ECHO_SERVO,           Pin.IN)
trig_est       = Pin(TRIG_ESTACIONAMIENTO, Pin.OUT)
echo_est       = Pin(ECHO_ESTACIONAMIENTO, Pin.IN)
reed_switch    = Pin(REED_PIN, Pin.IN, Pin.PULL_UP)

# ── Estado global ───────────────────────────────────────────
object_servo    = False   # ultrasónico del servo
object_estacion = False   # ultrasónico del estacionamiento
magnet_present  = False
peso_detectado  = False   # galga (HX711)
servo_activo    = False
system_running  = True

print("\n" + "="*60)
print("  SISTEMA: ESTACIONAMIENTO + SERVO + GALGA")
print("="*60)
print(f"  WiFi: {AP_SSID} / Pass: {AP_PASSWORD}")
print(f"  Servo GPIO {SERVO_PIN} | Ultrasonico servo Trig={TRIG_SERVO} Echo={ECHO_SERVO}")
print(f"  Ultrasonico estacion Trig={TRIG_ESTACIONAMIENTO} Echo={ECHO_ESTACIONAMIENTO}")
print(f"  Reed Switch GPIO {REED_PIN}")
print(f"  HX711 DOUT={HX711_DOUT} SCK={HX711_SCK}")
print("="*60 + "\n")


# ── Galga (HX711) ─────────────────────────────────────────────
def toggle(p):
    p.value(1)
    p.value(0)


class HX711:
    def __init__(self, pd_sck=18, dout=19, gain=128):
        self.gain = gain
        if self.gain != 128:
            print("Error: Gain not supported")
            return

        self.SCALING_FACTOR = 1.0
        self.dataPin = Pin(dout, Pin.IN)
        self.pdsckPin = Pin(pd_sck, Pin.OUT, value=0)
        self.powered = False
        self.offset = 0
        self.value = 0
        self.ZERO_THRESHOLD = 5

        self.powerUp()
        time.sleep_ms(500)

    def powerUp(self):
        self.pdsckPin.value(0)
        self.powered = True

    def powerDown(self):
        if self.powered:
            self.pdsckPin.value(1)
            self.powered = False

    def isready(self):
        time.sleep_ms(1)
        return self.dataPin.value() == 0

    def raw_read(self):
        if not self.powered:
            return 0

        timeout = 0
        while not self.isready():
            time.sleep_ms(10)
            timeout += 10
            if timeout > 1000:
                return 0

        time.sleep_us(10)
        my = 0
        neg = False

        for idx in range(24):
            toggle(self.pdsckPin)
            data = self.dataPin.value()
            if idx == 0:
                neg = (data == 1)
            my = (my << 1) | data

        toggle(self.pdsckPin)

        if neg:
            my = my - (1 << 23)

        return my

    def get_median(self, lecturas):
        sorted_lecturas = sorted(lecturas)
        n = len(sorted_lecturas)
        if n % 2 == 0:
            return (sorted_lecturas[n // 2 - 1] + sorted_lecturas[n // 2]) / 2
        else:
            return sorted_lecturas[n // 2]

    def tare(self, samples=20):
        """Establece el punto cero (sin peso en la balanza)"""
        print("\n" + "="*50)
        print("TARANDO - NO coloques peso en la balanza")
        print("="*50)

        lecturas = []
        for _ in range(5):
            self.raw_read()
            time.sleep_ms(100)

        print("Tomando lecturas de referencia...")
        for i in range(samples):
            lectura = self.raw_read()
            lecturas.append(lectura)
            time.sleep_ms(150)
            if (i + 1) % 5 == 0:
                print(f"  Progreso: {i + 1}/{samples}")

        self.offset = self.get_median(lecturas)
        print(f"\n✓ Tara completada. Offset: {self.offset:.0f}")
        print("="*50 + "\n")
        return self.offset

    def calibrate_with_known_weight(self, known_weight_grams):
        print("\n" + "="*50)
        print(f"CALIBRACIÓN CON PESO CONOCIDO: {known_weight_grams}g")
        print("="*50)
        print(f"\nColoca un objeto de exactamente {known_weight_grams}g")
        print("Esperando 5 segundos...")
        for i in range(5, 0, -1):
            print(f"  {i}...")
            time.sleep(1)

        lecturas = []
        for _ in range(3):
            self.raw_read()
            time.sleep_ms(100)
        for i in range(20):
            lecturas.append(self.raw_read())
            time.sleep_ms(150)

        valor_con_peso = self.get_median(lecturas)
        diferencia = valor_con_peso - self.offset

        if abs(diferencia) < 1000:
            print("\n❌ ERROR: la diferencia es muy pequeña, revisa el peso")
            return False

        self.SCALING_FACTOR = diferencia / known_weight_grams
        print(f"\n✓ CALIBRACIÓN EXITOSA. Scaling factor: {self.SCALING_FACTOR:.2f}")

        print("\nRetira el peso de calibración. Esperando 5 segundos...")
        for i in range(5, 0, -1):
            print(f"  {i}...")
            time.sleep(1)

        lecturas = []
        for _ in range(3):
            self.raw_read()
            time.sleep_ms(100)
        for i in range(15):
            lecturas.append(self.raw_read())
            time.sleep_ms(150)

        self.offset = self.get_median(lecturas)
        print(f"✓ Nuevo punto cero: {self.offset:.0f}")
        print("="*50 + "\n")
        return True

    def read_fast(self):
        """Lectura rápida (1 muestra) — pensada para no frenar el loop principal"""
        lectura_cruda = self.raw_read()
        peso = (lectura_cruda - self.offset) / self.SCALING_FACTOR
        if abs(peso) < self.ZERO_THRESHOLD:
            peso = 0.0
        self.value = round(peso, 1)
        return self.value


# ── Servo ───────────────────────────────────────────────────
def mover_servo(angulo):
    angulo = max(0, min(180, angulo))
    us   = 500 + int(angulo / 180 * 1900)
    duty = int(us / 20000 * 65535)
    servo.duty_u16(duty)

# ── Ultrasónicos ─────────────────────────────────────────────
def medir(trig, echo):
    trig.value(0); time.sleep_us(2)
    trig.value(1); time.sleep_us(10)
    trig.value(0)

    t0 = time.ticks_us()
    while echo.value() == 0:
        if time.ticks_diff(time.ticks_us(), t0) > 30000:
            return -1

    t1 = time.ticks_us()
    while echo.value() == 1:
        if time.ticks_diff(time.ticks_us(), t1) > 30000:
            return -1

    t2 = time.ticks_us()
    dist = time.ticks_diff(t2, t1) * 0.034 / 2
    return dist if 2 < dist < 400 else -1

# ── HTML ─────────────────────────────────────────────────────
def get_html():
    occupied    = object_estacion and magnet_present
    status      = "OCUPADA"    if occupied       else "DISPONIBLE"
    color       = "red"        if occupied       else "green"
    obj_dot     = "green"      if object_estacion else "gray"
    mag_dot     = "green"      if magnet_present  else "gray"
    peso_dot    = "green"      if peso_detectado  else "gray"
    obj_text    = "SI"         if object_estacion else "NO"
    mag_text    = "SI"         if magnet_present  else "NO"
    peso_text_dot = "SI"       if peso_detectado  else "NO"
    reed_status = "CON IMÁN"   if magnet_present  else "SIN IMÁN"
    srv_text    = "GIRANDO"    if servo_activo    else "DETENIDO"

    dist_est  = medir(trig_est, echo_est)
    dist_srv  = medir(trig_srv, echo_srv)
    dist_est_text = f"{dist_est:.1f} cm" if dist_est > 0 else "Error"
    dist_srv_text = f"{dist_srv:.1f} cm" if dist_srv > 0 else "Error"
    peso_text = f"{hx711.value:.1f} g"

    html  = "HTTP/1.1 200 OK\r\nContent-Type: text/html\r\nConnection: close\r\n\r\n"
    html += "<!DOCTYPE html><html><head>"
    html += "<meta charset='UTF-8'>"
    html += "<meta name='viewport' content='width=device-width, initial-scale=1.0'>"
    html += "<title>Estacionamiento</title><style>"
    html += "*{margin:0;padding:0;box-sizing:border-box}"
    html += "body{font-family:Arial;background:linear-gradient(135deg,#667eea 0%,#764ba2 100%);min-height:100vh;padding:20px}"
    html += ".container{max-width:600px;margin:0 auto}"
    html += ".card{background:white;padding:30px;border-radius:15px;box-shadow:0 10px 30px rgba(0,0,0,0.3);margin-bottom:20px;text-align:center}"
    html += "h1{color:#333;font-size:2em;margin-bottom:10px}"
    html += ".status{font-size:2.5em;font-weight:bold;margin:20px 0;padding:20px;border-radius:10px;color:white;background:" + color + "}"
    html += ".sensor{display:inline-block;margin:10px;padding:15px;background:#f5f5f5;border-radius:10px}"
    html += ".dot{width:20px;height:20px;border-radius:50%;display:inline-block;margin-right:10px}"
    html += ".green{background:#10b981}.red{background:#ef4444}.gray{background:#d1d5db}"
    html += ".info{background:#f9fafb;padding:15px;border-radius:10px;margin-top:20px}"
    html += ".info div{padding:8px 0;border-bottom:1px solid #e5e7eb}"
    html += ".info div:last-child{border-bottom:none}"
    html += "button{background:#667eea;color:white;border:none;padding:15px 30px;border-radius:10px;font-size:1.1em;cursor:pointer;width:100%;margin-top:15px}"
    html += "button:hover{background:#5568d3}"
    html += "</style></head><body>"
    html += "<div class='container'><div class='card'>"
    html += "<h1>🅿️ Estacionamiento</h1><p>ESP32 - Plaza 1</p>"
    html += "<div class='status'>" + status + "</div>"
    html += "<div class='sensor'><span class='dot " + obj_dot + "'></span>Objeto: " + obj_text + "</div>"
    html += "<div class='sensor'><span class='dot " + mag_dot + "'></span>Imán: " + mag_text + "</div>"
    html += "<button onclick='location.reload()'>🔄 Actualizar</button>"
    html += "</div><div class='card'><div class='info'>"
    html += "<div><b>IP:</b> 192.168.4.1</div>"
    html += "<div><b>WiFi:</b> " + AP_SSID + "</div>"
    html += "<div><b>Dist. estacionamiento:</b> " + dist_est_text + "</div>"
    html += "<div><b>Dist. servo:</b> " + dist_srv_text + "</div>"
    html += "<div><b>Reed Switch:</b> " + reed_status + " (" + str(reed_switch.value()) + ")</div>"
    html += "<div><span class='dot " + peso_dot + "'></span><b>Galga:</b> " + peso_text + " (peso detectado: " + peso_text_dot + ")</div>"
    html += "<div><b>Servo:</b> " + srv_text + "</div>"
    html += "</div></div></div>"
    html += "<script>setInterval(function(){location.reload()},2000)</script>"
    html += "</body></html>"
    return html

# ── Hilo: sensores + galga + servo ───────────────────────────
def sensor_servo_thread():
    global object_servo, object_estacion, magnet_present, peso_detectado, servo_activo

    print("👁️  Hilo de sensores + galga + servo iniciado\n")

    angulo      = 0
    direccion   = 1
    last_status = None

    while system_running:
        try:
            # Ultrasónico estacionamiento
            dist_est       = medir(trig_est, echo_est)
            object_estacion = (dist_est > 0 and dist_est < DETECTION_ESTACION)

            # Reed
            magnet_present = (reed_switch.value() == 1)

            # Ultrasónico servo (entrada)
            dist_srv     = medir(trig_srv, echo_srv)
            object_servo = (dist_srv > 0 and dist_srv < DETECTION_SERVO)

            # Galga (entrada)
            peso_actual    = hx711.read_fast()
            peso_detectado = peso_actual >= PESO_UMBRAL

            # ── Lógica estacionamiento ──────────────────────
            plaza_ocupada = object_estacion and magnet_present
            if plaza_ocupada != last_status:
                print("✅ PLAZA OCUPADA" if plaza_ocupada else "❌ PLAZA LIBRE")
                last_status = plaza_ocupada

            # ── Lógica servo (ahora requiere ultrasónico Y galga) ──
            entrada_activa = object_servo and peso_detectado

            if entrada_activa and not servo_activo:
                print(f">> Auto detectado en la entrada (peso={peso_actual:.1f}g, dist={dist_srv:.1f}cm) — girando servo")
                servo_activo = True
            elif not entrada_activa and servo_activo:
                print(">> Entrada despejada — servo detenido")
                servo_activo = False

            if servo_activo:
                angulo += direccion * 5
                if angulo >= 180:
                    angulo    = 180
                    direccion = -1
                elif angulo <= 0:
                    angulo    = 0
                    direccion = 1
                mover_servo(angulo)

            time.sleep(0.05)

        except Exception as e:
            if system_running:
                print(f"⚠️  Error: {e}")
            time.sleep(0.5)

    print("👁️  Hilo detenido")

def cleanup():
    global system_running
    print("\n🛑 Deteniendo sistema...")
    system_running = False
    time.sleep(1)
    servo.duty_u16(0)
    servo.deinit()
    try:
        hx711.powerDown()
    except:
        pass
    try:
        ap.active(False)
    except:
        pass

# ── Test inicial del servo ───────────────────────────────────
print("🔧 TEST SERVO...")
for ang in [0, 90, 180, 90]:
    print(f"   → {ang}°")
    mover_servo(ang)
    time.sleep(1)
print("✓ Test listo\n")

# ── Inicializar galga (HX711) ─────────────────────────────────
print("🔧 Inicializando HX711...")
hx711 = HX711(pd_sck=HX711_SCK, dout=HX711_DOUT)

print("\n⚠️  Asegurate de que NO haya peso en la balanza")
time.sleep(2)
hx711.tare()

print("="*50)
print("CALIBRACIÓN OPCIONAL")
print("="*50)
print("Para calibrar con un peso conocido, presioná Ctrl+C")
print("ahora e ingresá el peso. Si no, esperá 10 segundos.\n")

try:
    time.sleep(10)
    print("Continuando sin calibración (las medidas pueden no ser exactas)\n")
except KeyboardInterrupt:
    print("\nIniciando calibración...")
    try:
        peso_cal = float(input("¿Cuántos gramos tiene tu peso de calibración? "))
        if 50 <= peso_cal <= 10000:
            hx711.calibrate_with_known_weight(peso_cal)
        else:
            print("Peso fuera de rango (50-10000g). Continuando sin calibrar.\n")
    except Exception:
        print("Error en calibración, continuando sin calibrar...\n")

# ── WiFi ─────────────────────────────────────────────────────
print("📡 Iniciando WiFi...")
ap = network.WLAN(network.AP_IF)
ap.active(True)
ap.config(essid=AP_SSID, password=AP_PASSWORD, authmode=network.AUTH_WPA_WPA2_PSK)
while not ap.active():
    time.sleep(0.1)
print(f"✓ WiFi activo: {ap.ifconfig()[0]}\n")

# ── Iniciar hilo ─────────────────────────────────────────────
_thread.start_new_thread(sensor_servo_thread, ())

# ── Servidor HTTP ─────────────────────────────────────────────
addr = socket.getaddrinfo('0.0.0.0', 80)[0][-1]
s = socket.socket()
s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
s.bind(addr)
s.listen(5)

print("🌐 Servidor HTTP en puerto 80")
print(f"🔗 Abrí: http://{ap.ifconfig()[0]}\n")

try:
    while True:
        try:
            cl, addr = s.accept()
            cl.recv(1024)
            cl.send(get_html().encode('utf-8'))
            cl.close()
        except Exception as e:
            print("Error HTTP:", e)
            try:
                cl.close()
            except:
                pass

except KeyboardInterrupt:
    cleanup()
    sys.exit(0)
