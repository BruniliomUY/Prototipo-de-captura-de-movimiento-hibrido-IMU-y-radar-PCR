# Conexion a raspberry pi 3 por pi.connect
# En la terminal:
# "sudo pigpiod"
# "python3 servo.py"

import time
from gpiozero import Servo
from gpiozero.pins.pigpio import PiGPIOFactory

PIN_SERVO = 17
PIN_FACTORY_MIN = 1000 / 1000000
PIN_FACTORY_MAX = 2000 / 1000000

factory = PiGPIOFactory()
servo = Servo(PIN_SERVO, min_pulse_width=PIN_FACTORY_MIN, max_pulse_width=PIN_FACTORY_MAX, pin_factory=factory)

AMPLITUD = 0.5
PERIODO_SEGUNDOS = 4.0   # duracion de un ciclo completo (ida y vuelta)

def posicion_suave(t, periodo, amplitud):
    fase = (t % periodo) / periodo  # 0 a 1
    if fase < 0.5:
        x = fase / 0.5
        suavizado = 6*x**5 - 15*x**4 + 10*x**3
        return amplitud * (2 * suavizado - 1)
    else:
        x = (fase - 0.5) / 0.5
        suavizado = 6*x**5 - 15*x**4 + 10*x**3
        return amplitud * (1 - 2 * suavizado)

try:
    print("Pendulo con curva suavizada (sin picos de velocidad). Ctrl+C para parar.")
    servo.value = 0
    time.sleep(1)
    # Adelanta un cuarto de periodo: en fase 0.25 la curva pasa por el centro
    tiempo_inicio = time.time() - PERIODO_SEGUNDOS * 0.25
    while True:
        tiempo_actual = time.time() - tiempo_inicio
        servo.value = posicion_suave(tiempo_actual, PERIODO_SEGUNDOS, AMPLITUD)
        time.sleep(0.02)

except KeyboardInterrupt:
    print("\nDeteniendo péndulo de forma segura...")
finally:
    servo.close()
    print("Servo liberado y GPIO limpio.")
