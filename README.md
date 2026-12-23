# Prototipo de captura de movimiento híbrido IMU y radar PCR

Prueba de concepto de un sistema de dispositivos móviles para la captura de datos de movimiento y distancia a partir de una IMU (BNO08x) y un radar de pulso coherente (PCR): el módulo Acconeer XM125, que contiene el sensor A121.

Universidad Católica del Uruguay, 2026.

## Motivación

Este proyecto parte de un trabajo anterior (Imbert et al., en prensa), en el cual se utilizaron sensores ultrasónicos en lugar de un radar PCR. En esa investigación se encontraron limitaciones en la precisión y en el rango de funcionamiento del ultrasonido. Motivados por este problema, decidimos implementar un radar de pulso coherente en su lugar, para evaluar si esta tecnología puede ser una mejor alternativa.

Para el desarrollo del prototipo partimos de la base ya establecida en el prototipo de ultrasonido (Imbert y Ferreira, 2025; Imbert et al., en prensa).

## Objetivos

- Desarrollar un dispositivo capaz de medir orientación y distancia.
- Comparar el rendimiento del PCR con el del ultrasonido.
- Evaluar el rendimiento del PCR para la medición de distancia en movimiento.

## Arquitectura

<p align="center">
  <img src="docs/img/Esquema_de_funcionamiento.png" alt="Esquema del funcionamiento principal del prototipo" width="600">
</p>

*Figura 1. Esquema del funcionamiento principal del prototipo.*

Decidimos realizar la captura de movimiento mediante dos dispositivos: un *master* (radar + IMU BNO08x) y un *slave* (reflector + IMU BNO08x). Seleccionamos una Raspberry Pi Zero W como CPU principal (contenida en el *master*) y una Raspberry Pi Pico W para el *slave*.

<!-- VERIFICAR: más abajo el texto original decía "Raspberry Pi Zero 2 W". Unifiqué en "Zero W", que es lo que dice el póster. Si la placa real es la Zero 2 W, cambiarlo en los dos lugares. -->

El *master* lee su IMU y el radar a 20 Hz. El *slave* lee su propia IMU y envía los datos por TCP, a través de una red Wi-Fi generada por el *master*.

## Conexiones

Una vez decidida la estructura principal, elegimos los protocolos a utilizar para cada dispositivo. Luego de una exploración exhaustiva, decidimos conectar las IMU mediante I2C y el módulo Acconeer XM125 mediante UART: al utilizar protocolos distintos, nos aseguramos de aislar los sistemas de comunicación de cada componente. Con los protocolos definidos, realizamos un esquemático y lo probamos.

<p align="center">
  <img src="docs/img/Esquemático.jpg" alt="Esquemático de conexión entre el XM125 y la Raspberry Pi" width="600">
</p>

*Figura 2. Esquemático de conexión del XM125 con la Raspberry Pi Zero W.*

El esquemático muestra la conexión del XM125 con la Raspberry Pi Zero W, que no nos resultó nada trivial, ya que es necesario alimentar el radar con 1,8 V y 3,3 V. Además, si se desea imprimir todos los datos que el radar está captando, es necesario utilizar CTS (*Clear to Send*) y RTS (*Request to Send*), que son las señales clásicas de control de flujo por hardware para UART.

También fue necesario agregar reguladores de voltaje: uno para alimentar la Raspberry Pi con 5 V desde la batería de 1000 mAh, y otro para alimentar el radar con 1,8 V desde los 5 V de la Raspberry Pi.

## Carcasa

Diseñamos y probamos distintas carcasas para contener toda la electrónica descripta en la sección anterior.

<p align="center">
  <img src="docs/img/Prototipo_master_slave.jpeg" alt="Vista frontal de la carcasa del prototipo (master y slave)" width="450">
</p>

*Figura 3. Vista frontal de la carcasa del prototipo (master y slave).*

<p align="center">
  <img src="docs/img/Prototipo_master_electronica.png" alt="Vista interior de la carcasa del master, con la electrónica" width="450">
</p>

*Figura 4. Interior de la carcasa del master, con la electrónica.*

## Software

- `src/`: código utilizado en el prototipo.
- `tests/`: pruebas.

Elegimos realizar la comunicación entre los dispositivos (*master* y *slave*) mediante Wi-Fi, usando TCP. El *slave* envía toda la información a un puerto específico del *master*, que luego la almacena.

Creamos una interfaz gráfica para extraer todos los datos y controlar el inicio y la detención de la medida desde un dispositivo externo. Esta herramienta nos permitió evaluar el rendimiento del prototipo rápidamente.

<p align="center">
  <img src="docs/img/Interfaz_Grafica.png" alt="Interfaz gráfica de control" width="600">
</p>

*Figura 5. Interfaz gráfica de control.*

Debido a la complejidad del radar, para este programa decidimos utilizar la herramienta Acconeer Exploration Tool, que nos permite controlarlo de una forma más sencilla.

En cuanto al sistema operativo del *master*, optamos por Raspberry Pi OS Lite (64-bit).

## Banco de pruebas

Para realizar distintas pruebas de manera repetitiva y poder comparar resultados, diseñamos un péndulo motorizado. Mediante un motor paso a paso de alto torque, el péndulo mueve una estructura rígida que simula una tibia, con un movimiento angular de ±36°. Para esta investigación solo intentamos simular un movimiento sinusoidal con una frecuencia de 2 a 3 Hz.

<!-- VERIFICAR: en los gráficos del póster se ven unas 9 oscilaciones en 20 s (cerca de 0,45 Hz). Confirmar si "2 a 3 Hz" es una frecuencia o si en realidad es un período de 2 a 3 s. -->

<p align="center">
  <img src="docs/img/Pendulo-Motorizado.gif" alt="Péndulo motorizado en movimiento" width="400">
</p>

*Figura 6. Péndulo motorizado en funcionamiento.*

Incorporamos un reflector de aluminio en forma de arco para proporcionar una superficie de reflexión al radar. Registramos las mediciones de distancia del radar PCR y del sensor de ultrasonido y, de forma sincrónica, utilizamos un sistema de marcadores ArUco y cámaras para registrar el movimiento del péndulo, (como se explica en la session ### Sistema de trackeo con marcadores ArUcos).

## Pruebas y trabajo adicional

### Consumo

Entre las pruebas que realizamos para caracterizar el rendimiento del prototipo están las de consumo. Debido a múltiples problemas con la batería, decidimos medir el consumo utilizando el hardware Otii.

<p align="center">
  <img src="docs/img/Caraterizacion_de_consumo_con_OTII.png" alt="Cálculo del consumo máximo del prototipo" width="600">
</p>

*Figura 7. Cálculo del consumo máximo del prototipo (master).*

Con estas mediciones llegamos a un cálculo aproximado de 3 días de duración de la batería. Sin embargo, debido al estado real de la batería, no logramos comprobar si esta predicción se cumple en la práctica.

### Geometría de los reflectores

Por las características del radar y del experimento propuesto (péndulo motorizado), surgió la duda de si los resultados de la medida de distancia cambiarían al reemplazar la placa plana de aluminio por otra geometría y otro material. Probamos distintas geometrías y materiales con el objetivo de encontrar alguna que mejorara los resultados del experimento. Nos ayudamos de la impresión 3D y de cinta de aluminio para experimentar con formas más complejas.

<p align="center">
  <img src="docs/img/prueba_de_geometria_de_reflectores.png" alt="Diseño de reflectores de prueba" width="600">
</p>

*Figura 8. Diseño (en Fusion 360) de la geometría de los reflectores.*


### Sistema de trackeo con marcadores ArUcos

<p align="center">
  <img src="docs/img/Setup_de_toma_de_datos.png" alt="Setup de toma de datos" width="600">
</p>

Para la caracterizacion y comparacion de los dispositivos se opto por utiliar un sistema de 2 camaras (OBSBOT Meet SE (1080p/100FPS)) y ArUcos. En conjunto dse utilizo OBS con el plugiun (Source Record 0.5.0) para descargar todo el contenido al mismo tiempo de forma individual, devido a las limitantes de CPU observadas se gravao a 80FPS 1080p. Luego es procesado 

## Resultados

<!-- PENDIENTE: agregar los dos gráficos de distancia en función del tiempo (ultrasonido y radar PCR), por ejemplo en docs/img/, con sus pies de figura (serían las Figuras 9 y 10). -->

| Sensor | Error RMS | Mediana del error absoluto |
|---|---|---|
| Radar PCR (A121) | 3,84 mm | 1,82 mm |
| Ultrasonido | 3,29 mm | 1,89 mm |

Estos valores corresponden al error respecto al ajuste geométrico utilizado en el análisis y no representan una medición de exactitud absoluta respecto a una verdad terreno.

El radar midió un rango de distancias menor que el ultrasonido. Esto es consistente con la atenuación de la señal fuera del haz principal del sensor (HPBW de 53°–65°), que el péndulo supera en sus extremos (±36°) (Acconeer AB, 2025, p. 2).

A partir de los datos extraídos (`tests/`), se puede deducir que logramos crear un sistema de captura de distancia y aceleración.

## Limitaciones

- La geometría y la orientación del reflector pueden influir en la respuesta del radar.
- Esta metodología solo representa las condiciones dinámicas de un péndulo motorizado.
- En los ángulos extremos del recorrido, el reflector queda fuera del haz principal del radar.

## Trabajos a futuro

- Desarrollar una geometría de reflector mediante simulación electromagnética.
- Cambiar la batería y comprobar su duración real.
- Realizar pruebas en marcha real.

## Referencias

Acconeer AB. (2025). *A121 pulsed coherent radar (PCR): Datasheet* (v1.8). https://developer.acconeer.com/download/a121-datasheet

Imbert, N., y Ferreira, M. (2025). *Desarrollo de sistema de dispositivos portables para posicionamiento relativo* [Memoria de grado no publicada]. Universidad Católica del Uruguay.

Imbert, N., Ferreira, M., Moreira, B., Martinez, M. P., Iturralde, P., y Miguez, M. (en prensa). Development of a portable device system for relative positioning and movement estimation in gait analysis. En *2026 IEEE URUCON*. IEEE.

## Autores

- Bruno Moreira — [@BruniliomUY](https://github.com/BruniliomUY)
- María Pilar Martínez — [@mp1710](https://github.com/mp1710)

<!-- PENDIENTE: agregar licencia (archivo LICENSE) y enlace al póster en PDF. -->
