# Prototipo de captura de movimiento híbrido IMU y radar PCR

Prueba de concepto de un sistema de dispositivos móviles que captura datos de movimiento y distancia a partir de una IMU (BNO08x) y un radar de pulso coherente (PCR): el módulo Acconeer XM125, que contiene el sensor A121.

**Universidad Católica del Uruguay, 2026**

## Abstract

This project presents a proof of concept of a portable system that captures motion and distance using inertial measurement units (IMU, BNO08x) and a pulsed coherent radar (PCR, Acconeer A121). It builds on a previous prototype based on ultrasonic sensors (Imbert et al., in press) and evaluates whether PCR can be a better alternative for measuring distance in motion.

The system consists of two devices: a master, with the radar and an IMU, and a slave, with a reflector and an IMU, which communicate over Wi-Fi. We tested both sensors on a motorized pendulum with an angular range of ±36° and tracked its motion with two cameras and ArUco markers. Relative to a fitted geometric model, the radar, after signal processing, showed an RMS error of 3.84 mm and a median absolute error of 1.82 mm, compared with 3.29 mm and 1.89 mm for the ultrasonic sensor. These values describe the fit to the model and not absolute accuracy. The results show the potential of PCR for this application, but they do not demonstrate an improvement over ultrasound.

<p align="center">
  <img src="docs/img/Prototipo_master_slave.jpeg" alt="Vista frontal de la carcasa del prototipo (master y slave)" width="450">
  <br>
  <em>Figura 1. Vista frontal del prototipo (master y slave).</em>
</p>

## Contenido

- [Motivación](#motivación)
- [Objetivos](#objetivos)
- [Estructura del repositorio](#estructura-del-repositorio)
- [Arquitectura](#arquitectura)
- [Conexiones](#conexiones)
- [Carcasa](#carcasa)
- [Software](#software)
- [Banco de pruebas](#banco-de-pruebas)
- [Sistema de trackeo con marcadores ArUco](#sistema-de-trackeo-con-marcadores-aruco)
- [Resultados](#resultados)
- [Pruebas adicionales](#pruebas-adicionales)
- [Limitaciones](#limitaciones)
- [Trabajo a futuro](#trabajo-a-futuro)
- [Póster académico](#póster-académico)
- [Referencias](#referencias)
- [Autores](#autores)

## Motivación

Este proyecto parte de un trabajo anterior (Imbert et al., en prensa), en el que se utilizaron sensores ultrasónicos en lugar de un radar PCR. En esa investigación se encontraron limitaciones en la precisión y en el rango de funcionamiento del ultrasonido. Por ese motivo decidimos implementar un radar de pulso coherente y evaluar si esta tecnología puede ser una mejor alternativa.

Para el desarrollo partimos de la base ya establecida en el prototipo de ultrasonido (Imbert y Ferreira, 2025; Imbert et al., en prensa).

## Objetivos

- Desarrollar un dispositivo capaz de medir orientación y distancia.
- Comparar el rendimiento del PCR con el del ultrasonido.
- Evaluar el rendimiento del PCR para medir distancia en movimiento.

## Estructura del repositorio

| Carpeta | Contenido |
|---|---|
| [`src/`](src/) | Código del prototipo: *master*, *slave*, interfaz gráfica y control remoto |
| [`tests/`](tests/) | Pruebas, mediciones y código del péndulo |
| [`analisis/`](analisis/) | Procesamiento de los videos con marcadores ArUco y comparación entre sensores |
| [`docs/img/`](docs/img/) | Imágenes y gráficos |

## Arquitectura

La captura de movimiento se realiza con dos dispositivos:

| Dispositivo | Placa | Sensores y componentes |
|---|---|---|
| *Master* | Raspberry Pi Zero W | Radar XM125 e IMU BNO08x |
| *Slave* | Raspberry Pi Pico W | Reflector e IMU BNO08x |

<p align="center">
  <img src="docs/img/Esquema_de_funcionamiento.png" alt="Esquema del funcionamiento principal del prototipo" width="600">
  <br>
  <em>Figura 2. Esquema del funcionamiento principal del prototipo.</em>
</p>

El *master* lee su IMU y el radar a 20 Hz. El *slave* lee su propia IMU y envía los datos por TCP, a través de una red Wi-Fi generada por el *master*.

## Conexiones

Una vez definida la estructura principal, elegimos los protocolos de cada dispositivo. Luego de evaluar distintas opciones, conectamos las IMU mediante I2C y el módulo Acconeer XM125 mediante UART. Al usar protocolos distintos, la comunicación de cada componente queda aislada de la del otro. Con los protocolos definidos, realizamos un esquemático y lo probamos.

<p align="center">
  <img src="docs/img/Esquemático.jpg" alt="Esquemático de conexión entre el XM125 y la Raspberry Pi" width="600">
  <br>
  <em>Figura 3. Esquemático de conexión del XM125 con la Raspberry Pi.</em>
</p>

Esta conexión no nos resultó nada trivial, ya que el radar se debe alimentar con 1,8 V y 3,3 V. Además, para obtener todos los datos que capta el radar es necesario utilizar CTS (*Clear to Send*) y RTS (*Request to Send*), las señales clásicas de control de flujo por hardware para UART.

También fue necesario agregar dos reguladores de voltaje: uno para alimentar la Raspberry Pi con 5 V desde la batería de 1000 mAh y otro para alimentar el radar con 1,8 V desde los 5 V de la Raspberry Pi.

## Carcasa

Diseñamos y probamos distintas carcasas para contener toda la electrónica descripta en la sección anterior. La versión actual se muestra en la Figura 1.

<p align="center">
  <img src="docs/img/Prototipo_master_electronica.png" alt="Vista interior de la carcasa del master, con la electrónica" width="450">
  <br>
  <em>Figura 4. Interior de la carcasa del master, con la electrónica.</em>
</p>

## Software

El *master* y el *slave* se comunican por Wi-Fi mediante TCP. El *slave* envía toda la información a un puerto específico del *master*, que luego la almacena. El *master* utiliza Raspberry Pi OS Lite (64-bit).

Debido a la complejidad del radar, decidimos utilizar Acconeer Exploration Tool, que nos permite controlarlo de una forma más sencilla.

También creamos una interfaz gráfica para extraer los datos y controlar el inicio y la detención de la medida desde un dispositivo externo. Esta herramienta nos permitió evaluar rápidamente el rendimiento del prototipo.

<p align="center">
  <img src="docs/img/Interfaz_Grafica.png" alt="Interfaz gráfica de control" width="600">
  <br>
  <em>Figura 5. Interfaz gráfica de control.</em>
</p>

### Uso

Con `master.py` en ejecución en la Raspberry Pi, la medida se puede controlar desde la interfaz gráfica:

```bash
pip install numpy PyQt5 pyqtgraph
python src/interfaz_pc.py
```

O desde la terminal, reemplazando `<IP>` por la dirección del *master*:

```bash
python src/controlar.py on --host <IP>       # calibra el radar y comienza a medir
python src/controlar.py status --host <IP>   # muestra el estado actual
python src/controlar.py off --host <IP>      # detiene la medida y descarga el CSV
```

La red y la dirección del *master* se configuran para el *slave* en [`src/rpi_slave/config.py`](src/rpi_slave/config.py).

## Banco de pruebas

Para repetir las pruebas en las mismas condiciones y poder comparar los resultados, diseñamos un péndulo motorizado. Un motor paso a paso de alto torque mueve una estructura rígida que simula una tibia, con un movimiento angular de ±36°. En esta investigación solo intentamos simular un movimiento sinusoidal con una frecuencia de 2 a 3 Hz.

<p align="center">
  <img src="docs/img/Pendulo-Motorizado.gif" alt="Péndulo motorizado en movimiento" width="400">
  <br>
  <em>Figura 6. Péndulo motorizado en funcionamiento.</em>
</p>

Incorporamos un reflector de aluminio en forma de arco como superficie de reflexión para el radar. Junto con las mediciones de distancia del radar PCR y del sensor de ultrasonido, registramos el movimiento del péndulo con cámaras y marcadores ArUco (Figura 7).

## Sistema de trackeo con marcadores ArUco

<p align="center">
  <img src="docs/img/Setup_de_toma_de_datos.png" alt="Setup de toma de datos" width="600">
  <br>
  <em>Figura 7. Setup de toma de datos, con los marcadores ArUco en ambos dispositivos.</em>
</p>

Para caracterizar y comparar los dispositivos utilizamos marcadores ArUco y dos cámaras OBSBOT Meet SE (1080p a 100 FPS). Las grabamos en paralelo, cada una en su propio archivo, con OBS y el plugin Source Record 0.5.0. Debido a las limitantes de CPU que observamos, grabamos en 1080p a 80 FPS.

Procesamos los videos con scripts de Python y OpenCV. Primero detectamos los marcadores en cada cuadro de los dos videos. Con las posiciones de sus esquinas ajustamos un modelo de cuerpo rígido que gira alrededor de un eje fijo, usando ambas cámaras en conjunto, y obtuvimos el ángulo del péndulo en cada cuadro. El tamaño conocido de los marcadores nos permitió expresar las distancias en milímetros.

<p align="center">
  <img src="analisis/datos_001_analysis/overlay.jpg" alt="Marcadores ArUco detectados por las dos cámaras" width="700">
  <br>
  <em>Figura 8. Marcadores detectados (verde), marcador del péndulo según el modelo (rojo) y su trayectoria (amarillo).</em>
</p>

Estimamos el desfase entre las cámaras comparando el ángulo medido por cada una, y el desfase con cada sensor comparando el movimiento visto en video con los datos de su IMU. En el caso del radar, además, restamos el perfil estático de la señal, la filtramos y seguimos el eco del reflector por continuidad entre mediciones.

Por último, ajustamos un modelo geométrico de la distancia entre los dos dispositivos a las lecturas de cada sensor y calculamos el residuo. El orden de ejecución de los scripts se detalla en [`analisis/README.md`](analisis/README.md).

## Resultados

| Radar PCR (A121) | Ultrasonido |
|:---:|:---:|
| <img src="docs/img/1_radar_uwb_distancia_vs_tiempo_2.png" alt="Distancia en función del tiempo medida con el radar PCR" width="420"> | <img src="docs/img/1_ultrasonido_distancia_vs_tiempo_2.png" alt="Distancia en función del tiempo medida con el ultrasonido" width="420"> |

<p align="center">
  <em>Figura 9. Distancia en función del tiempo medida por cada sensor y modelo geométrico ajustado.</em>
</p>

| Sensor | Error RMS | Mediana del error absoluto |
|---|:---:|:---:|
| Radar PCR (A121), señal procesada | 3,84 mm | 1,82 mm |
| Ultrasonido | 3,29 mm | 1,89 mm |

Estos valores corresponden al error respecto del ajuste geométrico utilizado en el análisis y no representan una medición de exactitud absoluta respecto de una referencia externa.

El radar midió un rango de distancias menor que el ultrasonido. Esto es consistente con la atenuación de la señal fuera del haz principal del sensor (HPBW de 53° a 65°), que el péndulo supera en sus extremos (±36°) (Acconeer AB, 2025, p. 2).

Los datos obtenidos muestran que logramos crear un sistema de captura de distancia y aceleración. Las mediciones están disponibles en [`tests/`](tests/).

## Pruebas adicionales

### Consumo

Debido a múltiples problemas con la batería, decidimos medir el consumo del prototipo con el hardware Otii.

<p align="center">
  <img src="docs/img/Caraterizacion_de_consumo_con_OTII.png" alt="Cálculo del consumo máximo del prototipo" width="600">
  <br>
  <em>Figura 10. Cálculo del consumo máximo del prototipo (master).</em>
</p>

A partir de estas mediciones calculamos una duración aproximada de 3 días. Sin embargo, por el estado real de la batería, no logramos comprobar si esta predicción se cumple en la práctica.

### Geometría de los reflectores

Por las características del radar y del experimento, surgió la duda de si la medida de distancia cambiaría al reemplazar la placa plana de aluminio por otra geometría u otro material. Probamos distintas combinaciones con el objetivo de encontrar alguna que mejorara los resultados, y utilizamos impresión 3D y cinta de aluminio para experimentar con formas más complejas.

<p align="center">
  <img src="docs/img/prueba_de_geometria_de_reflectores.png" alt="Diseño de reflectores de prueba" width="600">
  <br>
  <em>Figura 11. Diseño de los reflectores de prueba en Fusion 360.</em>
</p>

## Limitaciones

- La geometría y la orientación del reflector pueden influir en la respuesta del radar.
- Esta metodología solo representa las condiciones dinámicas de un péndulo motorizado.
- En los ángulos extremos del recorrido, el reflector queda fuera del haz principal del radar.

## Trabajo a futuro

- Desarrollar una geometría de reflector mediante simulación electromagnética.
- Cambiar la batería y comprobar su duración real.
- Realizar pruebas en marcha real.

## Póster académico

El siguiente póster resume el desarrollo del prototipo y los resultados obtenidos.

<p align="center">
  <a href="docs/img/Poster_academico.jpeg">
    <img src="docs/img/Poster_academico.jpeg" alt="Póster académico del prototipo de captura de movimiento mediante IMU y radar de pulso coherente" width="600">
  </a>
  <br>
  <em>Figura 12. Póster académico del proyecto.</em>
</p>

## Referencias

Acconeer AB. (2025). *A121 pulsed coherent radar (PCR): Datasheet* (v1.8). https://developer.acconeer.com/download/a121-datasheet

Imbert, N., y Ferreira, M. (2025). *Desarrollo de sistema de dispositivos portables para posicionamiento relativo* [Memoria de grado no publicada]. Universidad Católica del Uruguay.

Imbert, N., Ferreira, M., Moreira, B., Martinez, M. P., Iturralde, P., y Miguez, M. (en prensa). Development of a portable device system for relative positioning and movement estimation in gait analysis. En *2026 IEEE URUCON*. IEEE.

## Autores

- Bruno Moreira ([@BruniliomUY](https://github.com/BruniliomUY))
- María Pilar Martínez ([@mp1710](https://github.com/mp1710))