# Prototipo de captura de movimiento híbrido IMU y radar PCR

Prueba de concepto de un sistema de dispositivos móviles de captura de datos de movimiento y distancia a partir de una IMU (BNO08x) y un radar de pulso coherente (PCR): el módulo Acconeer XM125, que contiene el sensor A121.

Universidad Católica del Uruguay, 2026.

## Motivación

Este proyecto parte de la base de un proyecto anterior (Imbert et al., en prensa), en el cual se utilizaron sensores ultrasónicos en lugar de un radar PCR. En esa investigación se encontraron limitantes de precisión y del rango de funcionamiento del ultrasonido. Motivados por este problema, decidimos implementar un radar de pulso coherente en su lugar para evaluar si esta tecnología podría ser una mejor alternativa.

Es importante tener en cuenta que para el desarrollo del prototipo partimos de la base ya establecida en el prototipo de ultrasonido (Imbert y Ferreira, 2025; Imbert et al., en prensa).

## Objetivos

- Desarrollar un dispositivo capaz de medir orientación y distancia.
- Comparar el rendimiento del PCR con el ultrasonido.
- Evaluar el rendimiento del PCR para la medición de distancia en movimiento.

## Arquitectura

![Esquema del funcionamiento principal del prototipo](docs/img/Esquema_de_funcionamiento.png)

*Figura 1. Esquema del funcionamiento principal del prototipo.*

Decidimos realizar la captura de movimiento mediante 2 dispositivos: un *master* (radar + IMU BNO08x) y un *slave* (reflector + IMU BNO08x). Seleccionamos una Raspberry Pi Zero W como CPU principal (contenida en el *master*) y una Raspberry Pi Pico W para el *slave*.

<!-- VERIFICAR: más abajo el texto original decía "Raspberry Pi Zero 2 W". Unifiqué en "Zero W", que es lo que dice el póster. Si la placa real es la Zero 2 W, cambiarlo en los dos lugares. -->

El *master* lee su IMU y el radar a 20 Hz. El *slave* lee su propia IMU y envía los datos por TCP, a través de una red Wi-Fi generada por el *master*.

## Conexiones

Una vez decidida la estructura principal, elegimos los protocolos a utilizar para cada dispositivo. Luego de una exploración exhaustiva decidimos conectar las IMU mediante I2C y el módulo Acconeer XM125 mediante UART, debido a que al utilizar distintos protocolos nos aseguraríamos el aislamiento de los sistemas de comunicación de cada componente. Una vez decididos los protocolos, realizamos un esquemático y los probamos.

![Esquemático de conexión entre el XM125 y la Raspberry Pi](docs/img/Esquemático.jpg)

*Figura 2. Esquemático de conexión del XM125 con la Raspberry Pi Zero W.*

Este esquemático muestra la conexión del XM125 con la Raspberry Pi Zero W, la cual no nos fue nada trivial, ya que es necesario alimentar el radar con 1,8 V y 3,3 V. Además, si se desean imprimir todos los datos que el radar está captando, es necesario utilizar CTS (Clear to Send) y RTS (Request to Send), que son las señales clásicas de control de flujo por hardware para UART.

<!-- VERIFICAR: agregar la cita de la documentación del XM125 que respalda la alimentación de 1,8 V y 3,3 V y el uso de CTS/RTS. -->

## Carcasa

Por otro lado, diseñamos y testeamos distintas carcasas para contener toda la electrónica previamente descripta.

![Vista frontal de la carcasa del prototipo (master)](docs/img/Prototipo_master.png)

*Figura 3. Vista frontal de la carcasa del prototipo (master).*

Y por dentro:

![Vista interior de la carcasa del master, con la electrónica](docs/img/Prototipo_master_electronica.png)

*Figura 4. Interior de la carcasa del master, con la electrónica.*

## Banco de pruebas

Para realizar distintas pruebas de manera repetitiva y poder comparar resultados, diseñamos un péndulo motorizado. Mediante un motor paso a paso de alto torque, el péndulo mueve una estructura rígida con la intención de simular una tibia, con un movimiento angular de ±36°. Para esta investigación solo intentamos simular un movimiento sinusoidal con una frecuencia de 2 a 3 Hz.

<!-- VERIFICAR: en los gráficos del póster se ven unas 9 oscilaciones en 20 s (cerca de 0,45 Hz). Confirmar si "2 a 3 Hz" es una frecuencia o si en realidad es un período de 2 a 3 s. -->

![Péndulo motorizado en movimiento](docs/Pendulo-Motorizado.gif)

*Figura 5. Péndulo motorizado en funcionamiento.*

Incorporamos un reflector de aluminio en forma de arco para proporcionar una superficie de reflexión al radar. Registramos las mediciones de distancia del radar PCR y del sensor de ultrasonido y, de forma sincrónica, utilizamos un sistema de ArUco y cámaras para registrar el movimiento del péndulo.

## Resultados

<!-- PENDIENTE: agregar los dos gráficos de distancia en función del tiempo (ultrasonido y radar PCR), por ejemplo en docs/img/, con sus pies de figura. -->

| Sensor | Error RMS | Mediana del error absoluto |
|---|---|---|
| Radar PCR (A121) | 3,84 mm | 1,82 mm |
| Ultrasonido | 3,29 mm | 1,89 mm |

Estos valores corresponden al error respecto al ajuste geométrico utilizado en el análisis y no representan una medición de exactitud absoluta respecto a una verdad terreno.

El radar midió un rango de distancias menor que el ultrasonido. Esto es consistente con la atenuación de la señal fuera del haz principal del sensor (HPBW de 53°–65°), que el péndulo supera en sus extremos (±36°) (Acconeer AB, 2025, p. 2).

<!-- PENDIENTE: agregar los resultados de orientación (IMU) y de sincronización entre master y slave. El póster remite a este repositorio para esa evidencia. -->

## Limitaciones

- La geometría y orientación del reflector pueden influir en la respuesta del radar.
- Esta metodología solo representa las condiciones dinámicas de un péndulo motorizado.
- En los ángulos extremos del recorrido, el reflector queda fuera del haz principal del radar.

## Software

<!-- PENDIENTE: describir qué hace el código y cómo ejecutarlo (dependencias, comandos). -->

- `src/`: código fuente.
- `tests/`: pruebas.

## Cómo citar

Moreira, B., y Martínez, M. P. (2026). *Prototipo de captura de movimiento híbrido IMU y radar PCR* [Software]. GitHub. https://github.com/BruniliomUY/Prototipo-de-captura-de-movimiento-hibrido-IMU-y-radar-PCR

## Referencias

Acconeer AB. (2025). *A121 pulsed coherent radar (PCR): Datasheet* (v1.8). https://developer.acconeer.com/download/a121-datasheet

Imbert, N., y Ferreira, M. (2025). *Desarrollo de sistema de dispositivos portables para posicionamiento relativo* [Memoria de grado no publicada]. Universidad Católica del Uruguay.

Imbert, N., Ferreira, M., Moreira, B., Martinez, M. P., Iturralde, P., y Miguez, M. (en prensa). Development of a portable device system for relative positioning and movement estimation in gait analysis. En *2026 IEEE URUCON*. IEEE.

## Autores

- Bruno Moreira — [@BruniliomUY](https://github.com/BruniliomUY)
- María Pilar Martínez — [@mp1710](https://github.com/mp1710)

<!-- PENDIENTE: agregar licencia (archivo LICENSE) y enlace al póster en PDF. -->