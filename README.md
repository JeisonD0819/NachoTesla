<div align="center">
  <img src="https://capsule-render.vercel.app/api?type=waving&color=gradient&height=180&section=header&text=NachoTesla&fontSize=42&desc=Visión%20de%20Máquina%20•%20Vehículo%20Ackermann%20Autónomo%20•%20ROS%202%20%2B%20YOLO26&descSize=14&animation=fadeIn" width="100%" />
</div>

---

# 🚗 NachoTesla — Vehículo Ackermann autónomo con ROS 2, IMU y YOLO26

> **Resumen:** Proyecto de la asignatura *Visión de Máquina* (Universidad Nacional de Colombia, sede Bogotá). Es un prototipo a escala de carro autónomo con dirección tipo **Ackermann** que circula por una pista controlada con señales de tránsito y un semáforo. Integra tres partes: **cinemática y controladores propios en ROS 2** (`ros2_control`), un **controlador de rumbo basado en la IMU BNO085**, que mantiene el vehículo derecho y corrige la deriva típica de estos carros pequeños, y un **detector YOLO26n entrenado con un dataset propio**. El detector reconoce 5 señales y cada una dispara una acción del vehículo.

---

## 📌 Contenido del repositorio

- `src/` — Workspace de ROS 2 con todos los paquetes del vehículo.
  - `mi_ackermannvm_hardware/` — Plugin de hardware `ros2_control`. Comunica la Raspberry Pi 5 con el LEGO EV3 por TCP.
  - `mi_ackermannvm_description/` — Modelo URDF/Xacro del vehículo y mundos de simulación (`.sdf`).
  - `mi_ackermannvm_bringup/` — Launch principal y configuración de controladores.
  - `heading_control/` — Nodo PID de rumbo basado en la IMU.
  - `bno08x_ros2_driver/` — Driver ROS 2 de la IMU BNO085 por I2C.
  - `control_car/` — Paquete de control del vehículo.
  - `yolo_camara/` — Nodo de visión: captura de la cámara, inferencia YOLO (NCNN) y envío de órdenes al controlador de rumbo.
- `custom_object_detector_vehicle_y-1/` — Dataset propio en formato YOLO, exportado desde Roboflow.
- `runs/` — Resultados del entrenamiento de YOLO (métricas, curvas, matriz de confusión y pesos `best.pt`).
- `README.md`, `LICENSE`.

---

## 🗂 Estructura (vista rápida)

```
NachoTesla/
├─ src/
│  ├─ mi_ackermannvm_hardware/
│  │  ├─ include/mi_ackermann_hardware/
│  │  │  ├─ ackermann_hardware_interface.hpp
│  │  │  └─ ev3_driver.hpp            ← protocolo TCP con el EV3
│  │  ├─ src/ackermann_hardware_interface.cpp
│  │  └─ mi_ackermann_hardware.xml    ← exportación del plugin
│  ├─ mi_ackermannvm_description/
│  │  ├─ urdf/                        ← my_robot.urdf.xacro, mobile_base*.xacro
│  │  └─ world/                       ← my_world.sdf, empty.sdf
│  ├─ mi_ackermannvm_bringup/
│  │  ├─ launch/carlikebot.launch.xml
│  │  └─ config/carlikebot_controllers.yaml
│  ├─ heading_control/
│  │  └─ src/heading_pid_controller.cpp
│  ├─ bno08x_ros2_driver/
│  ├─ control_car/
│  └─ yolo_camara/
│     ├─ yolo_camara/nodo_yolo.py     ← nodo de visión
│     └─ models/best_ncnn_model/      ← modelo entrenado exportado a NCNN
├─ custom_object_detector_vehicle_y-1/
│  ├─ train/  valid/  test/           ← images/ + labels/
│  └─ data.yaml
├─ runs/yoloe26n_vehicle/             ← resultados del entrenamiento
├─ LICENSE
└─ README.md
```

---

## 🧩 Planteamiento del problema

En algunos países latinoamericanos se evidencia un alto índice de accidentes de tránsito, muchos de ellos asociados a factores que afectan el estado del conductor, como la fatiga, la distracción o el consumo de alcohol. Estos factores reducen su capacidad de reacción y suelen derivar en accidentes graves, tanto para el conductor como para los demás agentes viales.

Por esta razón, es necesario pensar en sistemas de asistencia a la conducción, es decir, en sistemas que le permitan al automóvil tomar decisiones cuando la vida del conductor o de otros agentes viales esté en peligro. Para lograrlo, el vehículo debe ser capaz de percibir su entorno e interpretarlo en tiempo real. Es aquí donde la visión de máquina se convierte en una herramienta clave: a partir de las imágenes capturadas por una cámara, el vehículo puede identificar señales, estimar dónde debe girar, reducir la velocidad o detenerse a la orilla de la vía.

No obstante, implementar estas capacidades implica retos como los cambios de iluminación, el ruido en la imagen y la necesidad de procesar la información con la rapidez suficiente para controlar el vehículo de forma estable. Para abordar este problema en un entorno controlado, el proyecto propone el desarrollo de un vehículo a escala que, con la ayuda de la visión de máquina, recorra una pista sin intervención humana. A partir de lo anterior, se plantea la siguiente pregunta de investigación:

> ***¿Puede un vehículo interactuar con una pista de manera autónoma utilizando visión de máquina?***

---

## 💡 Justificación

La importancia del proyecto radica en impactar una vida. Actualmente en Latinoamérica tenemos 100.000 fallecimientos anuales causados principalmente por factores que afectan al conductor, como embriaguez y fatiga, entre 2021 y 2024. <!-- TODO: agregar fuente de la cifra --> Con este proyecto esperamos usar las bases del curso de visión de máquina para identificar clases y de esta manera lograr que nuestro carro pueda manejar de manera autónoma, simulando el hecho de que el conductor se quede dormido o esté bajo algún efecto que no le permita manejar de manera adecuada.

---

## 🎯 Objetivos

### Objetivo general
Implementar un vehículo de conducción autónoma basado en visión de máquina capaz de procesar e identificar señales en tiempo real a través de una cámara integrada, permitiendo su navegación en un entorno establecido.

### Objetivos específicos
- Recopilar, etiquetar y estructurar un conjunto de datos (dataset) representativo que permita clasificar los elementos visuales del entorno: semáforo en rojo, semáforo en verde, paso peatonal (crosswalk), señal de parqueo y giro a la izquierda, basándonos en datasets preexistentes.
- Entrenar un modelo de detección de objetos liviano a partir del dataset consolidado.
- Desplegar el modelo para procesar la señal de la cámara e identificar las señales durante la marcha.
- Diseñar la lógica de control para traducir la detección de señales en órdenes de movimiento (avanzar, girar, detenerse y parquear).
- Evaluar el funcionamiento del vehículo autónomo integrado en un entorno de pruebas controlado.

### 🔄 Ajustes respecto al planteamiento inicial
Durante el desarrollo, el alcance se ajustó así:

| Planteamiento inicial | Implementación final | Motivo |
|---|---|---|
| Clases: semáforo rojo, semáforo verde, paso peatonal, señal de parqueo, giro a la izquierda | Clases: semáforo rojo, **semáforo amarillo**, semáforo verde, giro a la izquierda y **pare** | Ajuste al circuito finalmente acondicionado para las pruebas y las señales utilizadas |
| Dataset basado en datasets preexistentes (p. ej. BFMC) | **Dataset propio** con las señales físicas de la pista | Mejor desempeño con las señales reales del circuito |
| Órdenes: avanzar, girar, detenerse y parquear | Órdenes: avanzar, **reducir velocidad**, girar y detenerse | Consecuencia del cambio de clases |


---

## 🛠️ Desarrollo del proyecto

El proyecto se desarrolló en las tres etapas de la metodología propuesta:
1. **Preparación del entorno y los datos:** construcción de la pista, obtención de las señales físicas, ubicación de la cámara y creación del dataset.
2. **Entrenamiento del modelo:** entrenamiento y evaluación de YOLO26n.
3. **Integración y pruebas:** conexión del detector con el sistema de control, teniendo en cuenta la cinemática del vehículo, y pruebas en la pista.

### 1. Hardware

| Componente | Función |
|---|---|
| **Raspberry Pi 5** | Computador principal: ejecuta ROS 2, el controlador de rumbo y la inferencia de YOLO. |
| **LEGO Mindstorms EV3** (ev3dev) | Controlador de motores. Recibe comandos por TCP desde la Raspberry. |
| Motor **Large** EV3 | Tracción trasera. |
| Motor **Medium** EV3 | Dirección delantera. |
| **IMU BNO085** (I2C, `0x4B`) | Orientación (yaw) y velocidad angular a 100 Hz. |
| **Cámara web Logitech CH270** (HD 720p, campo visual 55°, USB-A) | Cámara monocular RGB (3 canales) que captura la vía para la detección de señales. En el nodo se usa a 320×240 px en MJPG a 30 FPS. |

### 2. Cinemática del vehículo (modelo bicicleta)

El vehículo Ackermann se modela como una **bicicleta equivalente**: una rueda virtual trasera de tracción y una rueda virtual delantera de dirección. Las ecuaciones son:

- Velocidad lineal: `v = ω_rueda · r`
- Velocidad angular: `ω = v · tan(δ) / L`
- Ángulo de dirección para una velocidad angular deseada: `δ = atan(L · ω / v)`

| Parámetro | Valor |
|---|---|
| Distancia entre ejes `L` | 0.21 m |
| Radio de rueda de tracción `r` | 0.0213 m |
| Frecuencia del `controller_manager` | 20 Hz |

Esto lo implementa el `bicycle_steering_controller` de `ros2_control`, que además calcula la odometría a partir de los encoders del EV3.

### 3. Interfaz de hardware propia (`mi_ackermannvm_hardware`)

Es un plugin `hardware_interface::SystemInterface` que conecta `ros2_control` con el EV3:

- **Ciclo de vida:** abre la conexión TCP en `on_configure` y detiene el vehículo en `on_deactivate` y `on_shutdown`.
- **Interfaces exportadas:**
  - `virtual_rear_wheel_joint` → comando de **velocidad**; estados de posición y velocidad.
  - `virtual_front_wheel_joint` → comando de **posición** (ángulo de dirección); estado de posición.
- **Protocolo TCP** (texto plano, una línea por ciclo):
  - Raspberry → EV3: `"vel_traccion_pct,pos_direccion_deg\n"`
  - EV3 → Raspberry: `"pos_traccion_counts,vel_traccion_pct,pos_direccion_deg\n"`
- **Conversión de unidades:** de rad/s a % de potencia del EV3 (Large ≈ 17.8 rad/s máx., Medium ≈ 26.2 rad/s máx.) y de counts a radianes (360 counts/rev). Tiene un filtro de ruido que anula velocidades leídas menores a 0.03 rad/s.

La IP, el puerto y el tipo de motor se configuran en `mobile_base.ros2_control.xacro`. El mismo Xacro también admite los modos `mock` y `gazebo` para pruebas sin el robot.

### 4. Controlador de rumbo con IMU (`heading_control`)

Nodo `heading_pid_node` que mantiene el vehículo **completamente derecho**:

- Lee el yaw del cuaternión publicado por la BNO085. Si la IMU no publica orientación, integra `angular_velocity.z`.
- Calcula el error angular `e = wrap(yaw_objetivo − yaw)` y aplica un **PID** con:
  - término derivativo tomado directamente del giroscopio (`-ω_z`), con menos ruido que derivar el error
  - saturación de la salida (`max_angular`) y **anti-windup**
  - límite de la integral (`integral_limit`).
- Publica un `TwistStamped` (velocidad lineal y velocidad angular corregida) hacia `bicycle_steering_controller/reference`.
- **Seguridad:** si no llegan datos de la IMU durante `imu_timeout`, publica velocidad cero y detiene el vehículo.
- Al arrancar toma como objetivo el rumbo inicial (`hold_initial_heading`).

| Parámetro | Valor por defecto |
|---|---|
| `kp`, `ki`, `kd` | 1.0, 0.0, 0.1 |
| `linear_speed` | 0.1 m/s |
| `max_angular` | 1.0 rad/s |
| `control_rate` | 50 Hz |

### 5. Módulo de visión con YOLO26n

#### ¿Qué es YOLO y cómo funciona?
**YOLO (You Only Look Once)** es una familia de detectores de objetos de una sola etapa. La red procesa la imagen completa en una única pasada y predice a la vez las cajas delimitadoras, la clase de cada objeto y su nivel de confianza. Por eso es apta para tiempo real.

Se usó **YOLO26** de Ultralytics, en su versión **nano (`n`)**, la más liviana. Frente a versiones anteriores, YOLO26 tiene tres cambios relevantes para este proyecto:
- Es **end-to-end sin NMS**: genera las predicciones directamente, sin el paso de *Non-Maximum Suppression*. Eso reduce la latencia.
- **Elimina el módulo DFL**, lo que simplifica la exportación a formatos embebidos.
- Está **optimizado para inferencia en CPU**, ideal para una Raspberry Pi 5 sin GPU.

#### ¿Por qué YOLO en este proyecto?
- **Modelo liviano en tiempo real:** responde al objetivo de "entrenar un modelo de detección de objetos liviano". El vehículo debe reaccionar a una señal mientras se mueve, y la variante nano corre en la Raspberry Pi 5 <!-- TODO: FPS obtenidos -->.
- **Detección y clasificación en un solo paso:** localiza la señal y la clasifica a la vez, con una confianza que sirve de umbral de decisión.
- **Ecosistema maduro:** entrenamiento, validación y exportación (p. ej. a NCNN) con pocas líneas, más integración directa con Roboflow.

#### ¿Por qué un dataset propio si YOLO ya detecta señales?
Los modelos YOLO preentrenados en COCO ya traen las clases `traffic light` y `stop sign`. Aun así, no bastaban para la tarea:

1. **Diferencia de dominio:** las señales y el semáforo de la pista son elementos a escala, con materiales, tamaños, iluminación y fondos muy distintos a las fotos reales de COCO o de datasets externos como BFMC. Las imágenes del dataset propio se tomaron con las **señales reales del circuito** <!-- CONFIRMAR: ¿con la cámara del vehículo? -->. Esto ayuda con dos de los retos del planteamiento: los cambios de iluminación y el ruido en la imagen.
2. **Clases cerradas y específicas:** un modelo con solo las 5 clases de interés es más simple, más rápido de decidir y no se distrae con las otras 80 clases de COCO.

Esto coincide con la **primera opción** de la metodología: un proceso de recolección propia de datos para obtener una identificación más sólida. Se prefirió frente a reutilizar datasets preexistentes.

#### Dataset propio

Construido y etiquetado en **Roboflow** ([custom_object_detector_vehicle_y](https://universe.roboflow.com/jeisons-workspace-twiss/custom_object_detector_vehicle_y/dataset/1)):

| Característica | Detalle |
|---|---|
| Fotografías originales | 65 |
| Imágenes finales | 157 (tras aumentación ×3 del conjunto de entrenamiento) |
| División | 138 train · 13 valid · 6 test |
| Preprocesamiento | Auto-orientación y redimensión a 640×640 |
| Aumentación | Brillo aleatorio entre −15 % y +15 % |
| Formato | YOLO (`class x_center y_center w h`, normalizado) |
| Licencia | CC BY 4.0 |

| ID | Clase | Etiquetas | Acción del vehículo |
|---|---|---|---|
| 0 | `stop_sign` | 86 | Detenerse (permanece detenido hasta detectar el semáforo en verde) |
| 1 | `traffic_light_green` | 26 | Avanzar nuevamente (recuperar velocidad nominal) |
| 2 | `traffic_light_red` | 36 | Detenerse |
| 3 | `traffic_light_yellow` | 28 | Reducir velocidad |
| 4 | `turn_left` | 79 | Girar 90° a la izquierda |

#### Entrenamiento y resultados del modelo

| Parámetro / Métrica | Valor |
|---|---|
| Modelo base | `yoloe-26n` (YOLO26n, variante YOLOE de Ultralytics) |
| Épocas | 100 programadas; *early stopping* (paciencia 30) detuvo el entrenamiento en la época 53. Mejor época: 23 |
| Tamaño de imagen | 640 |
| Batch / optimizador | 16 / AdamW (`lr0` = 0.001) |
| Formato de despliegue | NCNN (`best_ncnn_model`) |
| Precisión | 0.982 |
| Recall | 1.000 |
| mAP@50 | 1.000 |
| mAP@50-95 | 0.881 |
| FPS en Raspberry Pi 5 | — <!-- TODO: FPS medidos (el nodo procesa como máximo 20 Hz) --> |
| Umbral de confianza usado | 0.3 en la inferencia; para disparar una acción se exige un umbral por clase entre 0.70 y 0.91 (ver sección 6) |

Las métricas corresponden a la mejor época (`best.pt`) sobre el conjunto de validación. Los archivos completos están en [`runs/yoloe26n_vehicle/`](runs/yoloe26n_vehicle/).

<div align="center">
  <img src="runs/yoloe26n_vehicle/results.png" width="90%" alt="Curvas de entrenamiento" />
  <br/>
  <img src="runs/yoloe26n_vehicle/confusion_matrix.png" width="60%" alt="Matriz de confusión" />
</div>

**Análisis.** Las pérdidas de entrenamiento y validación bajan juntas y no hay señales claras de sobreajuste. El mAP@50 llega a 1.0 desde la época ~7, es decir, el modelo localiza y clasifica bien todas las señales de validación. En la matriz de confusión no hay confusiones entre clases. Los errores son **falsos positivos contra el fondo** cuando el umbral es bajo, sobre todo en `turn_left` y en los semáforos. Por eso el nodo de visión exige confianzas altas (0.70–0.91) antes de actuar. Como el conjunto de validación es pequeño, estas métricas pueden ser optimistas frente al desempeño en la pista.

### 6. Integración visión–control: lógica de decisión

Cada detección con confianza mayor al umbral dispara una acción sobre el controlador de rumbo:

- **Giro a la izquierda:** se **cambia el setpoint** del PID a `yaw_objetivo = yaw_actual + 90°` (π/2 rad). El controlador gira el vehículo hasta quedar prácticamente a 90° exactos del rumbo que llevaba y sigue recto en la nueva dirección.
- **Pare / semáforo rojo:** la velocidad lineal pasa a 0.
- **Semáforo amarillo:** se reduce la velocidad lineal.
- **Semáforo verde:** se recupera la velocidad lineal nominal.

En todos los casos el PID sigue activo. El vehículo **mantiene el rumbo mientras cambia de velocidad**, y la visión solo modifica *a dónde* y *qué tan rápido* va.

**Mecanismo:** el nodo `yolo_camara_node` modifica en caliente los parámetros `target_yaw` y `linear_speed` del nodo `heading_pid_controller` mediante un cliente de parámetros de ROS 2 (`AsyncParameterClient`). Solo actúa cuando cambia la clase detectada y la confianza supera el umbral de esa clase:

| Clase | Confianza mínima | Parámetro modificado |
|---|---|---|
| `turn_left` | 0.88 | `target_yaw += π/2`; luego ignora detecciones durante 8 s mientras gira |
| `traffic_light_green` | 0.70 | `linear_speed = 0.1` |
| `traffic_light_red` | 0.70 | `linear_speed = 0.0` |
| `traffic_light_yellow` | 0.80 | `linear_speed = 0.01` |
| `stop_sign` | 0.91 | `linear_speed = 0.0` |

### 7. Comunicación entre nodos en ROS 2


| Nodo | Suscribe | Publica |
|---|---|---|
| `bno08x_driver` | — | `/imu`, `/magnetic_field` |
| `yolo_camara_node` | cámara USB (`/dev/video0`) | `/yolo/imagen_detecciones`; parámetros `target_yaw` y `linear_speed` de `heading_pid_controller` |
| `heading_pid_node` | `/imu`, `/target_yaw` | `/bicycle_steering_controller/reference` |
| `bicycle_steering_controller` | `reference` | odometría, `/tf` |
| `joint_state_broadcaster` | — | `/joint_states` |
| `robot_state_publisher` | `/joint_states` | `/tf`, `/robot_description` |

### 8. Compilación y ejecución

<!-- TODO: confirmar distribución de ROS 2 y comandos/launch finales -->

```bash
# Compilar
cd ~/ros2_ws
colcon build --symlink-install
source install/setup.bash

# 1. Controladores del vehículo (requiere el servidor TCP corriendo en el EV3)
ros2 launch mi_ackermann_bringup carlikebot.launch.xml

# 2. IMU
ros2 launch bno08x_driver bno085_i2c.launch.py

# 3. Controlador de rumbo
ros2 run heading_control heading_pid_node

# 4. Visión
ros2 run yolo_camara detectar
```



## 🎥 Video de la implementación

<div align="center">
  <a href="https://youtu.be/-FyhX-X3u0w" target="_blank">
    <img src="https://img.youtube.com/vi/-FyhX-X3u0w/maxresdefault.jpg" alt="NachoTesla - Recorrido autónomo en el circuito" width="75%" />
  </a>
  <br>
  <sub><b>▶️ Haz clic en la imagen para ver la demostración en YouTube</b></sub>
</div>







## 🧾 Autores

- **Jeison Nicolás Díaz Arciniegas**
  [![GitHub JeisonD0819](https://img.shields.io/badge/GitHub-%40JeisonD0819-181717?style=for-the-badge&logo=github)](https://github.com/JeisonD0819)

- **Johan Camilo Patiño Mogollón**
  [![GitHub CamiPati](https://img.shields.io/badge/GitHub-%40CamiPati-181717?style=for-the-badge&logo=github)](https://github.com/CamiPati)

- **Santiago Ávila Corredor**
  [![GitHub Santiago-Avila](https://img.shields.io/badge/GitHub-%40Santiago--Avila-181717?style=for-the-badge&logo=github)](https://github.com/Santiago-Avila)

**Profesor:** Flavio Augusto Prieto Ortiz
*Visión de Máquina — Facultad de Ingeniería, Universidad Nacional de Colombia, sede Bogotá, 2026*

---

## 🙏 Créditos

- Driver de la IMU: [bno08x_ros2_driver](https://github.com/bnbhat/bno08x_ros2_driver) de Balachandra Bhat.
- Modelos YOLO26: [Ultralytics](https://docs.ultralytics.com/models/yolo26/) (licencia AGPL-3.0).
- Dataset etiquetado con [Roboflow](https://roboflow.com).

---

## 📜 Licencia

Este proyecto está bajo la licencia Apache 2.0 indicada en `LICENSE`. Los modelos de Ultralytics se rigen por su propia licencia (AGPL-3.0) y el dataset por CC BY 4.0.

---

_Last updated: 2026-12-09_
