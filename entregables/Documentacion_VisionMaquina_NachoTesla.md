# NachoTesla: documentación de Visión de Máquina

**Detección de señales de tránsito con YOLO26n: dataset, entrenamiento, evaluación y despliegue en una Raspberry Pi 5**

*Visión de Máquina, Facultad de Ingeniería, Universidad Nacional de Colombia, sede Bogotá, 2026*

**Integrantes:** Jeison Nicolás Díaz Arciniegas · Santiago Ávila Corredor · Johan Camilo Patiño Mogollón
**Profesor:** Flavio Augusto Prieto Ortiz

---

> **Sobre este documento.** Explica el **sistema de visión de máquina** del vehículo autónomo NachoTesla: cómo se construyó el dataset, cómo se entrenó y evaluó el detector YOLO, cómo se desplegó en la Raspberry Pi 5 y cómo las detecciones se convierten en acciones del vehículo. La parte robótica (ROS 2, cinemática, PID, interfaz con el LEGO EV3) está en el documento complementario **"NachoTesla: documentación Linux + ROS 2"**.
>
> Los comentarios que empiezan por `[DOC]` se agregaron solo en este documento. Los archivos originales del repositorio **no se modificaron**.

## Índice

1. [El problema de visión](#1-el-problema-de-vision)
2. [Dataset propio](#2-dataset-propio)
3. [Modelo: YOLO26n](#3-modelo-yolo26n)
4. [Entrenamiento](#4-entrenamiento)
5. [Resultados y evaluación](#5-resultados-y-evaluacion)
6. [Despliegue en la Raspberry Pi 5 (NCNN)](#6-despliegue-en-la-raspberry-pi-5-ncnn)
7. [Nodo de visión: código comentado](#7-nodo-de-vision-codigo-comentado)
8. [De la detección a la acción](#8-de-la-deteccion-a-la-accion)
9. [Ejecución y pruebas](#9-ejecucion-y-pruebas)
10. [Limitaciones y trabajo futuro](#10-limitaciones-y-trabajo-futuro)

---

## 1. El problema de visión

El vehículo tiene que recorrer una pista **sin intervención humana**, y debe reconocer con su cámara las señales de tránsito del circuito para reaccionar a tiempo. La pregunta del proyecto es:

> ***¿Puede un vehículo interactuar con una pista de manera autónoma utilizando visión de máquina?***

La tarea de visión es una **detección de objetos**: en cada cuadro de la cámara hay que **localizar** (caja delimitadora) y **clasificar** las señales presentes, con una **confianza** que sirva de criterio de decisión.

| ID | Clase | Señal física | Acción del vehículo |
|---|---|---|---|
| 0 | `stop_sign` | Señal de PARE octogonal | Detenerse |
| 1 | `traffic_light_green` | Semáforo en verde | Avanzar (velocidad nominal) |
| 2 | `traffic_light_red` | Semáforo en rojo | Detenerse |
| 3 | `traffic_light_yellow` | Semáforo en amarillo | Reducir la velocidad |
| 4 | `turn_left` | Señal preventiva de curva a la izquierda | Girar 90° a la izquierda |

**Retos de visión:**

- **Iluminación variable** en el lugar de pruebas: reflejos, sombras, luz artificial y natural.
- **Ruido e imágenes de baja calidad**, por usar una cámara web económica en un vehículo en movimiento.
- **Tiempo real en hardware embebido:** la inferencia corre en la CPU de una Raspberry Pi 5, sin GPU.
- **Objetos pequeños y similares:** los tres estados del semáforo se distinguen solo por qué luz está encendida.

**Sensor de imagen:** cámara web **Logitech CH270**, HD 720p, campo visual de 55°, monocular RGB (3 canales), conectada por USB-A. En el vehículo se captura a **320×240 px en MJPG**, para bajar la latencia.

**Flujo del sistema de visión:**

```text
Cámara CH270 ──► captura 320×240 (MJPG) ──► YOLO26n (NCNN, CPU) ──► cajas + clase + confianza
                                                                              │
                         ┌────────────────────────────────────────────────────┘
                         ▼
             ¿clase nueva y confianza ≥ umbral de la clase?
                         │ sí
                         ▼
          orden al controlador: rumbo objetivo (giro) o velocidad (semáforo / pare)
```

---

## 2. Dataset propio

### 2.1 ¿Por qué un dataset propio?

Los modelos YOLO preentrenados en **COCO** ya traen las clases `traffic light` y `stop sign`, y existen datasets como **BFMC** (Bosch Future Mobility Challenge). Aun así, se decidió crear un dataset propio:

1. **Diferencia de dominio (*domain gap*):** las señales y el semáforo de la pista son **elementos a escala**, con materiales, tamaños, iluminación y fondos muy distintos a las fotos reales de calle de COCO. Un modelo entrenado en otro dominio pierde precisión en el nuestro.
2. **Clases que COCO no tiene:** COCO detecta "semáforo", pero **no distingue el color encendido**, y no tiene la señal de **giro a la izquierda**.
3. **Clases cerradas:** un modelo con solo las 5 clases de interés es más simple y no se distrae con las otras 80 clases de COCO.

### 2.2 Recolección y etiquetado

- Se tomaron **65 fotografías originales** de las **señales físicas del circuito** (PARE, curva a la izquierda y el semáforo en sus tres estados), con distintos fondos, distancias, ángulos y combinaciones de señales.
- El etiquetado (cajas delimitadoras) se hizo en **Roboflow**: [custom_object_detector_vehicle_y](https://universe.roboflow.com/jeisons-workspace-twiss/custom_object_detector_vehicle_y/dataset/1) (licencia CC BY 4.0).
- **Preprocesamiento:** auto-orientación (se elimina la orientación EXIF) y redimensión a **640×640** (*stretch*).
- **Aumentación en Roboflow:** **brillo aleatorio entre −15 % y +15 %**, tres versiones por imagen de entrenamiento. Su objetivo es el reto de **iluminación variable**.

| Característica | Valor |
|---|---|
| Fotografías originales | 65 |
| Imágenes finales | 157 |
| División | 138 train · 13 valid · 6 test |
| Formato | YOLO (`.txt` por imagen) |

### 2.3 Formato de las etiquetas

Cada imagen tiene un `.txt` con una línea por objeto:

```text
<class_id> <x_centro> <y_centro> <ancho> <alto>     # [DOC] valores normalizados a [0, 1] respecto al tamaño de la imagen
```

Ejemplo: `0 0.52 0.48 0.21 0.30` → una señal de PARE centrada, que ocupa el 21 % del ancho y el 30 % del alto de la imagen.

### 2.4 `custom_object_detector_vehicle_y-1/data.yaml`

```yaml
# [DOC] Rutas relativas a las imágenes de cada partición
train: ../train/images
val: ../valid/images
test: ../test/images

# [DOC] 5 clases; el índice de la lista es el ID que aparece en las etiquetas
nc: 5
names: ['stop_sign', 'traffic_light_green', 'traffic_light_red', 'traffic_light_yellow', 'turn_left']

roboflow:
  workspace: jeisons-workspace-twiss
  project: custom_object_detector_vehicle_y
  version: 1
  license: CC BY 4.0
  url: https://universe.roboflow.com/jeisons-workspace-twiss/custom_object_detector_vehicle_y/dataset/1
```

### 2.5 Distribución de clases

| Clase | Etiquetas (dataset completo) | Instancias en el entrenamiento |
|---|---|---|
| `stop_sign` | 86 | 75 |
| `traffic_light_green` | 26 | 18 |
| `traffic_light_red` | 36 | 33 |
| `traffic_light_yellow` | 28 | 24 |
| `turn_left` | 79 | 66 |

El dataset está **desbalanceado**: hay unas 3 veces más señales de PARE y de giro que estados de semáforo, porque cada foto del semáforo muestra un solo estado. Este desbalance explica en parte por qué el **semáforo amarillo** es la clase con más falsos positivos y peor F1 con umbrales bajos (sección 5).

![Distribución de etiquetas](../runs/yoloe26n_vehicle/labels.jpg)

*Arriba a la izquierda: instancias por clase en el entrenamiento. Abajo: posición (x, y) y tamaño (ancho, alto) normalizados de las cajas. Las señales ocupan entre el 8 % y el 30 % del ancho de la imagen.*

---

## 3. Modelo: YOLO26n

### 3.1 ¿Qué es YOLO?

**YOLO (You Only Look Once)** es una familia de detectores de objetos de **una sola etapa**. La red procesa la imagen completa en una sola pasada y predice a la vez:

- las **cajas delimitadoras** (posición y tamaño),
- la **clase** de cada objeto,
- la **confianza** de cada predicción.

Los detectores de dos etapas (como Faster R-CNN) primero proponen regiones y luego las clasifican. YOLO hace todo junto, y por eso es apto para **tiempo real**.

### 3.2 ¿Por qué YOLO26 nano?

Se usó **YOLO26** de Ultralytics en su versión **nano (`n`)**, la más liviana de la familia. En concreto, el entrenamiento partió de la configuración **`yoloe-26n`**, la variante YOLOE construida sobre la arquitectura YOLO26n.

- **Liviano:** cumple el objetivo de "entrenar un modelo de detección de objetos liviano" y corre en la CPU de una Raspberry Pi 5.
- **Detección y clasificación en un paso,** con una confianza que sirve de umbral de decisión para el vehículo.
- **Exportación sencilla a formatos embebidos** como **NCNN** (sección 6).
- **Ecosistema maduro:** entrenamiento, validación y exportación con pocas líneas, más integración directa con Roboflow.

---

## 4. Entrenamiento

### 4.1 Configuración

El entrenamiento se hizo con **Ultralytics** en un PC con **GPU (CUDA)**. Ultralytics guarda todos los hiperparámetros en `runs/yoloe26n_vehicle/args.yaml`:

| Hiperparámetro | Valor | Comentario |
|---|---|---|
| Modelo | `yoloe-26n.yaml` | Arquitectura YOLO26 nano |
| Épocas | 100 | Máximo |
| `patience` | 30 | *Early stopping*: paró en la época **53**; la mejor fue la **23** |
| `imgsz` | 640 | Tamaño de entrada de la red |
| `batch` | 16 | |
| Optimizador | AdamW | `lr0 = 0.001`, `weight_decay = 0.025`, `momentum = 0.9` |
| *Warmup* | 3 épocas | |
| Pérdidas | `box = 7.5`, `cls = 0.5`, `dfl = 1.5` | Pesos de cada término de la función de pérdida |
| Semilla | 0, `deterministic = True` | Reproducibilidad |

### 4.2 Aumentación en línea (durante el entrenamiento)

Además del brillo de Roboflow, Ultralytics aplica aumentaciones aleatorias en cada época:

| Aumentación | Valor | Efecto |
|---|---|---|
| `mosaic` | 1.0 | Combina 4 imágenes en una; se apaga en las 10 últimas épocas (`close_mosaic = 10`) |
| `hsv_h`, `hsv_s`, `hsv_v` | 0.015, 0.7, 0.4 | Variación de tono, saturación y brillo (robustez a la iluminación) |
| `translate`, `scale` | 0.1, 0.5 | Traslación y cambio de escala (señales cerca o lejos) |
| `fliplr` | 0.5 | Volteo horizontal (**ver observación en la sección 10**) |
| `erasing` | 0.4 | Borrado aleatorio de regiones (robustez a oclusiones) |
| `auto_augment` | randaugment | |

![Lote de entrenamiento con aumentación](../runs/yoloe26n_vehicle/train_batch0.jpg)

*Lote de entrenamiento con aumentación mosaico. Los números son el ID de clase. En la esquina superior derecha se ve el efecto de `fliplr`: flechas de curva que apuntan a la derecha con la etiqueta `4` (`turn_left`).*

### 4.3 Script de entrenamiento y exportación (reconstruido)

El entrenamiento se hizo con Ultralytics en un PC con GPU. El script original no está en el repositorio. Este es el **equivalente reconstruido** a partir de `runs/yoloe26n_vehicle/args.yaml`, que Ultralytics guarda automáticamente con todos los hiperparámetros usados:

```python
# [DOC] Script equivalente al entrenamiento real (valores tomados de args.yaml)
from ultralytics import YOLO

# 1) Modelo base: YOLOE-26n (arquitectura YOLO26 nano)
model = YOLO("yoloe-26n.yaml")

# 2) Entrenamiento
model.train(
    data="custom_object_detector_vehicle_y-1/data_train.yaml",  # [DOC] dataset propio
    epochs=100,          # [DOC] máximo de épocas
    patience=30,         # [DOC] early stopping: para si en 30 épocas no mejora (paró en la 53)
    batch=16,
    imgsz=640,           # [DOC] tamaño de entrada de la red
    device=0,            # [DOC] GPU 0
    workers=2,
    optimizer="AdamW",
    lr0=0.001,           # [DOC] tasa de aprendizaje inicial
    weight_decay=0.025,
    seed=0, deterministic=True,
    # [DOC] Aumentaciones en línea (valores por defecto de Ultralytics):
    # mosaic=1.0, fliplr=0.5, hsv_h=0.015, hsv_s=0.7, hsv_v=0.4,
    # translate=0.1, scale=0.5, randaugment, erasing=0.4
    project="runs",
    name="yoloe26n_vehicle",
)

# 3) Exportación del mejor modelo a NCNN para la Raspberry Pi 5
best = YOLO("runs/yoloe26n_vehicle/weights/best.pt")
best.export(format="ncnn", imgsz=640)   # [DOC] → runs/yoloe26n_vehicle/weights/best_ncnn_model/
```

---

## 5. Resultados y evaluación

### 5.1 Métricas (validación, mejor época = 23)

| Métrica | Valor | Significado |
|---|---|---|
| **Precisión** | **0.982** | De las detecciones hechas, el 98.2 % son correctas |
| **Recall** | **1.000** | Se detectaron todas las señales presentes |
| **mAP@50** | **1.000** | Precisión media con IoU ≥ 0.5 |
| **mAP@50-95** | **0.881** | Precisión media con IoU de 0.5 a 0.95: mide qué tan ajustadas son las cajas |
| **F1 máximo** | **0.99** con confianza **0.841** | Mejor equilibrio entre precisión y recall |

### 5.2 Curvas de entrenamiento

![Curvas de entrenamiento](../runs/yoloe26n_vehicle/results.png)

- Las **pérdidas** de caja (`box_loss`) y de clasificación (`cls_loss`) bajan tanto en entrenamiento como en validación, **sin señales claras de sobreajuste**: la pérdida de validación no vuelve a subir.
- El **mAP@50 llega a 1.0 desde la época ~7**. Detectar y clasificar las señales es "fácil" para el modelo en este dominio.
- El **mAP@50-95** sigue subiendo hasta la época ~23 (0.881), cuando las cajas se ajustan mejor. Después oscila y el *early stopping* detiene el entrenamiento en la época 53.

### 5.3 Matriz de confusión

![Matriz de confusión](../runs/yoloe26n_vehicle/confusion_matrix.png)

- **No hay confusiones entre clases:** fuera de la diagonal (clase contra clase) todas las celdas están vacías. El modelo nunca confundió un semáforo rojo con uno verde, ni una señal de PARE con una de giro.
- Los errores están en la columna **background**: son **falsos positivos** (el modelo "ve" una señal donde no la hay) cuando la confianza es baja. Se concentran en `turn_left` (42), `traffic_light_yellow` (21) y `traffic_light_red` (17).
- **Conclusión práctica:** el modelo es muy bueno distinguiendo las clases, pero con umbrales bajos genera detecciones espurias. Por eso el vehículo **solo actúa con confianzas altas** (0.70 a 0.91, sección 8).

### 5.4 Curva F1-confianza

![Curva F1](../runs/yoloe26n_vehicle/BoxF1_curve.png)

- El F1 global es máximo (**0.99**) con una confianza de **0.841**. Los umbrales de acción del vehículo (0.70 a 0.91) están alrededor de ese punto.
- `traffic_light_yellow` (línea roja) es la clase **más débil a confianzas bajas**: su F1 es menor que 0.6 por debajo de 0.33. Por eso tiene un umbral de acción más alto (0.80) que los demás estados del semáforo (0.70).
- Por encima de ~0.93 de confianza el F1 cae, porque el modelo empieza a perder detecciones reales.

### 5.5 Curva precisión-recall

![Curva PR](../runs/yoloe26n_vehicle/BoxPR_curve.png)

El AP@50 es 1.0 en todas las clases.

### 5.6 Resultados cualitativos

![Predicciones sobre validación](../runs/yoloe26n_vehicle/val_batch0_pred.jpg)

- El modelo detecta las 5 clases con confianzas cercanas a **0.9**, incluso con **varias señales en la misma escena** y con fondos distintos (caja, pared metálica, mesa).
- El **semáforo amarillo** aparece a veces con confianza baja (0.3 a 0.4) en algunos ángulos, lo mismo que muestra la curva F1.

---

## 6. Despliegue en la Raspberry Pi 5 (NCNN)

### 6.1 Del modelo entrenado al vehículo

```text
best.pt (PyTorch, GPU) ──export──► best_ncnn_model/ (model.ncnn.param + model.ncnn.bin)
                                          │
                                          ▼
                        paquete ROS 2 yolo_camara/models/ ──► Raspberry Pi 5 (CPU ARM)
```

**¿Por qué NCNN?** NCNN es un motor de inferencia de redes neuronales **optimizado para CPU ARM** (instrucciones NEON). En la Raspberry Pi 5, que no tiene GPU, corre más rápido que PyTorch y no necesita PyTorch para inferir. El modelo exportado ocupa unos **9.7 MB**.

### 6.2 Decisiones para reducir la latencia

| Decisión | Motivo |
|---|---|
| Captura a **320×240** | Menos píxeles para leer y preprocesar |
| Formato **MJPG** | La cámara comprime en hardware y por USB llegan más cuadros |
| `BUFFERSIZE = 1` y `grab()` + `retrieve()` | Siempre se procesa el cuadro **más reciente**, no uno viejo en cola |
| Timer de **50 ms** | Como máximo 20 inferencias por segundo |
| `conf = 0.3` en la inferencia | Muestra detecciones para depurar; la decisión usa umbrales más altos |

### 6.3 Instalación de los modelos: `setup.py`

```python
import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'yolo_camara'

# [DOC] Recorre models/* y arma la lista de archivos de cada modelo NCNN
# (model.ncnn.param, model.ncnn.bin, metadata.yaml) para instalarlos en share/.
model_files = []
for model_dir in glob('models/*'):
    if os.path.isdir(model_dir):
        files = [f for f in glob(os.path.join(model_dir, '*')) if os.path.isfile(f)]
        if files:
            model_files.append((os.path.join('share', package_name, model_dir), files))

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ] + model_files,
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='vm-jsc',
    maintainer_email='vm-jsc@todo.todo',
    description='Nodo de deteccion y segmentacion con YOLO y NCNN para ROS 2',
    license='TODO: License declaration',
    tests_require=['pytest'],
    # [DOC] Crea el comando `ros2 run yolo_camara detectar`
    entry_points={
        'console_scripts': [
            'detectar = yolo_camara.nodo_yolo:main',
        ],
    },
)
```

### 6.4 Modelos incluidos en `models/`

| Carpeta | Contenido | Uso |
|---|---|---|
| `best_ncnn_model/` | Modelo entrenado con el dataset propio (5 clases), exportado a NCNN | **Modelo que usa el vehículo** |
| `yolo26n_ncnn_model/` | YOLO26n preentrenado en COCO (80 clases) | Pruebas iniciales y comparación |
| `yoloe-26n-seg_640_ncnn_model*/` | YOLOE-26n de segmentación | Pruebas exploratorias |

Cada carpeta NCNN tiene `model.ncnn.param` (arquitectura de la red), `model.ncnn.bin` (pesos) y `metadata.yaml` (nombres de las clases, tamaño de entrada, etc.).

---

## 7. Nodo de visión: código comentado

Archivo `src/yolo_camara/yolo_camara/nodo_yolo.py`. Es el programa que corre en el vehículo: **captura → inferencia → visualización → decisión**.

```python
import os
import time
import cv2                                    # [DOC] OpenCV: captura y dibujo
import rclpy
from rclpy.node import Node
from rclpy.parameter_client import AsyncParameterClient   # [DOC] modifica parámetros de OTRO nodo
from rcl_interfaces.msg import Parameter, ParameterValue, ParameterType
from sensor_msgs.msg import Image
from cv_bridge import CvBridge                # [DOC] convierte imágenes OpenCV ↔ sensor_msgs/Image
from ament_index_python.packages import get_package_share_directory
from ultralytics import YOLO                  # [DOC] carga y ejecuta el modelo


class YoloCamaraNode(Node):
    def __init__(self):
        super().__init__('yolo_camara_node')
        self.bridge = CvBridge()

        # 1. Cargar modelo NCNN
        # [DOC] NCNN es un motor de inferencia de Tencent optimizado para CPU ARM:
        # corre en la Raspberry Pi 5 sin GPU. setup.py instala el modelo
        # en share/yolo_camara/models/best_ncnn_model/.
        pkg_share = get_package_share_directory('yolo_camara')
        model_path = os.path.join(pkg_share, 'models', 'best_ncnn_model')
        self.get_logger().info(f'Cargando modelo NCNN desde: {model_path}')
        self.model = YOLO(model_path, task='detect')

        # 2. Cliente de parámetros y lectura inicial con 5 reintentos
        # [DOC] El nodo de visión no publica velocidades: modifica los parámetros
        # target_yaw y linear_speed del nodo heading_pid_controller.
        self.otro_nodo_nombre = 'heading_pid_controller'
        self.nombre_parametro = 'target_yaw'
        self.nombre_parametro2 = 'linear_speed'
        self.param_client = AsyncParameterClient(self, self.otro_nodo_nombre)

        # Guarda el rumbo objetivo actual del robot
        # [DOC] Necesita el rumbo inicial para sumarle 90° en cada giro.
        self.yaw_actual_objetivo = self.leer_valor_inicial(
            self.nombre_parametro, default=1.0, max_intentos=5
        )
        self.get_logger().info(f'Valor inicial final de {self.nombre_parametro}: {self.yaw_actual_objetivo}')

        # [DOC] Memoria de la última clase que generó una acción. Evita enviar
        # la misma orden en cada cuadro mientras la señal siga a la vista.
        self.ultima_clase_enviada = None

        # --- BANDERA Y TIEMPO DE ESPERA PARA EL GIRO (COOLDOWN) ---
        # [DOC] Después de ordenar un giro, durante 8 s se ignoran las detecciones.
        # Así la misma señal no dispara un segundo giro mientras el carro gira.
        self.esperando_giro = False
        self.tiempo_inicio_giro = None
        self.tiempo_espera_giro = 8.0  # Segundos que esperará mientras el robot gira

        # 3. Configurar cámara a 320x240
        # [DOC] Cámara web Logitech CH270 en /dev/video0, por V4L2.
        #  - MJPG: la cámara comprime en hardware y llegan más FPS por USB.
        #  - 320×240: menos píxeles = captura y preprocesado más rápidos.
        #  - BUFFERSIZE=1: siempre se procesa el cuadro más reciente (menos latencia).
        self.cap = cv2.VideoCapture(0, cv2.CAP_V4L2)
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 320)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 240)
        self.cap.set(cv2.CAP_PROP_FPS, 30)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

        if not self.cap.isOpened():
            self.get_logger().error('No se pudo abrir la cámara (/dev/video0).')
        else:
            self.get_logger().info('Cámara activada en modo rápido (320x240).')

        # 4. Publicador de imagen con detecciones
        # [DOC] Sirve para depurar: se puede ver con rqt_image_view o RViz.
        self.pub_detecciones = self.create_publisher(Image, '/yolo/imagen_detecciones', 1)

        # 5. Temporizador
        # [DOC] 0.05 s → como máximo 20 inferencias por segundo
        self.timer = self.create_timer(0.05, self.timer_callback)

    def leer_valor_inicial(self, nombre_param, default=1.0, max_intentos=5):
        """Intenta obtener el valor inicial del otro nodo hasta max_intentos veces."""
        # [DOC] El nodo PID puede tardar en arrancar o en recibir la primera IMU
        # (target_yaw se define con el primer dato de la IMU). Por eso hay reintentos.
        for intento in range(1, max_intentos + 1):
            self.get_logger().info(
                f'Intento {intento}/{max_intentos} para leer "{nombre_param}" de {self.otro_nodo_nombre}...'
            )

            if not self.param_client.wait_for_services(timeout_sec=1.5):
                self.get_logger().warn(
                    f'El nodo {self.otro_nodo_nombre} aún no responde (intento {intento}/{max_intentos}).'
                )
                continue

            future = self.param_client.get_parameters([nombre_param])
            rclpy.spin_until_future_complete(self, future, timeout_sec=1.5)

            if future.done() and future.result() is not None:
                valores = future.result().values
                if valores and valores[0].type != ParameterType.PARAMETER_NOT_SET:
                    valor_leido = valores[0].double_value
                    self.get_logger().info(
                        f'Lectura exitosa en el intento {intento}: {nombre_param} = {valor_leido}'
                    )
                    return valor_leido
                else:
                    self.get_logger().warn(
                        f'El parámetro "{nombre_param}" aún no está listo (intento {intento}/{max_intentos}).'
                    )
                    time.sleep(0.5)

        self.get_logger().error(
            f'No se pudo leer "{nombre_param}" tras {max_intentos} intentos. Usando default: {default}'
        )
        return default

    def timer_callback(self):
        # [DOC] Ciclo principal: captura → inferencia → dibujo → decisión → publicación
        if not self.cap.isOpened():
            return

        # [DOC] grab() + retrieve(): toma el cuadro más reciente del buffer
        self.cap.grab()
        ret, frame = self.cap.retrieve()
        if not ret:
            return

        # [DOC] Por si la cámara no respetó la resolución pedida
        if frame.shape[1] != 320 or frame.shape[0] != 240:
            frame = cv2.resize(frame, (320, 240))

        # Inferencia ligera
        # [DOC] conf=0.3: umbral bajo para VER las detecciones en la imagen de
        # depuración. Para ACTUAR se usan umbrales más altos en reaccionar_a_prediccion().
        results = self.model(frame, conf=0.3, verbose=False)

        clase_detectada = 'ninguno'
        conf = 0.0

        # [DOC] Recorre las cajas detectadas y dibuja cada una. Si hay varias,
        # queda la ÚLTIMA de la lista como clase_detectada.
        for box in results[0].boxes:
            x1, y1, x2, y2 = map(int, box.xyxy[0])     # [DOC] esquinas de la caja, en píxeles
            cls_id = int(box.cls[0])                   # [DOC] índice de clase (0-4)
            conf = float(box.conf[0])                  # [DOC] confianza [0, 1]
            nombre_clase = self.model.names[cls_id]
            clase_detectada = nombre_clase

            label = f"{nombre_clase} {conf:.2f}"
            cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 255, 0), 2)
            cv2.putText(frame, label, (x1, max(15, y1 - 5)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)

        # --- VERIFICAR SI LA BANDERA DE COOLDOWN ESTÁ ACTIVA ---
        # [DOC] Mientras dura el giro solo se publica la imagen, sin tomar decisiones.
        if self.esperando_giro:
            tiempo_transcurrido = (self.get_clock().now() - self.tiempo_inicio_giro).nanoseconds / 1e9
            if tiempo_transcurrido < self.tiempo_espera_giro:
                self.publicar_imagen(frame)
                return
            else:
                self.esperando_giro = False
                self.ultima_clase_enviada = None
                self.get_logger().info('Tiempo de giro completado. Reactivando reacciones.')

        # Evaluar si es un objeto nuevo o si estamos esperando a que supere el umbral
        # [DOC] Solo se evalúa si la clase cambió. Si la acción no se ejecuta
        # (confianza baja), ultima_clase_enviada no cambia y se reintenta en el
        # siguiente cuadro.
        if clase_detectada != self.ultima_clase_enviada:
            accion_ejecutada = self.reaccionar_a_prediccion(clase_detectada, conf)
            if accion_ejecutada:
                self.ultima_clase_enviada = clase_detectada

        self.publicar_imagen(frame)

    def publicar_imagen(self, frame):
        # [DOC] Convierte el cuadro anotado (BGR de OpenCV) a sensor_msgs/Image
        out_msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        out_msg.header.stamp = self.get_clock().now().to_msg()
        out_msg.header.frame_id = 'camera_frame'
        self.pub_detecciones.publish(out_msg)

    def reaccionar_a_prediccion(self, clase, conf):
        """Calcula el nuevo target_yaw manteniendo el rumbo actual y hace SET."""
        # [DOC] TABLA DE DECISIÓN (clase → umbral → acción):
        #   turn_left             ≥ 0.88 → target_yaw += π/2 (giro de 90° a la izquierda)
        #   traffic_light_green   ≥ 0.70 → linear_speed = 0.1 m/s (avanzar)
        #   traffic_light_red     ≥ 0.70 → linear_speed = 0.0 (detenerse)
        #   traffic_light_yellow  ≥ 0.80 → linear_speed = 0.01 (casi detenido)
        #   stop_sign             ≥ 0.91 → linear_speed = 0.0 (detenerse)
        # Los umbrales son más altos en las clases con más falsos positivos
        # (ver la matriz de confusión del entrenamiento).
        # Devuelve True si se ejecutó una acción.
        self.get_logger().info(f'Evaluando -> Clase: "{clase}" | Confianza: {conf:.2f}')

        if not self.param_client.services_are_ready():
            self.get_logger().warn(f'El nodo {self.otro_nodo_nombre} no está activo.')
            return False

        if clase == 'turn_left' and conf >= 0.88:
            # Activamos la bandera para ignorar detecciones mientras gira
            self.esperando_giro = True
            self.tiempo_inicio_giro = self.get_clock().now()

            # Sumamos 90 grados (1.5708 rad) y actualizamos el rumbo actual
            # [DOC] El PID normaliza el ángulo con wrap(). El PID sigue activo,
            # así que el carro gira hasta quedar a +90° del rumbo anterior y
            # luego sigue derecho en la nueva dirección.
            self.yaw_actual_objetivo = self.yaw_actual_objetivo + 1.5708
            self.setear_parametro_remoto(self.nombre_parametro, self.yaw_actual_objetivo)
            self.get_logger().info(f'LO LEIIIIIIIIIIIIIII - Esperando {self.tiempo_espera_giro}s a que llegue al target')
            return True

        elif clase == 'traffic_light_green' and conf >= 0.7:
            self.setear_parametro_remoto(self.nombre_parametro2, 0.1)
            return True

        elif clase == 'traffic_light_red' and conf >= 0.7:
            # La velocidad linear es 0.0
            self.setear_parametro_remoto(self.nombre_parametro2, 0.0)
            return True

        elif clase == 'traffic_light_yellow' and conf >= 0.8:
            # La velocidad linear va disminuyendo
            self.setear_parametro_remoto(self.nombre_parametro2, 0.01)
            return True

        elif clase == 'stop_sign' and conf >= 0.91:
            # Mantiene el rumbo que tiene actualmente sin devolverse
            # [DOC] Queda detenido hasta que un semáforo en verde vuelva a poner velocidad.
            self.setear_parametro_remoto(self.nombre_parametro2, 0.0)
            return True

        return False

    def setear_parametro_remoto(self, nombre_param, valor):
        # [DOC] Arma el mensaje Parameter con el tipo correcto según el valor
        # de Python. Los valores que se usan son float → PARAMETER_DOUBLE.
        param_msg = Parameter()
        param_msg.name = nombre_param

        if isinstance(valor, bool):
            param_msg.value = ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=valor)
        elif isinstance(valor, int):
            param_msg.value = ParameterValue(type=ParameterType.PARAMETER_INTEGER, integer_value=valor)
        elif isinstance(valor, float):
            param_msg.value = ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=valor)
        else:
            param_msg.value = ParameterValue(type=ParameterType.PARAMETER_STRING, string_value=str(valor))

        # [DOC] Llamada asíncrona: no bloquea el ciclo de visión. La confirmación
        # llega después en _confirmar_set().
        future = self.param_client.set_parameters([param_msg])
        future.add_done_callback(
            lambda f: self._confirmar_set(f, nombre_param, valor)
        )

    def _confirmar_set(self, future, nombre_param, valor):
        # [DOC] Muestra en el log si heading_pid_controller aceptó el cambio
        try:
            res = future.result()
            if res.results[0].successful:
                self.get_logger().info(f'[SET OK] {nombre_param} -> {valor}')
            else:
                self.get_logger().warn(f'[SET RECHAZADO] {nombre_param}: {res.results[0].reason}')
        except Exception as e:
            self.get_logger().error(f'Error enviando parámetro {nombre_param}: {e}')

    def destroy_node(self):
        # [DOC] Libera la cámara al cerrar el nodo
        if hasattr(self, 'cap') and self.cap.isOpened():
            self.cap.release()
        super().destroy_node()


def main(args=None):
    # [DOC] Punto de entrada. setup.py lo registra como el ejecutable `detectar`
    rclpy.init(args=args)
    node = YoloCamaraNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
```

---

## 8. De la detección a la acción

### 8.1 Tabla de decisión

| Detección | Confianza mínima | Orden | Comportamiento del vehículo |
|---|---|---|---|
| `turn_left` | **0.88** | `target_yaw += π/2` | Gira 90° a la izquierda y sigue recto. Ignora detecciones durante 8 s |
| `stop_sign` | **0.91** | `linear_speed = 0.0` | Se detiene y mantiene el rumbo |
| `traffic_light_red` | **0.70** | `linear_speed = 0.0` | Se detiene |
| `traffic_light_yellow` | **0.80** | `linear_speed = 0.01` | Reduce la velocidad casi a cero |
| `traffic_light_green` | **0.70** | `linear_speed = 0.1` | Recupera la velocidad nominal (0.1 m/s) |

### 8.2 Criterios de diseño

- **Umbrales por clase, según la evaluación:** las clases con más falsos positivos o con consecuencias más fuertes (giro y PARE) exigen más confianza. Los umbrales están cerca del punto de F1 máximo (0.841).
- **Sin repeticiones:** solo se actúa cuando **cambia la clase detectada**, así no se reenvía la misma orden en cada cuadro.
- **Cooldown de giro (8 s):** mientras el vehículo gira, la misma señal de curva sigue a la vista. Ignorar las detecciones durante 8 s evita un segundo giro no deseado.
- **Separación percepción / control:** la visión decide **qué hacer**. Un controlador PID con la IMU (descrito en el documento de ROS 2) decide **cómo hacerlo** y mantiene el vehículo derecho. La visión solo cambia dos parámetros: el rumbo objetivo y la velocidad.

---

## 9. Ejecución y pruebas

```bash
# [DOC] En el vehículo (Raspberry Pi 5), después de lanzar el sistema de control
ros2 run yolo_camara detectar

# [DOC] Ver la imagen con las detecciones en tiempo real
ros2 run rqt_image_view rqt_image_view /yolo/imagen_detecciones
```

Para **probar el modelo sin el vehículo** (por ejemplo, en un PC con la cámara web), se puede usar la CLI de Ultralytics:

```bash
# [DOC] Inferencia en vivo con la cámara 0 y el modelo exportado a NCNN
yolo predict model=runs/yoloe26n_vehicle/weights/best_ncnn_model source=0 conf=0.3 show=True

# [DOC] Re-evaluar las métricas sobre la partición de validación
yolo val model=runs/yoloe26n_vehicle/weights/best.pt data=custom_object_detector_vehicle_y-1/data.yaml
```

**Video de la implementación:** [youtu.be/-FyhX-X3u0w](https://youtu.be/-FyhX-X3u0w)

---

## 10. Limitaciones y trabajo futuro

Son observaciones que salieron al revisar el código y los resultados. **No se cambió nada en el repositorio.**

1. **Volteo horizontal (`fliplr = 0.5`):** durante el entrenamiento, el volteo horizontal convierte la señal de curva a la **izquierda** en una flecha a la **derecha** con la misma etiqueta `turn_left` (se ve en `train_batch0.jpg`). El modelo puede aprender que ambas direcciones son "giro a la izquierda". **Mejora:** entrenar con `fliplr = 0.0` y, si hace falta, agregar la clase `turn_right`.
2. **Validación pequeña:** las métricas perfectas (mAP@50 = 1.0, recall = 1.0) vienen de un conjunto de validación pequeño. Pueden ser **optimistas** frente a condiciones nuevas de luz, fondo o distancia. **Mejora:** ampliar el dataset y evaluar sobre la partición de prueba y con video real de la pista.
3. **Configuración de datos del entrenamiento:** el entrenamiento usó `data_train.yaml`, que no está en el repositorio (solo está `data.yaml` de Roboflow). Por eso las cifras de instancias del entrenamiento (sección 2.5) no coinciden exactamente con las del dataset publicado.
4. **Falsos positivos contra el fondo:** se controlan con umbrales altos. **Mejora:** agregar al dataset **imágenes negativas**, es decir, de la pista sin señales.
5. **Varias detecciones en un cuadro:** el nodo usa la **última** caja de la lista, no la de mayor confianza ni la más cercana. **Mejora:** priorizar la caja más grande (la señal más cercana) y exigir que la detección se mantenga N cuadros seguidos (filtro temporal).
6. **Desbalance de clases:** hay unas 3 veces menos ejemplos de cada estado del semáforo que de PARE o de giro. **Mejora:** más fotos del semáforo o pesos por clase.
7. **FPS no medidos:** no se registró la tasa real de inferencia en la Raspberry Pi 5. El nodo procesa como máximo 20 cuadros/s. **Mejora:** medir FPS y la latencia completa, de la imagen a la acción.
