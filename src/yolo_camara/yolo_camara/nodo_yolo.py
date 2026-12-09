import os
import time
import cv2
import rclpy
from rclpy.node import Node
from rclpy.parameter_client import AsyncParameterClient
from rcl_interfaces.msg import Parameter, ParameterValue, ParameterType
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from ament_index_python.packages import get_package_share_directory
from ultralytics import YOLO


class YoloCamaraNode(Node):
    def __init__(self):
        super().__init__('yolo_camara_node')
        self.bridge = CvBridge()

        # 1. Cargar modelo NCNN
        pkg_share = get_package_share_directory('yolo_camara')
        model_path = os.path.join(pkg_share, 'models', 'best_ncnn_model')
        self.get_logger().info(f'Cargando modelo NCNN desde: {model_path}')
        self.model = YOLO(model_path, task='detect')

        # 2. Cliente de parámetros y lectura inicial con 5 reintentos
        self.otro_nodo_nombre = 'heading_pid_controller'
        self.nombre_parametro = 'target_yaw'
        self.nombre_parametro2 = 'linear_speed'
        self.param_client = AsyncParameterClient(self, self.otro_nodo_nombre)

        # Guarda el rumbo objetivo actual del robot
        self.yaw_actual_objetivo = self.leer_valor_inicial(
            self.nombre_parametro, default=1.0, max_intentos=5
        )
        self.get_logger().info(f'Valor inicial final de {self.nombre_parametro}: {self.yaw_actual_objetivo}')

        self.ultima_clase_enviada = None

        # --- BANDERA Y TIEMPO DE ESPERA PARA EL GIRO (COOLDOWN) ---
        self.esperando_giro = False
        self.tiempo_inicio_giro = None
        self.tiempo_espera_giro = 8.0  # Segundos que esperará mientras el robot gira

        # 3. Configurar cámara a 320x240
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
        self.pub_detecciones = self.create_publisher(Image, '/yolo/imagen_detecciones', 1)

        # 5. Temporizador
        self.timer = self.create_timer(0.05, self.timer_callback)

    def leer_valor_inicial(self, nombre_param, default=1.0, max_intentos=5):
        """Intenta obtener el valor inicial del otro nodo hasta max_intentos veces."""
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
        if not self.cap.isOpened():
            return

        self.cap.grab()
        ret, frame = self.cap.retrieve()
        if not ret:
            return

        if frame.shape[1] != 320 or frame.shape[0] != 240:
            frame = cv2.resize(frame, (320, 240))

        # Inferencia ligera
        results = self.model(frame, conf=0.3, verbose=False)

        clase_detectada = 'ninguno'
        conf = 0.0

        for box in results[0].boxes:
            x1, y1, x2, y2 = map(int, box.xyxy[0])
            cls_id = int(box.cls[0])
            conf = float(box.conf[0])
            nombre_clase = self.model.names[cls_id]
            clase_detectada = nombre_clase

            label = f"{nombre_clase} {conf:.2f}"
            cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 255, 0), 2)
            cv2.putText(frame, label, (x1, max(15, y1 - 5)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)

        # --- VERIFICAR SI LA BANDERA DE COOLDOWN ESTÁ ACTIVA ---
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
        if clase_detectada != self.ultima_clase_enviada:
            accion_ejecutada = self.reaccionar_a_prediccion(clase_detectada, conf)
            if accion_ejecutada:
                self.ultima_clase_enviada = clase_detectada

        self.publicar_imagen(frame)

    def publicar_imagen(self, frame):
        out_msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        out_msg.header.stamp = self.get_clock().now().to_msg()
        out_msg.header.frame_id = 'camera_frame'
        self.pub_detecciones.publish(out_msg)

    def reaccionar_a_prediccion(self, clase, conf):
        """Calcula el nuevo target_yaw manteniendo el rumbo actual y hace SET."""
        self.get_logger().info(f'Evaluando -> Clase: "{clase}" | Confianza: {conf:.2f}')

        if not self.param_client.services_are_ready():
            self.get_logger().warn(f'El nodo {self.otro_nodo_nombre} no está activo.')
            return False

        if clase == 'turn_left' and conf >= 0.88:
            # Activamos la bandera para ignorar detecciones mientras gira
            self.esperando_giro = True
            self.tiempo_inicio_giro = self.get_clock().now()

            # Sumamos 90 grados (1.5708 rad) y actualizamos el rumbo actual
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
            self.setear_parametro_remoto(self.nombre_parametro2, 0.0)
            return True

        return False

    def setear_parametro_remoto(self, nombre_param, valor):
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

        future = self.param_client.set_parameters([param_msg])
        future.add_done_callback(
            lambda f: self._confirmar_set(f, nombre_param, valor)
        )

    def _confirmar_set(self, future, nombre_param, valor):
        try:
            res = future.result()
            if res.results[0].successful:
                self.get_logger().info(f'[SET OK] {nombre_param} -> {valor}')
            else:
                self.get_logger().warn(f'[SET RECHAZADO] {nombre_param}: {res.results[0].reason}')
        except Exception as e:
            self.get_logger().error(f'Error enviando parámetro {nombre_param}: {e}')

    def destroy_node(self):
        if hasattr(self, 'cap') and self.cap.isOpened():
            self.cap.release()
        super().destroy_node()


def main(args=None):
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
