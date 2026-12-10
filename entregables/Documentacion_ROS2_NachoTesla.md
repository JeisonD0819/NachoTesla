# NachoTesla: documentación Linux + ROS 2

**Sistema robótico: hardware, cinemática, control de rumbo y ejecución en ROS 2**

*Visión de Máquina, Facultad de Ingeniería, Universidad Nacional de Colombia, sede Bogotá, 2026*

**Integrantes:** Jeison Nicolás Díaz Arciniegas · Santiago Ávila Corredor · Johan Camilo Patiño Mogollón
**Profesor:** Flavio Augusto Prieto Ortiz

---

> **Sobre este documento.** Recoge todo el código de la parte **robótica** del proyecto: la Raspberry Pi 5 con Linux y ROS 2, la interfaz con el LEGO EV3, el modelo del vehículo, los controladores y el PID de rumbo con la IMU. La parte de **visión de máquina** (dataset, entrenamiento de YOLO, evaluación y nodo de detección) está en el documento complementario **"NachoTesla: documentación de Visión de Máquina"**.
>
> Los comentarios que empiezan por `[DOC]` se agregaron solo en este documento para explicar el código. Los archivos originales del repositorio **no se modificaron**.

## Índice

1. [Visión general del sistema](#1-vision-general-del-sistema)
2. [Paquete `mi_ackermann_hardware`: interfaz con el LEGO EV3](#2-paquete-mi_ackermann_hardware-interfaz-con-el-lego-ev3)
3. [Paquete `mi_ackermann_description`: modelo del robot](#3-paquete-mi_ackermann_description-modelo-del-robot)
4. [Paquete `mi_ackermann_bringup`: arranque y controladores](#4-paquete-mi_ackermann_bringup-arranque-y-controladores)
5. [Paquete `bno08x_driver`: IMU BNO085](#5-paquete-bno08x_driver-imu-bno085)
6. [Paquete `heading_control`: PID de rumbo](#6-paquete-heading_control-pid-de-rumbo)
7. [Conexión con el módulo de visión](#7-conexion-con-el-modulo-de-vision)
8. [Compilación y ejecución](#8-compilacion-y-ejecucion)
9. [Observaciones técnicas](#9-observaciones-tecnicas)

---


## 1. Visión general del sistema

El vehículo es un carro a escala con dirección tipo **Ackermann**. Lo construimos con motores LEGO EV3 y lo controla una **Raspberry Pi 5** con **ROS 2**. El software está dividido en paquetes de ROS 2 que se comunican por *topics* y parámetros:

```text
 ┌────────────────────┐   imagen    ┌────────────────────────┐
 │ Cámara Logitech    │ ──────────▶ │ yolo_camara_node       │
 │ CH270 (USB)        │             │ (YOLO26n NCNN)         │
 └────────────────────┘             └───────────┬────────────┘
                                                │ set_parameters:
                                                │ target_yaw, linear_speed
 ┌────────────────────┐   /imu      ┌───────────▼────────────┐
 │ bno08x_driver      │ ──────────▶ │ heading_pid_controller │
 │ (IMU BNO085, I2C)  │             │ (PID de rumbo, 50 Hz)  │
 └────────────────────┘             └───────────┬────────────┘
                                                │ TwistStamped (v, ω)
                                                ▼
                                    ┌────────────────────────┐
                                    │ bicycle_steering_      │
                                    │ controller (ros2_control, 20 Hz)
                                    └───────────┬────────────┘
                                                │ vel. tracción / ángulo dirección
                                    ┌───────────▼────────────┐
                                    │ AckermannHardware      │
                                    │ (plugin propio)        │
                                    └───────────┬────────────┘
                                                │ TCP "vel%,dir°\n"
                                    ┌───────────▼────────────┐
                                    │ LEGO EV3 (ev3dev)      │
                                    │ Motor Large + Medium   │
                                    └────────────────────────┘
```

**Estructura del workspace:**

```text
NachoTesla/
├─ src/
│  ├─ mi_ackermannvm_hardware/     → paquete mi_ackermann_hardware (C++)
│  ├─ mi_ackermannvm_description/  → paquete mi_ackermann_description (URDF/Xacro)
│  ├─ mi_ackermannvm_bringup/      → paquete mi_ackermann_bringup (launch + YAML)
│  ├─ bno08x_ros2_driver/          → paquete bno08x_driver (de terceros)
│  ├─ heading_control/             → paquete heading_control (C++)
│  ├─ yolo_camara/                 → paquete yolo_camara (Python)
│  └─ control_car/                 → paquete vacío (plantilla)
├─ custom_object_detector_vehicle_y-1/  → dataset (Roboflow, formato YOLO)
└─ runs/yoloe26n_vehicle/               → resultados y pesos del entrenamiento
```

> El nombre de la carpeta y el del paquete no siempre coinciden. ROS 2 usa el nombre que está en `package.xml`, por ejemplo `mi_ackermann_hardware` para la carpeta `mi_ackermannvm_hardware/`.

---

## 2. Paquete `mi_ackermann_hardware`: interfaz con el LEGO EV3

Este paquete es un **plugin de `ros2_control`**, de tipo `hardware_interface::SystemInterface`. Traduce los comandos del controlador (velocidad de la rueda trasera en rad/s y ángulo de dirección en rad) a mensajes TCP para el LEGO EV3, y convierte las lecturas de los encoders del EV3 en estados de ROS 2.

### 2.1 `include/mi_ackermann_hardware/ev3_driver.hpp`: driver TCP

Clase autocontenida, sin dependencias de ROS. Abre el socket, convierte unidades y hace un intercambio por ciclo de control: envía un comando y recibe el estado.

```cpp
#ifndef EV3_DRIVER_HPP
#define EV3_DRIVER_HPP

// ─────────────────────────────────────────────────────────────────────────────
// Constantes de conversión
// ─────────────────────────────────────────────────────────────────────────────

// Ambos motores (Large y Medium) tienen 360 counts por revolución
// [DOC] Los encoders del EV3 tienen resolución de 1 grado: 1 count = 1°.
#define COUNTS_PER_REV        360.0

// 1 revolución = 2π radianes  →  1 count = 2π/360 radianes
#define COUNTS_TO_RAD         (2.0 * M_PI / COUNTS_PER_REV)

// Velocidad máxima del motor Large EV3 en rad/s  (~170 RPM)
// [DOC] 170 RPM · 2π / 60 ≈ 17.8 rad/s. Equivale al 100 % de potencia.
#define LARGE_MOTOR_MAX_RAD_S  17.80

// Velocidad máxima del motor Medium EV3 en rad/s  (~250 RPM)
#define MEDIUM_MOTOR_MAX_RAD_S 26.18

// El EV3 recibe velocidades como porcentaje [-100, 100]
// Para convertir rad/s a porcentaje dividimos por la velocidad máxima
// y multiplicamos por 100
// [DOC] Conversión lineal: % = (ω / ω_max) · 100.
#define RAD_S_TO_PCT_LARGE(v)  ((v) / LARGE_MOTOR_MAX_RAD_S  * 100.0)
#define RAD_S_TO_PCT_MEDIUM(v) ((v) / MEDIUM_MOTOR_MAX_RAD_S * 100.0)

// ─────────────────────────────────────────────────────────────────────────────
// Tipo de motor — necesario para usar la constante correcta
// ─────────────────────────────────────────────────────────────────────────────
// [DOC] Se elige desde el URDF con el parámetro <param name="traction_type">.
enum class EV3MotorType {
    LARGE,   // motor de tracción — ruedas traseras
    MEDIUM   // motor de dirección — servo delantero
};

// ─────────────────────────────────────────────────────────────────────────────
// Protocolo TCP (texto plano, una línea por ciclo)
//
//   RPi5 → EV3:  "vel_traccion_pct,pos_direccion_deg\n"
//                 ejemplo: "45.2,15.0\n"
//
//   EV3 → RPi5:  "pos_traccion_counts,vel_traccion_pct,pos_direccion_deg\n"
//                 ejemplo: "1523,44.8,14.9\n"
// ─────────────────────────────────────────────────────────────────────────────
// [DOC] Es un protocolo petición-respuesta síncrono: por cada línea que envía
// la Raspberry, el servidor TCP del EV3 responde con una línea de estado.

#include <iostream>
#include <string>
#include <sstream>
#include <cmath>
#include <stdexcept>

// Socket POSIX (Linux — Raspberry Pi 5)
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <unistd.h>
#include <cstring>
#include <errno.h>

class EV3Driver {
public:

    // ─────────────────────────────────────────────────────────────────────────
    // Constructor
    // Recibe IP del EV3 y puerto del servidor TCP que corre en ev3dev
    // ─────────────────────────────────────────────────────────────────────────
    // [DOC] Solo guarda la configuración. La conexión se abre en init().
    EV3Driver(const std::string & ip, int port, EV3MotorType traction_type = EV3MotorType::LARGE)
    : ip_(ip), port_(port), sock_fd_(-1), traction_type_(traction_type)
    {
        // inicializa los valores internos en cero
        traction_position_rad_ = 0.0;
        traction_velocity_rad_s_ = 0.0;
        steering_position_rad_ = 0.0;
    }

    // ─────────────────────────────────────────────────────────────────────────
    // init() — abre la conexión TCP con el EV3
    // Equivalente a openPort() + setBaudRate() en el XL330Driver
    // Retorna 0 si todo fue bien, -1 si falló
    // ─────────────────────────────────────────────────────────────────────────
    int init()
    {
        std::cout << "[EV3Driver] Conectando con EV3 en " << ip_ << ":" << port_ << std::endl;

        // [DOC] 1) Crea un socket TCP/IPv4.
        sock_fd_ = socket(AF_INET, SOCK_STREAM, 0);
        if (sock_fd_ < 0) {
            std::cerr << "[EV3Driver] Error al crear socket: " << strerror(errno) << std::endl;
            return -1;
        }

        // [DOC] 2) Arma la dirección del servidor (IP + puerto en orden de red).
        struct sockaddr_in server_addr;
        memset(&server_addr, 0, sizeof(server_addr));
        server_addr.sin_family      = AF_INET;
        server_addr.sin_port        = htons(port_);

        if (inet_pton(AF_INET, ip_.c_str(), &server_addr.sin_addr) <= 0) {
            std::cerr << "[EV3Driver] IP inválida: " << ip_ << std::endl;
            return -1;
        }

        // [DOC] 3) Conecta. El servidor del EV3 tiene que estar escuchando antes.
        if (connect(sock_fd_, (struct sockaddr*)&server_addr, sizeof(server_addr)) < 0) {
            std::cerr << "[EV3Driver] No se pudo conectar al EV3: " << strerror(errno) << std::endl;
            sock_fd_ = -1;
            return -1;
        }

        std::cout << "[EV3Driver] Conexión establecida con el EV3." << std::endl;
        return 0;
    }

    // ─────────────────────────────────────────────────────────────────────────
    // close() — cierra la conexión TCP
    // Equivalente a deactivate() en el XL330Driver
    // ─────────────────────────────────────────────────────────────────────────
    void close()
    {
        if (sock_fd_ >= 0) {
            ::close(sock_fd_);          // [DOC] ::close es el close() de POSIX, no este método.
            sock_fd_ = -1;
            std::cout << "[EV3Driver] Conexión cerrada." << std::endl;
        }
    }

    // ─────────────────────────────────────────────────────────────────────────
    // setTractionVelocity() — envía velocidad de tracción al EV3
    // Equivalente a setTargetVelocityRadianPerSec() en el XL330Driver
    //
    // Parámetro: velocidad en rad/s (positivo = adelante, negativo = atrás)
    // ─────────────────────────────────────────────────────────────────────────
    // [DOC] Solo guarda el comando. Se envía en sendAndReceive().
    void setTractionVelocity(double velocity_rad_s)
    {
        traction_cmd_rad_s_ = velocity_rad_s;
    }

    // ─────────────────────────────────────────────────────────────────────────
    // setSteeringPosition() — envía ángulo de dirección al EV3
    // Equivalente a setTargetPositionRadian() en el XL330Driver
    //
    // Parámetro: ángulo en radianes (0 = recto, positivo = izquierda)
    // ─────────────────────────────────────────────────────────────────────────
    void setSteeringPosition(double position_rad)
    {
        steering_cmd_rad_ = position_rad;
    }

    // ─────────────────────────────────────────────────────────────────────────
    // sendAndReceive() — envía comandos y recibe estados en un solo ciclo
    // Este método va dentro de write() y read() del Hardware Component
    //
    // Retorna true si la comunicación fue exitosa
    // ─────────────────────────────────────────────────────────────────────────
    bool sendAndReceive()
    {
        if (sock_fd_ < 0) {
            std::cerr << "[EV3Driver] Sin conexión." << std::endl;
            return false;
        }

        // ── 1. Convierte comandos a las unidades que entiende el EV3 ──────────

        // tracción: rad/s → porcentaje [-100, 100]
        // [DOC] El signo se invierte (-traction_cmd_rad_s_) porque el motor
        // Large va montado al revés: "adelante" en ROS es negativo en el motor.
        double vel_pct = (traction_type_ == EV3MotorType::LARGE)
                         ? RAD_S_TO_PCT_LARGE(-traction_cmd_rad_s_)
                         : RAD_S_TO_PCT_MEDIUM(traction_cmd_rad_s_);

        // dirección: rad → grados
        double dir_deg = steering_cmd_rad_ * (180.0 / M_PI);

        // ── 2. Arma y envía el mensaje ────────────────────────────────────────
        // formato: "vel_pct,dir_deg\n"
        std::string msg = std::to_string(vel_pct) + "," + std::to_string(dir_deg) + "\n";

        ssize_t sent = send(sock_fd_, msg.c_str(), msg.size(), 0);
        if (sent < 0) {
            std::cerr << "[EV3Driver] Error al enviar: " << strerror(errno) << std::endl;
            return false;
        }

        // ── 3. Recibe la respuesta del EV3 ────────────────────────────────────
        // formato: "pos_counts,vel_pct,dir_deg\n"
        // [DOC] recv() es bloqueante: el ciclo de control espera la respuesta.
        char buffer[256];
        memset(buffer, 0, sizeof(buffer));
        ssize_t received = recv(sock_fd_, buffer, sizeof(buffer) - 1, 0);
        if (received <= 0) {
            std::cerr << "[EV3Driver] Error al recibir: " << strerror(errno) << std::endl;
            return false;
        }

        // ── 4. Parsea la respuesta y convierte a radianes ─────────────────────
        std::string response(buffer);
        if (!parseResponse(response)) {
            return false;
        }

        return true;
    }

    // ─────────────────────────────────────────────────────────────────────────
    // Getters — equivalentes a getPositionRadian() y getVelocityRadianPerSec()
    // Estos van dentro de read() del Hardware Component
    // ─────────────────────────────────────────────────────────────────────────

    double getTractionPositionRad()  const { return traction_position_rad_;  }
    double getTractionVelocityRadS() const { return traction_velocity_rad_s_; }
    double getSteeringPositionRad()  const { return steering_position_rad_;  }

    // ─────────────────────────────────────────────────────────────────────────
    // isConnected() — útil para verificar estado antes de operar
    // ─────────────────────────────────────────────────────────────────────────
    bool isConnected() const { return sock_fd_ >= 0; }

private:

    // ─────────────────────────────────────────────────────────────────────────
    // parseResponse() — convierte el string del EV3 a valores en radianes
    // formato entrada: "pos_counts,vel_pct,dir_deg\n"
    // ─────────────────────────────────────────────────────────────────────────
    bool parseResponse(const std::string & response)
    {
        try {
            std::stringstream ss(response);
            std::string token;

            // posición de tracción: counts → radianes
            std::getline(ss, token, ',');
            double pos_counts = std::stod(token);
            traction_position_rad_ = pos_counts * COUNTS_TO_RAD;

            // velocidad de tracción: porcentaje → rad/s
            // [DOC] Conversión inversa: ω = (% / 100) · ω_max
            std::getline(ss, token, ',');
            double vel_pct = std::stod(token);
            traction_velocity_rad_s_ = (traction_type_ == EV3MotorType::LARGE)
                                       ? vel_pct / 100.0 * LARGE_MOTOR_MAX_RAD_S
                                       : vel_pct / 100.0 * MEDIUM_MOTOR_MAX_RAD_S;

            // posición de dirección: grados → radianes
            std::getline(ss, token);
            double dir_deg = std::stod(token);
            steering_position_rad_ = dir_deg * (M_PI / 180.0);

        } catch (const std::exception & e) {
            // [DOC] std::stod lanza excepción si la línea llega incompleta o corrupta.
            std::cerr << "[EV3Driver] Error al parsear respuesta: " << e.what()
                      << " | respuesta: " << response << std::endl;
            return false;
        }

        return true;
    }

    // ─────────────────────────────────────────────────────────────────────────
    // Variables privadas
    // ─────────────────────────────────────────────────────────────────────────

    // conexión
    std::string    ip_;
    int            port_;
    int            sock_fd_;        // [DOC] -1 = sin conexión
    EV3MotorType   traction_type_;

    // comandos que se van a enviar (los escribe el Hardware Component)
    double traction_cmd_rad_s_ = 0.0;
    double steering_cmd_rad_   = 0.0;

    // estados leídos del EV3 (los lee el Hardware Component)
    double traction_position_rad_   = 0.0;
    double traction_velocity_rad_s_ = 0.0;
    double steering_position_rad_   = 0.0;
};

#endif  // EV3_DRIVER_HPP
```

### 2.2 `include/mi_ackermann_hardware/ackermann_hardware_interface.hpp`

Declaración del plugin. Hereda de `SystemInterface` e implementa el ciclo de vida (*lifecycle*) y el lazo `read()`/`write()` que `controller_manager` llama en cada ciclo.

```cpp
#ifndef MI_ACKERMANN_HARDWARE__ACKERMANN_HARDWARE_INTERFACE_HPP_
#define MI_ACKERMANN_HARDWARE__ACKERMANN_HARDWARE_INTERFACE_HPP_

#include "hardware_interface/system_interface.hpp"
#include "mi_ackermann_hardware/ev3_driver.hpp"

namespace mi_ackermann_hardware {

// [DOC] SystemInterface: un solo componente de hardware que maneja varias
// articulaciones (aquí, la rueda virtual trasera y la rueda virtual delantera).
class AckermannHardware : public hardware_interface::SystemInterface
{
public:

    // ── Ciclo de vida ─────────────────────────────────────────────────────────
    // [DOC] Estados: UNCONFIGURED → (configure) → INACTIVE → (activate) → ACTIVE
    hardware_interface::CallbackReturn
        on_init(const hardware_interface::HardwareInfo & info) override;

    hardware_interface::CallbackReturn
        on_configure(const rclcpp_lifecycle::State & previous_state) override;

    hardware_interface::CallbackReturn
        on_activate(const rclcpp_lifecycle::State & previous_state) override;

    hardware_interface::CallbackReturn
        on_deactivate(const rclcpp_lifecycle::State & previous_state) override;

    hardware_interface::CallbackReturn
        on_cleanup(const rclcpp_lifecycle::State & previous_state) override;

    hardware_interface::CallbackReturn
        on_shutdown(const rclcpp_lifecycle::State & previous_state) override;

    hardware_interface::CallbackReturn
        on_error(const rclcpp_lifecycle::State & previous_state) override;

    // ── Interfaces ───────────────────────────────────────────────────────────
    // [DOC] Exportan punteros a las variables internas para que los
    // controladores lean estados y escriban comandos sin copias.
    std::vector<hardware_interface::StateInterface>
        export_state_interfaces() override;

    std::vector<hardware_interface::CommandInterface>
        export_command_interfaces() override;

    // ── Loop de control ──────────────────────────────────────────────────────
    hardware_interface::return_type
        read(const rclcpp::Time & time, const rclcpp::Duration & period) override;

    hardware_interface::return_type
        write(const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:

    // ── Driver TCP al EV3 ────────────────────────────────────────────────────
    std::unique_ptr<EV3Driver> driver_;

    // ── Parámetros leídos del URDF ───────────────────────────────────────────
    std::string  ip_;
    int          port_;
    EV3MotorType traction_type_;

    // ── State interfaces — lo que el controller LEE ──────────────────────────
    double traccion_pos_state_  = 0.0;   // virtual_rear_wheel_joint/position
    double traccion_vel_state_  = 0.0;   // virtual_rear_wheel_joint/velocity
    double steering_pos_state_  = 0.0;   // virtual_front_wheel_joint/position
    double steering_vel_state_  = 0.0;   // virtual_front_wheel_joint/velocity

    // ── Command interfaces — lo que el controller ESCRIBE ────────────────────
    double traccion_vel_cmd_    = 0.0;   // virtual_rear_wheel_joint/velocity
    double steering_pos_cmd_    = 0.0;   // virtual_front_wheel_joint/position

}; // class AckermannHardware

} // namespace mi_ackermann_hardware

#endif  // MI_ACKERMANN_HARDWARE__ACKERMANN_HARDWARE_INTERFACE_HPP_
```

### 2.3 `src/ackermann_hardware_interface.cpp`: implementación

```cpp
#include "mi_ackermann_hardware/ackermann_hardware_interface.hpp"
#include "rclcpp/rclcpp.hpp"

namespace mi_ackermann_hardware {

// ─────────────────────────────────────────────────────────────────────────────
// on_init()
// Lee los parámetros del URDF. Todavía no abre conexión con el EV3.
// ─────────────────────────────────────────────────────────────────────────────
hardware_interface::CallbackReturn AckermannHardware::on_init
    (const hardware_interface::HardwareInfo & info)
{
    // [DOC] Primero se llama a la implementación base, que valida el bloque
    // <ros2_control> del URDF y llena info_.
    if (hardware_interface::SystemInterface::on_init(info) !=
        hardware_interface::CallbackReturn::SUCCESS)
    {
        return hardware_interface::CallbackReturn::ERROR;
    }

    info_ = info;

    // [DOC] Parámetros definidos en mobile_base.ros2_control.xacro:
    //   <param name="ip">192.168.0.138</param>
    //   <param name="port">1301</param>
    //   <param name="traction_type">large</param>
    ip_   = info_.hardware_parameters["ip"];
    port_ = std::stoi(info_.hardware_parameters["port"]);

    std::string motor_type = info_.hardware_parameters["traction_type"];
    traction_type_ = (motor_type == "large") ? EV3MotorType::LARGE : EV3MotorType::MEDIUM;

    return hardware_interface::CallbackReturn::SUCCESS;
}

// ─────────────────────────────────────────────────────────────────────────────
// on_configure()
// UNCONFIGURED → INACTIVE
// Abre la conexión TCP con el EV3.
// ─────────────────────────────────────────────────────────────────────────────
hardware_interface::CallbackReturn AckermannHardware::on_configure
    (const rclcpp_lifecycle::State & previous_state)
{
    (void)previous_state;   // [DOC] evita la advertencia de parámetro sin usar

    driver_ = std::make_unique<EV3Driver>(ip_, port_, traction_type_);

    // [DOC] Si el EV3 no responde, el plugin no se configura y ros2_control
    // reporta el error (el controlador no arranca).
    if (driver_->init() != 0) {
        RCLCPP_ERROR(rclcpp::get_logger("AckermannHardware"),
            "No se pudo conectar al EV3 en %s:%d", ip_.c_str(), port_);
        return hardware_interface::CallbackReturn::ERROR;
    }

    RCLCPP_INFO(rclcpp::get_logger("AckermannHardware"),
        "Conexion TCP establecida con el EV3.");

    return hardware_interface::CallbackReturn::SUCCESS;
}

// ─────────────────────────────────────────────────────────────────────────────
// on_activate()
// INACTIVE → ACTIVE
// Inicializa variables directamente — no usar set_state() aquí.
// ─────────────────────────────────────────────────────────────────────────────
hardware_interface::CallbackReturn AckermannHardware::on_activate
    (const rclcpp_lifecycle::State & previous_state)
{
    (void)previous_state;

    // [DOC] Arranca con todos los estados y comandos en cero (vehículo quieto).
    traccion_pos_state_  = 0.0;
    traccion_vel_state_  = 0.0;
    steering_pos_state_  = 0.0;
    steering_vel_state_  = 0.0;
    traccion_vel_cmd_    = 0.0;
    steering_pos_cmd_    = 0.0;

    RCLCPP_INFO(rclcpp::get_logger("AckermannHardware"),
        "Hardware activado — robot listo para recibir comandos.");

    return hardware_interface::CallbackReturn::SUCCESS;
}

// ─────────────────────────────────────────────────────────────────────────────
// on_deactivate()
// ACTIVE → INACTIVE
// Detiene el robot.
// ─────────────────────────────────────────────────────────────────────────────
hardware_interface::CallbackReturn AckermannHardware::on_deactivate
    (const rclcpp_lifecycle::State & previous_state)
{
    (void)previous_state;

    // [DOC] Medida de seguridad: velocidad 0 y dirección recta.
    driver_->setTractionVelocity(0.0);
    driver_->setSteeringPosition(0.0);
    driver_->sendAndReceive();

    RCLCPP_INFO(rclcpp::get_logger("AckermannHardware"),
        "Hardware desactivado — robot detenido.");

    return hardware_interface::CallbackReturn::SUCCESS;
}

// ─────────────────────────────────────────────────────────────────────────────
// on_cleanup()
// INACTIVE → UNCONFIGURED
// Cierra la conexión TCP.
// ─────────────────────────────────────────────────────────────────────────────
hardware_interface::CallbackReturn AckermannHardware::on_cleanup
    (const rclcpp_lifecycle::State & previous_state)
{
    (void)previous_state;

    if (driver_) {
        driver_->close();
        driver_.reset();    // [DOC] libera el objeto EV3Driver
    }

    RCLCPP_INFO(rclcpp::get_logger("AckermannHardware"),
        "Conexion cerrada.");

    return hardware_interface::CallbackReturn::SUCCESS;
}

// ─────────────────────────────────────────────────────────────────────────────
// on_shutdown()
// ─────────────────────────────────────────────────────────────────────────────
// [DOC] Al apagar (Ctrl+C), detiene los motores antes de cerrar el socket.
hardware_interface::CallbackReturn AckermannHardware::on_shutdown
    (const rclcpp_lifecycle::State & previous_state)
{
    (void)previous_state;

    if (driver_ && driver_->isConnected()) {
        driver_->setTractionVelocity(0.0);
        driver_->setSteeringPosition(0.0);
        driver_->sendAndReceive();
        driver_->close();
    }

    return hardware_interface::CallbackReturn::SUCCESS;
}

// ─────────────────────────────────────────────────────────────────────────────
// on_error()
// ─────────────────────────────────────────────────────────────────────────────
hardware_interface::CallbackReturn AckermannHardware::on_error
    (const rclcpp_lifecycle::State & previous_state)
{
    (void)previous_state;

    RCLCPP_ERROR(rclcpp::get_logger("AckermannHardware"),
        "Error en el hardware — cerrando conexion con el EV3.");

    if (driver_) {
        driver_->close();
        driver_.reset();
    }

    return hardware_interface::CallbackReturn::SUCCESS;
}

// ─────────────────────────────────────────────────────────────────────────────
// export_state_interfaces()
// Los punteros a las variables permiten que el RM las lea directamente.
// Los nombres tienen que coincidir EXACTAMENTE con los del URDF.
// ─────────────────────────────────────────────────────────────────────────────
// [DOC] RM = Resource Manager de ros2_control. Se exportan 4 estados:
// posición y velocidad de la rueda trasera (tracción) y de la delantera (dirección).
std::vector<hardware_interface::StateInterface>
AckermannHardware::export_state_interfaces()
{
    std::vector<hardware_interface::StateInterface> interfaces;

    interfaces.emplace_back("virtual_rear_wheel_joint",
        hardware_interface::HW_IF_POSITION, &traccion_pos_state_);
    interfaces.emplace_back("virtual_rear_wheel_joint",
        hardware_interface::HW_IF_VELOCITY, &traccion_vel_state_);
    interfaces.emplace_back("virtual_front_wheel_joint",
        hardware_interface::HW_IF_POSITION, &steering_pos_state_);
    interfaces.emplace_back("virtual_front_wheel_joint",
        hardware_interface::HW_IF_VELOCITY, &steering_vel_state_);

    return interfaces;
}

// ─────────────────────────────────────────────────────────────────────────────
// export_command_interfaces()
// ─────────────────────────────────────────────────────────────────────────────
// [DOC] 2 comandos: velocidad en la rueda trasera y posición (ángulo) en la delantera.
// Es exactamente lo que necesita bicycle_steering_controller.
std::vector<hardware_interface::CommandInterface>
AckermannHardware::export_command_interfaces()
{
    std::vector<hardware_interface::CommandInterface> interfaces;

    interfaces.emplace_back("virtual_rear_wheel_joint",
        hardware_interface::HW_IF_VELOCITY, &(traccion_vel_cmd_));
    interfaces.emplace_back("virtual_front_wheel_joint",
        hardware_interface::HW_IF_POSITION, &steering_pos_cmd_);

    return interfaces;
}

// ─────────────────────────────────────────────────────────────────────────────
// read()
// Corre cada ciclo — lee encoders del EV3 y actualiza las variables.
// El RM lee las variables directamente via los punteros exportados.
// ─────────────────────────────────────────────────────────────────────────────
hardware_interface::return_type AckermannHardware::read
    (const rclcpp::Time & time, const rclcpp::Duration & period)
{
    (void)time;
    (void)period;

    // [DOC] Los valores vienen del último intercambio TCP, que se hizo en write().
    double vel = driver_->getTractionVelocityRadS();
    double posa= -driver_->getTractionPositionRad();   // [DOC] signo invertido: motor montado al revés

    // filtro de ruido — evita movimiento fantasma por lecturas pequeñas
    // [DOC] Una zona muerta de 0.03 rad/s evita que la odometría acumule
    // desplazamiento cuando el carro está quieto.
    if (std::abs(vel) < 0.03) { vel = 0.0; }

    traccion_vel_state_  = -vel;
    traccion_pos_state_ = posa ;
    steering_pos_state_  = driver_->getSteeringPositionRad();
    steering_vel_state_  = 0.0;     // [DOC] el EV3 no reporta la velocidad de la dirección

    return hardware_interface::return_type::OK;
}

// ─────────────────────────────────────────────────────────────────────────────
// write()
// Corre cada ciclo — manda comandos al EV3.
// ─────────────────────────────────────────────────────────────────────────────
hardware_interface::return_type AckermannHardware::write
    (const rclcpp::Time & time, const rclcpp::Duration & period)
{
    (void)time;
    (void)period;

    // [DOC] Mientras el controlador no ha escrito un comando, el valor es NaN.
    // En ese caso se envía 0 por seguridad.
    double vel_cmd = std::isnan(traccion_vel_cmd_) ? 0.0 : traccion_vel_cmd_;
    double pos_cmd = std::isnan(steering_pos_cmd_) ? 0.0 : steering_pos_cmd_;

    driver_->setTractionVelocity(vel_cmd);
    driver_->setSteeringPosition(pos_cmd);

    // [DOC] Un solo intercambio TCP: envía comandos y recibe encoders.
    if (!driver_->sendAndReceive()) {
        RCLCPP_ERROR(rclcpp::get_logger("AckermannHardware"),
            "Error de comunicacion con el EV3.");
        return hardware_interface::return_type::ERROR;
    }

    return hardware_interface::return_type::OK;
}

} // namespace mi_ackermann_hardware

// [DOC] Registra la clase como plugin para que ros2_control la cargue
// por su nombre: <plugin>mi_ackermann_hardware/AckermannHardware</plugin>
#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(
    mi_ackermann_hardware::AckermannHardware,
    hardware_interface::SystemInterface
)
```

### 2.4 `mi_ackermann_hardware.xml`: descripción del plugin

```xml
<!-- [DOC] pluginlib usa este archivo para encontrar la clase dentro de la
     librería compartida libmi_ackermann_hardware.so -->
<library path="mi_ackermann_hardware">
  <class
    name="mi_ackermann_hardware/AckermannHardware"
    type="mi_ackermann_hardware::AckermannHardware"
    base_class_type="hardware_interface::SystemInterface">
    <description>
      Hardware interface para vehículo Ackermann con EV3 via TCP
    </description>
  </class>
</library>
```

### 2.5 `CMakeLists.txt` y `package.xml`

```cmake
cmake_minimum_required(VERSION 3.8)
project(mi_ackermann_hardware)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# dependencias
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)

include_directories(include)

# [DOC] Se compila como librería compartida (.so) porque es un plugin
add_library(
  ${PROJECT_NAME}
  SHARED
  src/ackermann_hardware_interface.cpp
)

ament_target_dependencies(${PROJECT_NAME}
  rclcpp
  rclcpp_lifecycle
  hardware_interface
  pluginlib
)

# [DOC] Registra el XML del plugin para la interfaz base hardware_interface
pluginlib_export_plugin_description_file(hardware_interface mi_ackermann_hardware.xml)

install(
  TARGETS ${PROJECT_NAME}
  DESTINATION lib
)

install(
  DIRECTORY include
  DESTINATION include
)

ament_export_libraries(
  ${PROJECT_NAME}
)

ament_export_dependencies(
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
)

ament_package()
```

```xml
<?xml version="1.0"?>
<package format="3">
  <name>mi_ackermann_hardware</name>
  <version>0.0.0</version>
  <description>Hardware interface para vehículo Ackermann con EV3 via TCP</description>
  <maintainer email="tu@email.com">Tu Nombre</maintainer>
  <license>Apache-2.0</license>

  <buildtool_depend>ament_cmake</buildtool_depend>

  <!-- [DOC] Dependencias de compilación y ejecución -->
  <depend>rclcpp</depend>
  <depend>rclcpp_lifecycle</depend>
  <depend>hardware_interface</depend>
  <depend>pluginlib</depend>

  <test_depend>ament_lint_auto</test_depend>
  <test_depend>ament_lint_common</test_depend>

  <export>
    <build_type>ament_cmake</build_type>
  </export>
</package>
```

---

## 3. Paquete `mi_ackermann_description`: modelo del robot

Describe el vehículo en **URDF/Xacro**. Se usa con `robot_state_publisher` (TF y visualización) y también con `ros2_control`, que toma de ahí las articulaciones y el plugin de hardware.

### 3.1 `urdf/my_robot.urdf.xacro`: archivo principal

```xml
<?xml version="1.0"?>
<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="my_robot">

  <!-- [DOC] Incluye los materiales, la geometría y el bloque ros2_control -->
  <xacro:include filename="common_propperties.xacro"/>
  <xacro:include filename="mobile_base.xacro"/>
  <xacro:include filename="mobile_base.ros2_control.xacro"/>

  <!-- instancia el robot -->
  <xacro:carlikebot prefix=""/>

  <!-- instancia el bloque ros2_control -->
  <!-- [DOC] hardware_type puede ser "real" (EV3 por TCP), "mock" (simulado
       sin física) o "gazebo". Para el vehículo físico se usó "real". -->
  <xacro:carlikebot_ros2_control
    prefix=""
    hardware_type="real"/>

</robot>
```

### 3.2 `urdf/mobile_base.ros2_control.xacro`: bloque `ros2_control`

```xml
<?xml version="1.0"?>
<robot xmlns:xacro="http://www.ros.org/wiki/xacro">

  <xacro:macro name="carlikebot_ros2_control"
               params="prefix hardware_type:=real">

    <!-- [DOC] type="system": un solo componente para todas las articulaciones -->
    <ros2_control name="CarLikeSystem" type="system">

      <hardware>

        <!-- =================== MOCK =================== -->
        <!-- [DOC] Repite los comandos como estados. Sirve para probar los
             controladores sin el robot -->
        <xacro:if value="${hardware_type == 'mock'}">
          <plugin>mock_components/GenericSystem</plugin>
        </xacro:if>

        <!-- =================== GAZEBO =================== -->
        <xacro:if value="${hardware_type == 'gazebo'}">
          <plugin>gz_ros2_control/GazeboSimSystem</plugin>
        </xacro:if>

        <!-- =================== ROBOT REAL =================== -->
        <!-- [DOC] Plugin propio (sección 2) y parámetros de conexión al EV3 -->
        <xacro:if value="${hardware_type == 'real'}">
          <plugin>mi_ackermann_hardware/AckermannHardware</plugin>
          <param name="ip">192.168.0.138</param>
          <param name="port">1301</param>
          <param name="traction_type">large</param>
        </xacro:if>

      </hardware>

      <!-- Dirección -->
      <!-- [DOC] Se comanda en POSICIÓN (ángulo de dirección δ, en rad) -->
      <joint name="${prefix}virtual_front_wheel_joint">
        <command_interface name="position"/>
        <state_interface name="position"/>
        <state_interface name="velocity"/>
      </joint>

      <!-- Tracción -->
      <!-- [DOC] Se comanda en VELOCIDAD (velocidad angular de la rueda, en rad/s) -->
      <joint name="${prefix}virtual_rear_wheel_joint">
        <command_interface name="velocity"/>
        <state_interface name="velocity"/>
        <state_interface name="position"/>
      </joint>

    </ros2_control>

  </xacro:macro>

</robot>
```

### 3.3 `urdf/mobile_base.xacro`: geometría y cinemática

Define el chasis y seis ruedas: cuatro reales y dos **virtuales**. Las ruedas virtuales forman el **modelo de bicicleta** que usa el controlador. Las ruedas reales imitan (`mimic`) a las virtuales, así que el modelo se ve completo en RViz.

```xml
<?xml version="1.0"?>
<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="my_robot">

  <xacro:macro name="carlikebot" params="prefix">

  <!-- Constants for robot dimensions -->
  <!-- [DOC] Medidas del vehículo físico, en metros y kilogramos -->
  <xacro:property name="PI" value="3.1415926535897931"/>
  <xacro:property name="base_mass" value="4.0" /> <!-- arbitrary value for base mass -->
  <xacro:property name="base_width" value="0.260" />
  <xacro:property name="base_length" value="0.10" />
  <xacro:property name="base_height" value="0.17" />
  <xacro:property name="wheelbase" value="0.21" />          <!-- [DOC] L: distancia entre ejes -->
  <xacro:property name="wheel_mass" value="0.34055" /> <!-- arbitrary value for wheel mass -->
  <xacro:property name="wheel_len" value="0.03" />
  <xacro:property name="wheel_radius" value="0.02125" />    <!-- [DOC] r: radio de rueda -->
  <!-- <xacro:property name="wheeltrack" value="" -->

  <!-- Base Link -->
  <!-- [DOC] base_link: marco de referencia del robot (lo usa la odometría) -->
  <link name="${prefix}base_link" />

  <joint name="${prefix}base_footprint_joint" type="fixed">
      <parent link="${prefix}base_link"/>
      <child link="${prefix}base_footprint"/>
      <origin xyz="0 0 0" rpy="0 0 0"/>
  </joint>

  <link name="${prefix}base_footprint" />

  <!-- Chassis -->
  <!-- [DOC] Caja que representa el cuerpo del vehículo -->

  <link name="${prefix}chassis_link">
    <collision>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry>
        <box size="${base_length} ${base_width} ${base_height}"/>
      </geometry>
    </collision>

    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry>
        <box size="${base_length} ${base_width} ${base_height}"/>
      </geometry>
      <material name="orange"/>
    </visual>

    <inertial>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <mass value="${base_mass}"/>
        <inertia
          ixx="0.000270" ixy="0.0" ixz="0.0"
          iyy="0.000270" iyz="0.0"
          izz="0.000426"/>
      </inertial>
    </link>

    <!-- [DOC] El chasis queda elevado: la mitad de su altura más el radio de rueda -->
    <joint name="${prefix}chassis_joint" type="fixed">
      <parent link="${prefix}base_link"/>
      <child link="${prefix}chassis_link"/>
      <origin xyz="0 0 ${base_height/2 + wheel_radius}" rpy="0 0 0"/>
      <axis xyz="0 0 1"/>
      <dynamics damping="0.2"/>
    </joint>

    <!-- LIDAR -->
    <!-- [DOC] Eslabón reservado para un LIDAR. No se usó en la versión final. -->
<link name="${prefix}laser">
  <visual>
    <origin xyz="0 0 0" rpy="0 0 0"/>
    <geometry>
      <cylinder radius="0.03" length="0.05"/>
    </geometry>
    <material name="black"/>
  </visual>
  <inertial>
    <origin xyz="0 0 0.15" rpy="0 0 0"/>
    <mass value="0.1"/>
    <inertia ixx="1e-5" ixy="0.0" ixz="0.0" iyy="1e-5" iyz="0.0" izz="1e-5"/>
  </inertial>
</link>

<joint name="${prefix}laser_joint" type="fixed">
  <parent link="${prefix}chassis_link"/>
  <child link="${prefix}laser"/>
  <!-- AJUSTA estos 3 valores a la posición real donde está montado tu LIDAR,
       medida desde el centro/origen de chassis_link -->
  <origin xyz="0.0 0.0 0.05" rpy="0 0 1.57079632679"/>
</joint>


    <!-- rear wheels -->

    <!-- virtual rear wheel -->
    <!-- [DOC] RUEDA VIRTUAL TRASERA: la rueda de tracción del modelo de bicicleta.
         Es invisible y va en el centro del eje trasero (x = -L/2). -->

    <link name="${prefix}virtual_rear_wheel">
      <visual>
        <origin xyz="0 0 0" rpy="${PI/2} 0 ${PI/2}"/>
        <geometry>
          <cylinder length="0.01" radius="${wheel_radius}"/>
        </geometry>
        <material name="invisible"/>
      </visual>
      <inertial>
    <origin xyz="0 0 0" rpy="0 0 0"/>
    <mass value="0.001"/>
    <inertia ixx="1e-6" ixy="0.0" ixz="0.0" iyy="1e-6" iyz="0.0" izz="1e-6"/>
  </inertial>
    </link>

    <!-- [DOC] continuous: gira sin límite (es una rueda) -->
    <joint name="${prefix}virtual_rear_wheel_joint" type="continuous">
      <parent link="${prefix}chassis_link"/>
      <child link="${prefix}virtual_rear_wheel"/>
      <origin xyz="-${wheelbase/2} 0 -${base_height/2}" rpy="0 0 ${PI/2}"/>
      <axis xyz="1 0 0"/>
      <limit effort="100.0" velocity="100.0"/>
      <dynamics damping="0.2"/>
    </joint>

    <!-- rear right wheel -->
    <!-- [DOC] Rueda trasera derecha real. Copia el giro de la virtual con mimic. -->

    <link name="${prefix}rear_right_wheel">
      <collision>
        <origin xyz="0 0 0" rpy="${PI/2} 0 ${PI/2}"/>
        <geometry>
          <cylinder length="${wheel_len}" radius="${wheel_radius}"/>
        </geometry>
      </collision>

      <visual>
        <origin xyz="0 0 0" rpy="${PI/2} 0 ${PI/2}"/>
        <geometry>
          <cylinder length="${wheel_len}" radius="${wheel_radius}"/>
        </geometry>
        <material name="black"/>
      </visual>

      <inertial>
        <origin xyz="0 0 0" rpy="${PI/2} 0 ${PI/2}"/>
        <mass value="${wheel_mass}"/>
        <inertia
          ixx="0.000270" ixy="0.0" ixz="0.0"
          iyy="0.000270" iyz="0.0"
          izz="0.000426"/>
      </inertial>

    </link>

    <joint name="${prefix}rear_right_wheel_joint" type="continuous">
      <parent link="${prefix}chassis_link"/>
      <child link="${prefix}rear_right_wheel"/>
      <origin xyz="-${wheelbase/2} ${base_width/2} -${base_height/2}" rpy="0 0 ${PI/2}"/>
      <axis xyz="1 0 0"/>
      <limit effort="100.0" velocity="100.0"/>
      <dynamics damping="0.2"/>
      <mimic joint="${prefix}virtual_rear_wheel_joint" multiplier="1.0" offset="0.0"/>
    </joint>

    <!-- rear left wheel -->
    <!-- [DOC] Rueda trasera izquierda real (igual que la derecha, en y = -ancho/2) -->
    <link name="${prefix}rear_left_wheel">
        <collision>
          <origin xyz="0 0 0" rpy="${PI/2} 0 ${PI/2}"/>
          <geometry>
            <cylinder length="${wheel_len}" radius="${wheel_radius}"/>
          </geometry>
        </collision>

        <visual>
          <origin xyz="0 0 0" rpy="${PI/2} 0 ${PI/2}"/>
          <geometry>
            <cylinder length="${wheel_len}" radius="${wheel_radius}"/>
          </geometry>
          <material name="black"/>
        </visual>

        <inertial>
          <origin xyz="0 0 0" rpy="${PI/2} 0 ${PI/2}"/>
          <mass value="${wheel_mass}"/>
          <inertia
            ixx="0.000270" ixy="0.0" ixz="0.0"
            iyy="0.000270" iyz="0.0"
            izz="0.000426"/>
        </inertial>

    </link>

    <joint name="${prefix}rear_left_wheel_joint" type="continuous">
      <parent link="${prefix}chassis_link" />
      <child link="${prefix}rear_left_wheel" />
      <origin xyz="-${wheelbase/2} -${base_width/2} -${base_height/2}" rpy="0 0 ${PI/2}"/>
      <axis xyz="1 0 0"/>
      <limit effort="100.0" velocity="100.0"/>
      <dynamics damping="0.2"/>
      <mimic joint="${prefix}virtual_rear_wheel_joint" multiplier="1.0" offset="0.0"/>
    </joint>

    <!-- front wheels -->


    <!-- virtual front wheel -->
    <!-- [DOC] RUEDA VIRTUAL DELANTERA: la rueda de dirección del modelo de
         bicicleta. Va en el centro del eje delantero (x = +L/2). -->

    <link name="${prefix}virtual_front_wheel">
      <visual>
        <origin xyz="0 0 0" rpy="${PI/2} 0 ${PI/2}"/>
        <geometry>
          <cylinder length="0.01" radius="${wheel_radius}"/>
        </geometry>
        <material name="invisible"/>
      </visual>
      <inertial>
    <origin xyz="0 0 0" rpy="0 0 0"/>
    <mass value="0.001"/>
    <inertia ixx="1e-6" ixy="0.0" ixz="0.0" iyy="1e-6" iyz="0.0" izz="1e-6"/>
  </inertial>
    </link>

    <!-- [DOC] revolute alrededor de z, limitada a ±0.5 rad (≈ ±28.6°):
         es el ángulo máximo de dirección δ -->
    <joint name="${prefix}virtual_front_wheel_joint" type="revolute">
      <parent link="${prefix}chassis_link"/>
      <child link="${prefix}virtual_front_wheel"/>
      <origin xyz="${wheelbase/2} 0 -${base_height/2}" rpy="0 0 ${PI/2}"/>
      <axis xyz="0 0 1"/>
      <limit lower="-0.5" upper="0.5" effort="100.0" velocity="10.0"/>
      <dynamics damping="0.2"/>
    </joint>

    <!-- front right wheel -->
    <!-- [DOC] Rueda delantera derecha real. Copia el ángulo de la virtual con mimic. -->


    <link name="${prefix}front_right_wheel">

      <collision>
        <origin xyz="0 0 0" rpy="${PI/2} 0 ${PI/2}"/>
        <geometry>
          <cylinder length="${wheel_len}" radius="${wheel_radius}"/>
        </geometry>
      </collision>

      <visual>
        <origin xyz="0 0 0" rpy="${PI/2} 0 ${PI/2}"/>
        <geometry>
          <cylinder length="${wheel_len}" radius="${wheel_radius}"/>
        </geometry>
        <material name="black"/>
      </visual>

      <inertial>
        <origin xyz="0 0 0" rpy="${PI/2} 0 ${PI/2}"/>
        <mass value="${wheel_mass}"/>
        <inertia
          ixx="0.000270" ixy="0.0" ixz="0.0"
          iyy="0.000270" iyz="0.0"
          izz="0.000426"/>
      </inertial>
    </link>

    <joint name="${prefix}front_right_wheel_joint" type="revolute">
      <parent link="${prefix}chassis_link" />
      <child link="${prefix}front_right_wheel" />
      <origin xyz="${wheelbase/2} ${base_width/2} -${base_height/2}" rpy="0 0 ${PI/2}"/>
      <axis xyz="0 0 1"/>
      <limit lower="-0.5" upper="0.5" effort="100.0" velocity="10.0"/>
      <dynamics damping="0.2"/>
      <mimic joint="${prefix}virtual_front_wheel_joint" multiplier="1.0" offset="0.0"/>
    </joint>

    <!-- front left steering -->
    <!-- [DOC] Rueda delantera izquierda real -->


    <link name="${prefix}front_left_wheel">
      <collision>
        <origin xyz="0 0 0" rpy="${PI/2} 0 ${PI/2}"/>
        <geometry>
          <cylinder length="${wheel_len}" radius="${wheel_radius}"/>
        </geometry>
      </collision>

      <visual>
        <origin xyz="0 0 0" rpy="${PI/2} 0 ${PI/2}"/>
        <geometry>
          <cylinder length="${wheel_len}" radius="${wheel_radius}"/>
        </geometry>
        <material name="black"/>
      </visual>

      <inertial>
        <origin xyz="0 0 0" rpy="${PI/2} 0 ${PI/2}"/>
        <mass value="${wheel_mass}"/>
        <inertia
          ixx="0.000270" ixy="0.0" ixz="0.0"
          iyy="0.000270" iyz="0.0"
          izz="0.000426"/>
      </inertial>

    </link>

    <joint name="${prefix}front_left_wheel_joint" type="revolute">
      <parent link="${prefix}chassis_link" />
      <child link="${prefix}front_left_wheel" />
      <origin xyz="${wheelbase/2} -${base_width/2} -${base_height/2}" rpy="0 0 ${PI/2}"/>
      <axis xyz="0 0 1"/>
      <limit lower="-0.5" upper="0.5" effort="100.0" velocity="10.0"/>
      <dynamics damping="0.2"/>
      <mimic joint="${prefix}virtual_front_wheel_joint" multiplier="1.0" offset="0.0"/>
    </joint>

  </xacro:macro>

</robot>
```

### 3.4 `urdf/common_propperties.xacro`: materiales

```xml
<?xml version="1.0"?>
<!--
Copied from ROS1 example:
https://github.com/ros-simulation/gazebo_ros_demos/blob/kinetic-devel/rrbot_description/urdf/materials.xacro
-->
<!-- [DOC] Colores RGBA usados en el URDF. "invisible" (alfa = 0) oculta las
     ruedas virtuales en RViz. -->
<robot>
  <material name="black">     <color rgba="0.0 0.0 0.0 1.0"/> </material>
  <material name="blue">      <color rgba="0.0 0.0 0.8 1.0"/> </material>
  <material name="green">     <color rgba="0.0 0.8 0.0 1.0"/> </material>
  <material name="grey">      <color rgba="0.2 0.2 0.2 1.0"/> </material>
  <material name="orange">    <color rgba="${255/255} ${108/255} ${10/255} 1.0"/> </material>
  <material name="brown">     <color rgba="${222/255} ${207/255} ${195/255} 1.0"/> </material>
  <material name="red">       <color rgba="0.8 0.0 0.0 1.0"/> </material>
  <material name="white">     <color rgba="1.0 1.0 1.0 1.0"/> </material>
  <material name="invisible"> <color rgba="0.0 0.0 0.0 0.0"/> </material>
</robot>
```

*(En el archivo original cada material ocupa varias líneas. Aquí están compactados para leerlos mejor. El contenido es el mismo.)*

### 3.5 `launch/display.launch.xml`: visualización en RViz

```xml
<!-- [DOC] Launch de visualización: publica el URDF, abre un GUI con
     deslizadores para mover las articulaciones y abre RViz.
     Ver la observación 10.1 sobre el nombre del paquete. -->
<launch>
    <let name="urdf_path"
         value="$(find-pkg-share my_robot_description)/urdf/my_robot.urdf.xacro" />
    <let name="rviz_config_path"
         value="$(find-pkg-share my_robot_description)/rviz/urdf_config.rviz" />

    <node pkg="robot_state_publisher" exec="robot_state_publisher">
        <param name="robot_description"
               value="$(command 'xacro $(var urdf_path)')" />
    </node>

    <node pkg="joint_state_publisher_gui" exec="joint_state_publisher_gui" />

    <node pkg="rviz2" exec="rviz2" output="screen"
          args="-d $(var rviz_config_path)" />
</launch>
```

### 3.6 `world/my_world.sdf` y `world/empty.sdf`: mundos de Gazebo

Son mundos mínimos para **Gazebo Harmonic**, pensados para probar el modelo en simulación (`hardware_type="gazebo"`). `my_world.sdf` está igual en `mi_ackermannvm_description/world/` y en `mi_ackermannvm_bringup/world/`.

```xml
<?xml version="1.0" ?>
<sdf version="1.8">
  <world name="my_world">

    <!-- [DOC] Paso de física de 1 ms en tiempo real -->
    <physics name="1ms" type="ode">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>

    <!-- Plugins mínimos requeridos por Gazebo Harmonic para que el mundo
         funcione: física, comandos de usuario, y transmitir la escena -->
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>

    <!-- [DOC] Luz direccional tipo sol -->
    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.8 0.8 0.8 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <attenuation>
        <range>1000</range>
        <constant>0.9</constant>
        <linear>0.01</linear>
        <quadratic>0.001</quadratic>
      </attenuation>
      <direction>-0.5 0.1 -0.9</direction>
    </light>

    <!-- [DOC] Plano de suelo estático de 100 × 100 m -->
    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry>
            <plane>
              <normal>0 0 1</normal>
              <size>100 100</size>
            </plane>
          </geometry>
        </collision>
        <visual name="visual">
          <geometry>
            <plane>
              <normal>0 0 1</normal>
              <size>100 100</size>
            </plane>
          </geometry>
          <material>
            <ambient>0.8 0.8 0.8 1</ambient>
            <diffuse>0.8 0.8 0.8 1</diffuse>
          </material>
        </visual>
      </link>
    </model>

  </world>
</sdf>
```

### 3.7 `CMakeLists.txt`

```cmake
cmake_minimum_required(VERSION 3.8)
project(mi_ackermann_description)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

# [DOC] No hay código que compilar: solo se instalan los URDF y los launch
install(
  DIRECTORY urdf launch
  DESTINATION share/${PROJECT_NAME}/
)

ament_package()
```

---

## 4. Paquete `mi_ackermann_bringup`: arranque y controladores

### 4.1 `launch/carlikebot.launch.xml`: launch principal

```xml
<launch>
  <!-- [DOC] 1) Procesa el Xacro y guarda el URDF resultante en una variable -->
  <let name="robot_description"
       value="$(command 'xacro $(find-pkg-share mi_ackermann_description)/urdf/my_robot.urdf.xacro')"/>

  <!-- [DOC] 2) controller_manager: carga el plugin de hardware (AckermannHardware)
       y lee la configuración de los controladores desde el YAML -->
  <node pkg="controller_manager" exec="ros2_control_node" output="screen">
    <param name="robot_description" value="$(var robot_description)"/>
    <param from="$(find-pkg-share mi_ackermann_bringup)/config/carlikebot_controllers.yaml"/>
  </node>

  <!-- [DOC] 3) Publica las transformadas (TF) del robot a partir de /joint_states -->
  <node pkg="robot_state_publisher" exec="robot_state_publisher" output="screen">
    <param name="robot_description" value="$(var robot_description)"/>
  </node>

  <!-- [DOC] 4) Activa dos controladores:
         - joint_state_broadcaster: publica /joint_states
         - bicycle_steering_controller: cinemática de bicicleta + odometría.
       Se remapea su TF de odometría al /tf global. -->
  <node pkg="controller_manager" exec="spawner"
        args="joint_state_broadcaster
              bicycle_steering_controller
              --controller-ros-args
              '--ros-args -r /bicycle_steering_controller/tf_odometry:=/tf'"/>

</launch>
```

### 4.2 `config/carlikebot_controllers.yaml`: configuración de `ros2_control`

```yaml
controller_manager:
  ros__parameters:
    update_rate: 20  # Hz
    # [DOC] Frecuencia del lazo read() → update() → write(). Cada ciclo hace
    # un intercambio TCP con el EV3, así que se dejó en 20 Hz.

    joint_state_broadcaster:
      type: joint_state_broadcaster/JointStateBroadcaster

    bicycle_steering_controller:
      type: bicycle_steering_controller/BicycleSteeringController


bicycle_steering_controller:
  ros__parameters:
    # [DOC] Articulaciones virtuales del URDF (modelo de bicicleta)
    traction_joints_names: ['virtual_rear_wheel_joint']
    steering_joints_names: ['virtual_front_wheel_joint']

    # [DOC] Parámetros cinemáticos:
    #   v = ω_rueda · r          ω = v · tan(δ) / L          δ = atan(L · ω / v)
    wheelbase: 0.21                # [DOC] L [m]
    traction_wheel_radius: 0.0213  # [DOC] r [m]

    # [DOC] Si no llega una referencia (TwistStamped) en 2 s, el controlador
    # deja de mover el vehículo
    reference_timeout: 2.0

    # [DOC] open_loop: false → la odometría se calcula con los encoders reales
    open_loop: false
    position_feedback: false       # [DOC] usa la velocidad (no la posición) de la rueda
    velocity_rolling_window_size: 10

    base_frame_id: base_link
    odom_frame_id: odom
    enable_odom_tf: false

    #twist_covariance_diagonal: [0.0, 7.0, 14.0, 21.0, 28.0, 35.0]
    #pose_covariance_diagonal: [0.0, 7.0, 14.0, 21.0, 28.0, 35.0]
    # [DOC] Covarianzas [x, y, z, roll, pitch, yaw]. Valores altos (1000) en los
    # grados de libertad que un vehículo plano no puede medir.
    pose_covariance_diagonal: [0.02, 0.05, 1000.0, 1000.0, 1000.0, 0.03]
    twist_covariance_diagonal: [0.02, 0.20, 1000.0, 1000.0, 1000.0, 0.05]
```

### 4.3 `CMakeLists.txt`

```cmake
cmake_minimum_required(VERSION 3.8)
project(mi_ackermann_bringup)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

# [DOC] Instala launch, config y world en share/ para usarlos con find-pkg-share
install(
  DIRECTORY launch config world
  DESTINATION share/${PROJECT_NAME}
)
ament_package()
```

---

## 5. Paquete `bno08x_driver`: IMU BNO085

> **Código de terceros.** El driver es [bno08x_ros2_driver](https://github.com/bnbhat/bno08x_ros2_driver) de Balachandra Bhat, junto con la librería SH-2 de CEVA/Hillcrest. Por eso aquí no se transcribe el código fuente (`src/*.cpp`, `include/sh2/*`). Solo se documentan la configuración y el launch que **sí ajustamos** para el proyecto.

El nodo lee la IMU por I2C y publica `sensor_msgs/Imu` en `/imu`, con la orientación como cuaternión y la velocidad angular. `heading_control` usa esos datos.

### 5.1 `config/bno085_i2c.yaml`

```yaml
bno08x_driver:
  ros__parameters:

    frame_id: "bno085"  # The frame_id to use for the sensor data

    # Communication Interface
    # Select the communication interface to use
    # (only one interface can be enabled at a time)
    # This requires a hardware change to the board
    # (see documentation for more information)
    # [DOC] Se usa el bus I2C-1 de la Raspberry Pi 5 (pines GPIO 2/3).
    # Esta placa BNO085 responde en la dirección 0x4B.
    i2c:
      enabled: true
      bus: "/dev/i2c-1"
      address: "0x4B"

    publish:
      magnetic_field:
        enabled: true
        rate: 100   # max 100 Hz
      # [DOC] /imu a 100 Hz: el doble de la frecuencia del PID (50 Hz)
      imu:
        enabled: true
        rate: 100   # max 400 Hz
                    # (anythihng above 100Hz depends on your hardware)
```

### 5.2 `launch/bno085_i2c.launch.py`

```python
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    # [DOC] Ruta al YAML instalado en share/bno08x_driver/config/
    config = os.path.join(
        get_package_share_directory('bno08x_driver'),
        'config',
        'bno085_i2c.yaml'
    )

    # [DOC] Lanza el nodo del driver con esos parámetros
    return LaunchDescription([
        Node(
            package='bno08x_driver',
            executable='bno08x_driver',
            name='bno08x_driver',
            output='screen',
            parameters=[config]
        ),
    ])
```

---

## 6. Paquete `heading_control`: PID de rumbo

El nodo `heading_pid_controller` (ejecutable `heading_pid_node`) **mantiene el vehículo en un rumbo objetivo** usando el *yaw* de la IMU. Publica la velocidad lineal y la velocidad angular de corrección hacia `bicycle_steering_controller`. El nodo de visión no maneja el carro directamente: solo cambia dos parámetros de este nodo, `target_yaw` (hacia dónde va) y `linear_speed` (qué tan rápido va).

**Ley de control:**

```text
e(t) = wrap(ψ_ref − ψ)
u    = Kp·e + Ki·∫e dt + Kd·(−ω_z)        ω_z = velocidad angular del giroscopio
```

con `wrap(·)` que normaliza el ángulo a [−π, π], saturación `|u| ≤ max_angular` y anti-windup.

### 6.1 `include/heading_control/heading_pid_controller.hpp`

```cpp
#ifndef HEADING_CONTROL__HEADING_PID_CONTROLLER_HPP_
#define HEADING_CONTROL__HEADING_PID_CONTROLLER_HPP_

#include <chrono>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include <geometry_msgs/msg/twist_stamped.hpp>
#include "std_msgs/msg/float64.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"

namespace heading_control
{

class HeadingPidController : public rclcpp::Node
{
public:
  // [DOC] Reloj monotónico para medir dt. No le afectan los cambios de hora del sistema.
  using Clock = std::chrono::steady_clock;

  explicit HeadingPidController(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  // Callbacks
  void imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg);   // [DOC] llega cada mensaje /imu
  void controlLoop();                                              // [DOC] timer a control_rate
  rcl_interfaces::msg::SetParametersResult onParameters(           // [DOC] cambios de parámetros en caliente
    const std::vector<rclcpp::Parameter> & params);

  // Lógica
  void setTarget(double yaw);
  void resetPid();

  // Utilidades
  static double wrap(double angle);                                    // [DOC] normaliza a [-π, π]
  static double yawFromQuat(const geometry_msgs::msg::Quaternion & q); // [DOC] cuaternión → yaw
  static double secs(Clock::duration d);

  // Comunicaciones
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr target_sub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_;

  // Parámetros
  // [DOC] Valores por defecto: son los que se usaron en las pruebas,
  // porque no se pasaron otros por línea de comandos ni por YAML.
  double kp_{1.0}, ki_{0.0}, kd_{0.1};
  double linear_speed_{0.1};          // [DOC] m/s
  double max_angular_{1.0};           // [DOC] rad/s, saturación de la salida
  double integral_limit_{0.5};        // [DOC] límite del término integral
  double imu_timeout_{0.5};           // [DOC] s sin IMU antes de detener el vehículo
  bool use_gyro_for_d_{true};         // [DOC] derivada tomada del giroscopio

  // Estado
  double yaw_{0.0};
  double yaw_rate_{0.0};
  double target_yaw_{0.0};
  bool has_imu_{false};
  bool has_target_{false};
  Clock::time_point last_imu_time_;
  Clock::time_point last_control_time_;

  // PID
  double integral_{0.0};
  double prev_error_{0.0};
  bool first_iter_{true};
};

}  // namespace heading_control

#endif  // HEADING_CONTROL__HEADING_PID_CONTROLLER_HPP_
```

### 6.2 `src/heading_pid_controller.cpp`

```cpp
#include "heading_control/heading_pid_controller.hpp"

#include <algorithm>
#include <cmath>

namespace heading_control
{

HeadingPidController::HeadingPidController(const rclcpp::NodeOptions & options)
: Node("heading_pid_controller", options)   // [DOC] nombre que busca el nodo de visión
{
  // ---------- Parámetros ----------
  // [DOC] declare_parameter devuelve el valor recibido por CLI/YAML, o el
  // valor por defecto definido en el .hpp si no se pasó ninguno.
  kp_             = declare_parameter("kp", kp_);
  ki_             = declare_parameter("ki", ki_);
  kd_             = declare_parameter("kd", kd_);
  linear_speed_   = declare_parameter("linear_speed", linear_speed_);
  max_angular_    = declare_parameter("max_angular", max_angular_);
  integral_limit_ = declare_parameter("integral_limit", integral_limit_);
  imu_timeout_    = declare_parameter("imu_timeout", imu_timeout_);
  use_gyro_for_d_ = declare_parameter("use_gyro_for_d", use_gyro_for_d_);

  // [DOC] hold_initial_heading = true → el rumbo objetivo es el que tenga
  // el carro cuando llegue el primer dato de la IMU.
  const bool hold_initial = declare_parameter("hold_initial_heading", true);
  const double target     = declare_parameter("target_yaw", 0.0);
  const double rate       = declare_parameter("control_rate", 50.0);

  if (!hold_initial) {
    target_yaw_ = wrap(target);
    has_target_ = true;
  }

  // ---------- Comunicaciones ----------

  // [DOC] SensorDataQoS: best-effort. Si se pierde un mensaje de IMU no se
  // reenvía; se usa el siguiente.
  imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
    "imu",
    rclcpp::SensorDataQoS(),
    std::bind(
      &HeadingPidController::imuCallback,
      this,
      std::placeholders::_1));

  // [DOC] Otra forma de cambiar el rumbo: publicar un Float64 en /target_yaw.
  // También actualiza el parámetro para que los dos queden iguales.
  target_sub_ = create_subscription<std_msgs::msg::Float64>(
    "target_yaw",
    10,
    [this](const std_msgs::msg::Float64::SharedPtr msg) {
      setTarget(msg->data);
      set_parameter(rclcpp::Parameter("target_yaw", target_yaw_));
    });

  // [DOC] Salida del controlador: entrada (referencia) de bicycle_steering_controller
  cmd_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>(
    "bicycle_steering_controller/reference",
    10);

  last_control_time_ = Clock::now();

  // [DOC] Lazo de control periódico (50 Hz por defecto → cada 20 ms)
  timer_ = create_wall_timer(
    std::chrono::duration<double>(1.0 / rate),
    std::bind(&HeadingPidController::controlLoop, this));

  // [DOC] Callback para cambios de parámetros en caliente. Por aquí
  // llegan las órdenes del nodo de visión.
  param_cb_ = add_on_set_parameters_callback(
    std::bind(
      &HeadingPidController::onParameters,
      this,
      std::placeholders::_1));

  RCLCPP_INFO(
    get_logger(),
    "Heading PID listo (kp=%.3f ki=%.3f kd=%.3f)",
    kp_, ki_, kd_);
}


// ---------- Utilidades ----------

// [DOC] atan2(sin, cos) lleva cualquier ángulo a [-π, π]. Así el error toma
// siempre el camino más corto: de 179° a -179° hay 2°, no 358°.
double HeadingPidController::wrap(double angle)
{
  return std::atan2(std::sin(angle), std::cos(angle));
}

// [DOC] Yaw (rotación en z) a partir del cuaternión (convención ZYX):
//   ψ = atan2( 2(wz + xy), 1 − 2(y² + z²) )
double HeadingPidController::yawFromQuat(
  const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(
    2.0 * (q.w * q.z + q.x * q.y),
    1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

double HeadingPidController::secs(Clock::duration d)
{
  return std::chrono::duration<double>(d).count();
}


// ---------- Lógica ----------

// [DOC] Fija un nuevo rumbo objetivo y reinicia el PID para que la integral
// acumulada con el rumbo anterior no afecte el giro nuevo.
void HeadingPidController::setTarget(double yaw)
{
  target_yaw_ = wrap(yaw);
  has_target_ = true;

  resetPid();

  RCLCPP_INFO(
    get_logger(),
    "Nuevo rumbo objetivo: %.3f rad (%.1f deg)",
    target_yaw_,
    target_yaw_ * 180.0 / M_PI);
}

void HeadingPidController::resetPid()
{
  integral_ = 0.0;
  prev_error_ = 0.0;
  first_iter_ = true;
}


// ---------- Parámetros en caliente ----------

// [DOC] ROS 2 llama a este callback cada vez que alguien hace
// `ros2 param set` o set_parameters() desde otro nodo (el de visión, por ejemplo).
rcl_interfaces::msg::SetParametersResult
HeadingPidController::onParameters(
  const std::vector<rclcpp::Parameter> & params)
{
  rcl_interfaces::msg::SetParametersResult res;
  res.successful = true;

  for (const auto & p : params) {

    const auto & n = p.get_name();

    if (n == "kp") {
      kp_ = p.as_double();
    }
    else if (n == "ki") {
      ki_ = p.as_double();
    }
    else if (n == "kd") {
      kd_ = p.as_double();
    }
    else if (n == "linear_speed") {
      linear_speed_ = p.as_double();      // [DOC] ← semáforos y señal de pare
    }
    else if (n == "max_angular") {
      max_angular_ = p.as_double();
    }
    else if (n == "integral_limit") {
      integral_limit_ = p.as_double();
    }
    else if (n == "imu_timeout") {
      imu_timeout_ = p.as_double();
    }
    else if (n == "use_gyro_for_d") {
      use_gyro_for_d_ = p.as_bool();
    }
    else if (n == "target_yaw") {
      setTarget(p.as_double());           // [DOC] ← señal de giro a la izquierda
    }
  }

  return res;
}


// ---------- IMU ----------

void HeadingPidController::imuCallback(
  const sensor_msgs::msg::Imu::SharedPtr msg)
{
  const auto t = Clock::now();

  // [DOC] Velocidad angular en z, del giroscopio. Se usa como término derivativo.
  yaw_rate_ = msg->angular_velocity.z;

  if (msg->orientation_covariance[0] < 0.0) {

    // REP-145: covarianza[0] = -1 -> sin orientación.
    // Se integra angular_velocity.z.
    // [DOC] Plan B: si la IMU no publica orientación, el yaw se estima
    // integrando el giroscopio: ψ += ω_z · dt (acumula deriva).

    RCLCPP_WARN_ONCE(
      get_logger(),
      "La IMU no publica orientación; integrando angular_velocity.z (habrá deriva).");

    if (has_imu_) {

      const double dt = secs(t - last_imu_time_);

      if (dt > 0.0 && dt < imu_timeout_) {
        yaw_ = wrap(yaw_ + yaw_rate_ * dt);
      }

    } else {
      yaw_ = 0.0;
    }

  } else {

    // [DOC] Caso normal con la BNO085: su fusión interna de sensores entrega
    // la orientación como cuaternión
    yaw_ = yawFromQuat(msg->orientation);

  }

  last_imu_time_ = t;
  has_imu_ = true;
}


// ---------- Lazo de control ----------

void HeadingPidController::controlLoop()
{
  const auto now = Clock::now();

  const double dt = secs(now - last_control_time_);

  last_control_time_ = now;

  // ---------- Seguridad: IMU ----------
  // [DOC] Si la IMU deja de publicar más de imu_timeout (0.5 s), se publica
  // un Twist en cero (vehículo detenido) y se reinicia el PID.

  if (!has_imu_ || secs(now - last_imu_time_) > imu_timeout_) {

    RCLCPP_WARN_THROTTLE(
      get_logger(),
      *get_clock(),
      2000,
      "Sin datos de IMU, deteniendo.");

    resetPid();

    geometry_msgs::msg::TwistStamped cmd_stop;

    cmd_stop.header.stamp = get_clock()->now();

    cmd_pub_->publish(cmd_stop);

    return;
  }

  // ---------- Mantener rumbo inicial ----------
  // [DOC] La primera vez que hay IMU, el rumbo actual pasa a ser el objetivo.
  // También se publica como parámetro para que el nodo de visión lo lea.

  if (!has_target_) {

    target_yaw_ = yaw_;
    has_target_ = true;
    set_parameter(rclcpp::Parameter("target_yaw", target_yaw_));

    RCLCPP_INFO(
      get_logger(),
      "Manteniendo rumbo inicial: %.3f rad",
      target_yaw_);
  }

  if (dt <= 0.0) {
    return;
  }

  // ---------- Error angular ----------
  // [DOC] e = wrap(ψ_ref − ψ): positivo si hay que girar a la izquierda

  const double error = wrap(target_yaw_ - yaw_);

  // ---------- Integral ----------
  // [DOC] Integración rectangular con límite (clamp) contra el windup

  integral_ = std::clamp(
    integral_ + error * dt,
    -integral_limit_,
    integral_limit_);

  // ---------- Derivada ----------
  // [DOC] Si ψ_ref es constante, de/dt = −dψ/dt = −ω_z. Tomar ω_z directo del
  // giroscopio evita derivar numéricamente una señal ruidosa y el "derivative
  // kick" cuando cambia el setpoint.

  double derivative = 0.0;

  if (use_gyro_for_d_) {

    derivative = -yaw_rate_;

  }
  else if (!first_iter_) {

    derivative = wrap(error - prev_error_) / dt;

  }

  prev_error_ = error;
  first_iter_ = false;

  // ---------- PID ----------

  const double u =
    kp_ * error +
    ki_ * integral_ +
    kd_ * derivative;

  // ---------- Saturación ----------
  // [DOC] Limita la velocidad angular pedida a ±max_angular (1 rad/s)

  const double u_sat = std::clamp(
    u,
    -max_angular_,
    max_angular_);

  // ---------- Anti-windup ----------
  // [DOC] Si la salida está saturada y el error empuja en la misma dirección,
  // se deshace la integración de este ciclo (integración condicional).

  if (u != u_sat && error * u > 0.0) {
    integral_ -= error * dt;
  }

  // ---------- Publicación ----------
  // [DOC] linear.x = v (m/s) y angular.z = ω (rad/s). bicycle_steering_controller
  // convierte esto en un ángulo de dirección δ = atan(L·ω/v) y en una velocidad de rueda v/r.

  geometry_msgs::msg::TwistStamped cmd;

  cmd.header.stamp = get_clock()->now();

  cmd.twist.linear.x = linear_speed_;
  cmd.twist.angular.z = u_sat;

  cmd_pub_->publish(cmd);

  // ---------- Debug ----------

  RCLCPP_DEBUG(
    get_logger(),
    "yaw=%.3f target=%.3f err=%.3f u=%.3f",
    yaw_,
    target_yaw_,
    error,
    u_sat);
}

}  // namespace heading_control


// ---------- Main ----------

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  // [DOC] spin() atiende la IMU, el timer y los parámetros hasta Ctrl+C
  rclcpp::spin(
    std::make_shared<heading_control::HeadingPidController>());

  rclcpp::shutdown();

  return 0;
}
```

### 6.3 `CMakeLists.txt`

```cmake
cmake_minimum_required(VERSION 3.8)
project(heading_control)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# 1. Buscar las dependencias
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rcl_interfaces REQUIRED)

# 2. Crear el ejecutable a partir del .cpp
add_executable(heading_pid_node src/heading_pid_controller.cpp)

# 3. Decirle dónde están las cabeceras (.hpp)
target_include_directories(heading_pid_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_compile_features(heading_pid_node PUBLIC cxx_std_17)   # [DOC] std::clamp necesita C++17

# 4. Enlazar las librerías de ROS 2
ament_target_dependencies(heading_pid_node
  rclcpp sensor_msgs geometry_msgs std_msgs rcl_interfaces)

# 5. Instalar el ejecutable y las cabeceras
install(TARGETS heading_pid_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
```

---

## 7. Conexión con el módulo de visión

El nodo de visión (`yolo_camara_node`, paquete `yolo_camara`) **no publica velocidades ni mueve los motores**. Se comunica con este sistema solo a través de **dos parámetros** del nodo `heading_pid_controller`, que se cambian en caliente con un cliente de parámetros de ROS 2 (`AsyncParameterClient`):

| Parámetro | Lo modifica | Efecto en el sistema robótico |
|---|---|---|
| `target_yaw` | Señal de giro a la izquierda (`target_yaw += π/2`) | El PID gira el vehículo hasta quedar a +90° y sigue recto |
| `linear_speed` | Semáforos y señal de pare (0.0 · 0.01 · 0.1 m/s) | Cambia `twist.linear.x` en la referencia de `bicycle_steering_controller` |

El callback `onParameters()` de la sección 6.2 recibe esos cambios. Gracias a esta separación, cada parte se prueba por separado: el control se puede probar con `ros2 param set` sin cámara, y la visión sin mover el carro.

El código del nodo de visión, el dataset y el entrenamiento están en el documento de **Visión de Máquina**.


---

## 8. Compilación y ejecución

```bash
# [DOC] En la Raspberry Pi 5 con ROS 2 instalado
cd ~/ros2_ws
colcon build --symlink-install       # [DOC] compila todos los paquetes de src/
source install/setup.bash            # [DOC] carga el entorno del workspace

# [DOC] 0) En el EV3 (ev3dev): iniciar el servidor TCP en el puerto 1301

# 1. Controladores del vehículo (requiere el servidor TCP corriendo en el EV3)
ros2 launch mi_ackermann_bringup carlikebot.launch.xml

# 2. IMU
ros2 launch bno08x_driver bno085_i2c.launch.py

# 3. Controlador de rumbo
ros2 run heading_control heading_pid_node

# 4. Visión
ros2 run yolo_camara detectar
```

**Comandos útiles para depurar:**

```bash
ros2 topic echo /imu                                          # [DOC] ver datos de la IMU
ros2 param set /heading_pid_controller linear_speed 0.1       # [DOC] cambiar la velocidad a mano
ros2 param set /heading_pid_controller target_yaw 1.57        # [DOC] cambiar el rumbo a mano
ros2 run rqt_image_view rqt_image_view /yolo/imagen_detecciones   # [DOC] ver las detecciones
```

---

## 9. Observaciones técnicas

Son observaciones que salieron al revisar el código. **No se cambió nada en el repositorio.**

1. **`display.launch.xml`** busca el paquete `my_robot_description` y un archivo `rviz/urdf_config.rviz`, pero el paquete se llama `mi_ackermann_description` y no tiene carpeta `rviz/`. Este launch no se usó en el flujo final, que arranca desde `mi_ackermann_bringup`.
2. **Servidor TCP del EV3:** el programa que corre en el EV3 (ev3dev) y responde al protocolo `"vel%,dir°\n"` no está en el repositorio. Habría que agregarlo para poder reproducir el proyecto completo.
3. **Orden de arranque:** el nodo de visión lee el `target_yaw` inicial del PID. Conviene lanzar los controladores, la IMU y el PID **antes** que la visión.
4. **Paquete `control_car`:** está vacío, solo tiene la plantilla generada por `ros2 pkg create`. No se usa.
5. **Comunicación síncrona:** `recv()` bloquea el ciclo de `ros2_control` hasta que responde el EV3. Por eso el `update_rate` se dejó en 20 Hz. Si el EV3 tarda, el lazo se atrasa.

