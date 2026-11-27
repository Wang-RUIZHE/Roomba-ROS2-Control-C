#define _POSIX_C_SOURCE 200809L

#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include <stdint.h>
#include <time.h>
#include <math.h>
#include <string.h>
#include <signal.h>

#include <rcl/rcl.h>
#include <rcl/wait.h>
#include <rmw/qos_profiles.h>

#include <geometry_msgs/msg/twist_stamped.h>
#include <rosgraph_msgs/msg/clock.h>
#include <nav_msgs/msg/odometry.h>
#include <std_msgs/msg/string.h>
#include <std_msgs/msg/bool.h>
#include <std_srvs/srv/trigger.h>

// ========================================
// BLOQUE 1: Parámetros del sistema
// 系统参数
// ========================================

#define PI 3.14159265358979323846

#define TARGET_DISTANCE     1.0
#define TARGET_ANGLE        (2.0 * PI)

#define MAX_LINEAR_SPEED    0.2
#define MAX_ANGULAR_SPEED   0.8

#define DISTANCE_TOLERANCE  0.005
#define ANGLE_TOLERANCE     0.01

#define KP_LINEAR           1.0
#define KP_ANGULAR          1.0

#define CONTROL_PERIOD_NS   100000000LL
#define WAIT_TIMEOUT_NS     50000000LL
#define DATA_TIMEOUT_NS     500000000LL
#define MAX_MOTION_TIME_NS  30000000000LL

// Parámetros del permiso
// 运动许可参数

#define PERMISSION_VALID_NS 10000000000LL
#define PERMISSION_RENEW_NS 9000000000LL
#define RESPONSE_TIMEOUT_NS 1000000000LL
#define RETRY_PERIOD_NS     1000000000LL

// ========================================
// BLOQUE 2: Modos y estados
// 运动模式和状态
// ========================================

typedef enum
{
    STOP,
    FORWARD,
    BACKWARD,
    TURN_LEFT,
    TURN_RIGHT

} MotionMode;

typedef enum
{
    IDLE,
    MOVING,
    EMERGENCY,
    BLOCKED

} RobotState;

// ========================================
// BLOQUE 3: Estructuras de control
// 控制数据结构
// ========================================

typedef struct
{
    RobotState state;
    MotionMode mode;

    double x_initial;
    double y_initial;
    double yaw_initial;

    double yaw_previous;
    double accumulated_yaw;

    double target;
    double tolerance;
    double progress;
    double error;

    int64_t start_wall;
    int64_t start_sim;
    int64_t last_publish;

    unsigned int publish_count;

} MotionControl;

// Estado del permiso
// 许可状态

typedef struct
{
    bool granted;
    bool pending;

    int64_t sequence_number;
    int64_t request_time;
    int64_t expiration_time;
    int64_t next_request;

} PermissionControl;

// ========================================
// BLOQUE 4: Funciones auxiliares
// 辅助函数
// ========================================

static volatile sig_atomic_t running = 1;

static void signal_handler(int signal_number)
{
    (void)signal_number;
    running = 0;
}

static int64_t monotonic_time_ns(void)
{
    struct timespec ts;

    if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0)
        return -1;

    return (int64_t)ts.tv_sec * 1000000000LL
           + ts.tv_nsec;
}

static double quaternion_to_yaw(
    double qx, double qy,
    double qz, double qw)
{
    return atan2(
        2.0 * (qw*qz + qx*qy),
        1.0 - 2.0 * (qy*qy + qz*qz)
    );
}

static double normalize_angle(double angle)
{
    while (angle > PI)
        angle -= 2.0 * PI;

    while (angle < -PI)
        angle += 2.0 * PI;

    return angle;
}

static double clamp(double value,
                    double minimum,
                    double maximum)
{
    if (value > maximum)
        return maximum;

    if (value < minimum)
        return minimum;

    return value;
}

static MotionMode parse_command(const char *command)
{
    if (strcmp(command, "adelante") == 0)
        return FORWARD;

    if (strcmp(command, "atras") == 0)
        return BACKWARD;

    if (strcmp(command, "izquierda") == 0)
        return TURN_LEFT;

    if (strcmp(command, "derecha") == 0)
        return TURN_RIGHT;

    return STOP;
}

static const char *motion_name(MotionMode mode)
{
    switch (mode)
    {
        case FORWARD:    return "ADELANTE";
        case BACKWARD:   return "ATRAS";
        case TURN_LEFT:  return "IZQUIERDA";
        case TURN_RIGHT: return "DERECHA";
        default:         return "STOP";
    }
}

static bool is_linear_motion(MotionMode mode)
{
    return mode == FORWARD || mode == BACKWARD;
}

// ========================================
// BLOQUE 5: Publicación de velocidades
// 速度发布
// ========================================

static bool publish_velocity(
    rcl_publisher_t *publisher,
    geometry_msgs__msg__TwistStamped *msg,
    double linear,
    double angular)
{
    msg->twist.linear.x = linear;
    msg->twist.linear.y = 0.0;
    msg->twist.linear.z = 0.0;

    msg->twist.angular.x = 0.0;
    msg->twist.angular.y = 0.0;
    msg->twist.angular.z = angular;

    if (rcl_publish(publisher, msg, NULL) != RCL_RET_OK)
    {
        fprintf(stderr, "Error al publicar velocidad\n");
        return false;
    }

    return true;
}

// ========================================
// BLOQUE 6: Gestión del movimiento
// 运动任务管理
// ========================================

static void start_motion(
    MotionControl *control,
    MotionMode mode,
    double x,
    double y,
    double yaw,
    int64_t wall_time,
    int64_t sim_time)
{
    control->state = MOVING;
    control->mode = mode;

    control->x_initial = x;
    control->y_initial = y;
    control->yaw_initial = yaw;

    control->yaw_previous = yaw;
    control->accumulated_yaw = 0.0;

    control->target = is_linear_motion(mode)
                      ? TARGET_DISTANCE
                      : TARGET_ANGLE;

    control->tolerance = is_linear_motion(mode)
                         ? DISTANCE_TOLERANCE
                         : ANGLE_TOLERANCE;

    control->progress = 0.0;
    control->error = control->target;

    control->start_wall = wall_time;
    control->start_sim = sim_time;

    control->last_publish =
        sim_time - CONTROL_PERIOD_NS;

    control->publish_count = 0;

    printf("\n================================\n");
    printf("Movimiento iniciado\n");
    printf("Modo: %s\n", motion_name(mode));
    printf("Estado: MOVING\n");
    printf("X inicial: %.6f m\n", x);
    printf("Y inicial: %.6f m\n", y);
    printf("Yaw inicial: %.6f rad\n", yaw);
    printf("================================\n");
}

static bool finish_motion(
    MotionControl *control,
    rcl_publisher_t *publisher,
    geometry_msgs__msg__TwistStamped *msg,
    int64_t sim_time,
    bool completed)
{
    bool stopped =
        publish_velocity(publisher, msg, 0.0, 0.0);

    printf("\n================================\n");
    printf("RESULTADOS DEL MOVIMIENTO\n");
    printf("Modo: %s\n", motion_name(control->mode));

    printf("%s\n",
           completed && stopped
           ? "Objetivo alcanzado"
           : "Movimiento interrumpido");

    if (is_linear_motion(control->mode))
    {
        printf("Distancia: %.4f m\n", control->progress);
        printf("Error: %.4f m\n", control->error);
    }
    else
    {
        printf("Angulo: %.3f grados\n",
               control->progress * 180.0 / PI);

        printf("Error: %.3f grados\n",
               control->error * 180.0 / PI);
    }

    printf("Mensajes publicados: %u\n",
           control->publish_count);

    printf("Tiempo: %.3f s\n",
           (sim_time - control->start_sim) / 1e9);

    control->state = IDLE;
    control->mode = STOP;

    printf("Estado: IDLE\n");
    printf("================================\n");

    return stopped;
}

// ========================================
// BLOQUE 7: Gestión de emergencia
// 紧急制动管理
// ========================================

static bool activate_emergency(
    MotionControl *control,
    rcl_publisher_t *publisher,
    geometry_msgs__msg__TwistStamped *msg)
{
    control->state = EMERGENCY;
    control->mode = STOP;

    bool stopped =
        publish_velocity(publisher, msg, 0.0, 0.0);

    printf("\n================================\n");
    printf("!!! PARADA DE EMERGENCIA !!!\n");
    printf("Estado: EMERGENCY\n");
    printf("Movimiento bloqueado\n");
    printf("================================\n");

    return stopped;
}

// ========================================
// BLOQUE 8: Gestión de permisos
// 新增：运动许可管理
// ========================================

static bool permission_valid(
    const PermissionControl *permission,
    int64_t now)
{
    return permission->granted &&
           now < permission->expiration_time;
}

static void revoke_permission(
    PermissionControl *permission)
{
    permission->granted = false;
    permission->expiration_time = 0;
}

// Enviar solicitud sin bloquear el control
// 非阻塞发送许可申请

static bool request_permission(
    PermissionControl *permission,
    rcl_client_t *client,
    rcl_node_t *node,
    std_srvs__srv__Trigger_Request *request,
    int64_t now)
{
    if (permission->pending ||
        now < permission->next_request)
    {
        return true;
    }

    bool available = false;

    rcl_ret_t ret =
        rcl_service_server_is_available(
            node, client, &available
        );

    if (ret != RCL_RET_OK)
    {
        revoke_permission(permission);
        return false;
    }

    if (!available)
    {
        permission->next_request =
            now + RETRY_PERIOD_NS;

        printf("[GESTOR] Servicio no disponible\n");
        return true;
    }

    int64_t sequence_number = 0;

    ret = rcl_send_request(
        client, request, &sequence_number
    );

    if (ret != RCL_RET_OK)
    {
        revoke_permission(permission);
        return false;
    }

    permission->pending = true;
    permission->sequence_number = sequence_number;
    permission->request_time = now;

    printf("[GESTOR] Solicitud de permiso enviada\n");

    return true;
}

// Procesar respuesta del gestor
// 处理管理器响应

static bool process_permission_response(
    PermissionControl *permission,
    rcl_client_t *client,
    std_srvs__srv__Trigger_Response *response,
    int64_t now)
{
    rmw_request_id_t header;

    rcl_ret_t ret = rcl_take_response(
        client, &header, response
    );

    if (ret == RCL_RET_CLIENT_TAKE_FAILED)
        return true;

    if (ret != RCL_RET_OK)
    {
        revoke_permission(permission);
        return false;
    }

    // Ignorar respuestas antiguas
    // 忽略过期或不匹配的响应

    if (!permission->pending ||
        header.sequence_number !=
        permission->sequence_number)
    {
        printf("[GESTOR] Respuesta antigua ignorada\n");
        return true;
    }

    permission->pending = false;

    if (now - permission->request_time >=
        RESPONSE_TIMEOUT_NS)
    {
        revoke_permission(permission);

        permission->next_request =
            now + RETRY_PERIOD_NS;

        printf("[GESTOR] Respuesta fuera de plazo\n");
        return true;
    }

    if (response->success)
    {
        permission->granted = true;

        // Validez desde el envío de la solicitud
        // 从请求发送时刻计算有效期

        permission->expiration_time =
            permission->request_time +
            PERMISSION_VALID_NS;

        permission->next_request =
            permission->request_time +
            PERMISSION_RENEW_NS;

        printf("\n[GESTOR] PERMISO CONCEDIDO\n");
        printf("[GESTOR] Validez maxima: 10 segundos\n");
    }
    else
    {
        revoke_permission(permission);

        permission->next_request =
            now + RETRY_PERIOD_NS;

        printf("\n[GESTOR] PERMISO DENEGADO\n");
    }

    return true;
}

// Supervisar timeout y caducidad
// 检查响应超时和许可过期

static void check_permission_timeout(
    PermissionControl *permission,
    int64_t now)
{
    if (permission->pending &&
        now - permission->request_time >=
        RESPONSE_TIMEOUT_NS)
    {
        permission->pending = false;

        revoke_permission(permission);

        permission->next_request =
            now + RETRY_PERIOD_NS;

        printf("[GESTOR] Timeout de respuesta\n");
    }

    if (permission->granted &&
        now >= permission->expiration_time)
    {
        revoke_permission(permission);

        printf("[GESTOR] Permiso caducado\n");
    }
}

// ========================================
// BLOQUE 9: Función principal
// 主函数
// ========================================

int main(int argc, char *argv[])
{
    int result = EXIT_SUCCESS;

    signal(SIGINT, signal_handler);
    signal(SIGTERM, signal_handler);

    rcl_allocator_t allocator =
        rcl_get_default_allocator();

    rcl_context_t context =
        rcl_get_zero_initialized_context();

    rcl_init_options_t init_options =
        rcl_get_zero_initialized_init_options();

    if (rcl_init_options_init(
            &init_options, allocator) != RCL_RET_OK)
    {
        return EXIT_FAILURE;
    }

    if (rcl_init(
            argc,
            (const char * const *)argv,
            &init_options,
            &context) != RCL_RET_OK)
    {
        result = EXIT_FAILURE;
        goto cleanup_options;
    }

    printf("ROS2 inicializado correctamente\n");

    // ========================================
    // BLOQUE 10: Nodo
    // 创建节点
    // ========================================

    rcl_node_t node =
        rcl_get_zero_initialized_node();

    rcl_node_options_t node_options =
        rcl_node_get_default_options();

    if (rcl_node_init(
            &node, "robot_control", "",
            &context, &node_options) != RCL_RET_OK)
    {
        result = EXIT_FAILURE;
        goto cleanup_context;
    }

    printf("Nodo robot_control: ACTIVO\n");

    // ========================================
    // BLOQUE 11: Publicador
    // 速度发布者
    // ========================================

    rcl_publisher_t publisher =
        rcl_get_zero_initialized_publisher();

    rcl_publisher_options_t publisher_options =
        rcl_publisher_get_default_options();

    if (rcl_publisher_init(
            &publisher,
            &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(
                geometry_msgs, msg, TwistStamped),
            "/diff_drive_controller/cmd_vel",
            &publisher_options) != RCL_RET_OK)
    {
        result = EXIT_FAILURE;
        goto cleanup_node;
    }

    printf("Publicador cmd_vel: ACTIVO\n");

    // ========================================
    // BLOQUE 12: Suscriptores
    // 四个订阅者
    // ========================================

    rcl_subscription_options_t sensor_options =
        rcl_subscription_get_default_options();

    sensor_options.qos = rmw_qos_profile_sensor_data;
    sensor_options.qos.depth = 1;

    rcl_subscription_options_t voice_options =
        rcl_subscription_get_default_options();

    voice_options.qos.depth = 1;

    rcl_subscription_options_t emergency_options =
        rcl_subscription_get_default_options();

    emergency_options.qos.depth = 10;

    emergency_options.qos.reliability =
        RMW_QOS_POLICY_RELIABILITY_RELIABLE;

    rcl_subscription_t clock_subscriber =
        rcl_get_zero_initialized_subscription();

    if (rcl_subscription_init(
            &clock_subscriber,
            &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(
                rosgraph_msgs, msg, Clock),
            "/clock",
            &sensor_options) != RCL_RET_OK)
    {
        result = EXIT_FAILURE;
        goto cleanup_publisher;
    }

    rcl_subscription_t odom_subscriber =
        rcl_get_zero_initialized_subscription();

    if (rcl_subscription_init(
            &odom_subscriber,
            &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(
                nav_msgs, msg, Odometry),
            "/diff_drive_controller/odom",
            &sensor_options) != RCL_RET_OK)
    {
        result = EXIT_FAILURE;
        goto cleanup_clock_subscriber;
    }

    rcl_subscription_t voice_subscriber =
        rcl_get_zero_initialized_subscription();

    if (rcl_subscription_init(
            &voice_subscriber,
            &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(
                std_msgs, msg, String),
            "/voice_command",
            &voice_options) != RCL_RET_OK)
    {
        result = EXIT_FAILURE;
        goto cleanup_odom_subscriber;
    }

    rcl_subscription_t emergency_subscriber =
        rcl_get_zero_initialized_subscription();

    if (rcl_subscription_init(
            &emergency_subscriber,
            &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(
                std_msgs, msg, Bool),
            "/emergency_stop",
            &emergency_options) != RCL_RET_OK)
    {
        result = EXIT_FAILURE;
        goto cleanup_voice_subscriber;
    }

    printf("Cuatro suscriptores: ACTIVOS\n");

    // ========================================
    // BLOQUE 13: Cliente del gestor
    // 新增：运动许可客户端
    // ========================================

    rcl_client_t permission_client =
        rcl_get_zero_initialized_client();

    rcl_client_options_t client_options =
        rcl_client_get_default_options();

    if (rcl_client_init(
            &permission_client,
            &node,
            ROSIDL_GET_SRV_TYPE_SUPPORT(
                std_srvs, srv, Trigger),
            "/movement_permission",
            &client_options) != RCL_RET_OK)
    {
        result = EXIT_FAILURE;
        goto cleanup_emergency_subscriber;
    }

    printf("Cliente movement_permission: ACTIVO\n");

    // ========================================
    // BLOQUE 14: Mensajes
    // 初始化消息
    // ========================================

    geometry_msgs__msg__TwistStamped velocity_msg;

    if (!geometry_msgs__msg__TwistStamped__init(
            &velocity_msg))
    {
        result = EXIT_FAILURE;
        goto cleanup_client;
    }

    rosgraph_msgs__msg__Clock clock_msg;

    if (!rosgraph_msgs__msg__Clock__init(&clock_msg))
    {
        result = EXIT_FAILURE;
        goto cleanup_velocity_message;
    }

    nav_msgs__msg__Odometry odom_msg;

    if (!nav_msgs__msg__Odometry__init(&odom_msg))
    {
        result = EXIT_FAILURE;
        goto cleanup_clock_message;
    }

    std_msgs__msg__String voice_msg;

    if (!std_msgs__msg__String__init(&voice_msg))
    {
        result = EXIT_FAILURE;
        goto cleanup_odom_message;
    }

    std_msgs__msg__Bool emergency_msg;

    if (!std_msgs__msg__Bool__init(&emergency_msg))
    {
        result = EXIT_FAILURE;
        goto cleanup_voice_message;
    }

    std_srvs__srv__Trigger_Request permission_request;

    if (!std_srvs__srv__Trigger_Request__init(
            &permission_request))
    {
        result = EXIT_FAILURE;
        goto cleanup_emergency_message;
    }

    std_srvs__srv__Trigger_Response permission_response;

    if (!std_srvs__srv__Trigger_Response__init(
            &permission_response))
    {
        result = EXIT_FAILURE;
        goto cleanup_permission_request;
    }

    // ========================================
    // BLOQUE 15: Wait Set
    // 四个订阅者 + 一个客户端
    // ========================================

    rcl_wait_set_t wait_set =
        rcl_get_zero_initialized_wait_set();

    if (rcl_wait_set_init(
            &wait_set,
            4,  // Suscriptores
            0,  // Guard conditions
            0,  // Temporizadores
            1,  // Clientes
            0,  // Servicios
            0,  // Eventos
            &context,
            allocator) != RCL_RET_OK)
    {
        result = EXIT_FAILURE;
        goto cleanup_permission_response;
    }

    // ========================================
    // BLOQUE 16: Estado inicial
    // 默认禁止运动
    // ========================================

    MotionControl control = {0};

    control.state = BLOCKED;
    control.mode = STOP;

    PermissionControl permission = {0};

    bool clock_received = false;
    bool odom_received = false;

    double x_current = 0.0;
    double y_current = 0.0;
    double yaw_current = 0.0;

    int64_t sim_time = 0;
    int64_t odom_stamp = 0;

    int64_t last_clock_wall = 0;
    int64_t last_odom_wall = 0;
    int64_t last_stop_publish = 0;

    printf("\n================================\n");
    printf("SISTEMA DE CONTROL ACTIVO\n");
    printf("Estado inicial: BLOCKED\n");
    printf("Permiso inicial: DENEGADO\n");
    printf("Voice: /voice_command\n");
    printf("Emergency: /emergency_stop\n");
    printf("Gestor: /movement_permission\n");
    printf("================================\n");

    // ========================================
    // BLOQUE 17: Bucle principal
    // 主控制循环
    // ========================================

    while (running && rcl_context_is_valid(&context))
    {
        size_t clock_index = 0;
        size_t odom_index = 0;
        size_t voice_index = 0;
        size_t emergency_index = 0;
        size_t client_index = 0;

        if (rcl_wait_set_clear(&wait_set) != RCL_RET_OK ||
            rcl_wait_set_add_subscription(
                &wait_set, &clock_subscriber,
                &clock_index) != RCL_RET_OK ||
            rcl_wait_set_add_subscription(
                &wait_set, &odom_subscriber,
                &odom_index) != RCL_RET_OK ||
            rcl_wait_set_add_subscription(
                &wait_set, &voice_subscriber,
                &voice_index) != RCL_RET_OK ||
            rcl_wait_set_add_subscription(
                &wait_set, &emergency_subscriber,
                &emergency_index) != RCL_RET_OK ||
            rcl_wait_set_add_client(
                &wait_set, &permission_client,
                &client_index) != RCL_RET_OK)
        {
            result = EXIT_FAILURE;
            break;
        }

        rcl_ret_t ret =
            rcl_wait(&wait_set, WAIT_TIMEOUT_NS);

        if (!running)
            break;

        if (ret != RCL_RET_OK &&
            ret != RCL_RET_TIMEOUT)
        {
            result = EXIT_FAILURE;
            break;
        }

        bool ready = ret == RCL_RET_OK;

        // ====================================
        // 17.1 Reloj de simulación
        // 仿真时钟
        // ====================================

        if (ready &&
            wait_set.subscriptions[clock_index] != NULL)
        {
            rcl_ret_t tr = rcl_take(
                &clock_subscriber, &clock_msg,
                NULL, NULL
            );

            if (tr == RCL_RET_OK)
            {
                int64_t new_time =
                    (int64_t)clock_msg.clock.sec
                    * 1000000000LL
                    + clock_msg.clock.nanosec;

                if (clock_received &&
                    new_time < sim_time)
                {
                    fprintf(stderr,
                            "Reinicio del reloj\n");

                    result = EXIT_FAILURE;
                    break;
                }

                if (!clock_received ||
                    new_time > sim_time)
                {
                    last_clock_wall =
                        monotonic_time_ns();
                }

                sim_time = new_time;
                clock_received = true;

                velocity_msg.header.stamp =
                    clock_msg.clock;
            }
            else if (tr !=
                     RCL_RET_SUBSCRIPTION_TAKE_FAILED)
            {
                result = EXIT_FAILURE;
                break;
            }
        }

        // ====================================
        // 17.2 Emergencia: máxima prioridad
        // 急停最高优先级
        // ====================================

        bool emergency_event = false;

        if (ready &&
            wait_set.subscriptions[emergency_index]
            != NULL)
        {
            for (int i = 0; i < 10; i++)
            {
                rcl_ret_t tr = rcl_take(
                    &emergency_subscriber,
                    &emergency_msg,
                    NULL, NULL
                );

                if (tr ==
                    RCL_RET_SUBSCRIPTION_TAKE_FAILED)
                    break;

                if (tr != RCL_RET_OK)
                {
                    result = EXIT_FAILURE;
                    break;
                }

                emergency_event = true;

                if (emergency_msg.data)
                {
                    if (!activate_emergency(
                            &control,
                            &publisher,
                            &velocity_msg))
                    {
                        result = EXIT_FAILURE;
                        break;
                    }
                }
                else if (control.state == EMERGENCY)
                {
                    control.state = BLOCKED;
                    control.mode = STOP;

                    printf("Emergencia desactivada\n");
                }
            }

            if (result != EXIT_SUCCESS)
                break;
        }

        // ====================================
        // 17.3 Odometría
        // 里程计反馈
        // ====================================

        if (ready &&
            wait_set.subscriptions[odom_index] != NULL)
        {
            rcl_ret_t tr = rcl_take(
                &odom_subscriber, &odom_msg,
                NULL, NULL
            );

            if (tr == RCL_RET_OK)
            {
                int64_t new_stamp =
                    (int64_t)odom_msg.header.stamp.sec
                    * 1000000000LL
                    + odom_msg.header.stamp.nanosec;

                if (odom_received &&
                    new_stamp < odom_stamp)
                {
                    result = EXIT_FAILURE;
                    break;
                }

                x_current =
                    odom_msg.pose.pose.position.x;

                y_current =
                    odom_msg.pose.pose.position.y;

                double qx =
                    odom_msg.pose.pose.orientation.x;

                double qy =
                    odom_msg.pose.pose.orientation.y;

                double qz =
                    odom_msg.pose.pose.orientation.z;

                double qw =
                    odom_msg.pose.pose.orientation.w;

                double norm =
                    sqrt(qx*qx + qy*qy + qz*qz + qw*qw);

                if (!isfinite(norm) || norm < 1e-9)
                {
                    result = EXIT_FAILURE;
                    break;
                }

                yaw_current = quaternion_to_yaw(
                    qx/norm, qy/norm,
                    qz/norm, qw/norm
                );

                if (!isfinite(x_current) ||
                    !isfinite(y_current) ||
                    !isfinite(yaw_current))
                {
                    result = EXIT_FAILURE;
                    break;
                }

                if (!odom_received ||
                    new_stamp > odom_stamp)
                {
                    if (control.state == MOVING)
                    {
                        control.accumulated_yaw +=
                            normalize_angle(
                                yaw_current -
                                control.yaw_previous
                            );

                        control.yaw_previous =
                            yaw_current;
                    }

                    last_odom_wall =
                        monotonic_time_ns();
                }

                odom_stamp = new_stamp;
                odom_received = true;
            }
            else if (tr !=
                     RCL_RET_SUBSCRIPTION_TAKE_FAILED)
            {
                result = EXIT_FAILURE;
                break;
            }
        }

        int64_t now = monotonic_time_ns();

        if (now < 0)
        {
            result = EXIT_FAILURE;
            break;
        }

        bool data_valid =
            clock_received &&
            odom_received &&
            last_clock_wall >= 0 &&
            last_odom_wall >= 0 &&
            now - last_clock_wall <= DATA_TIMEOUT_NS &&
            now - last_odom_wall <= DATA_TIMEOUT_NS &&
            llabs(sim_time - odom_stamp)
            <= DATA_TIMEOUT_NS;

        // ====================================
        // 17.4 Respuesta del gestor
        // 接收运动许可响应
        // ====================================

        if (ready &&
            wait_set.clients[client_index] != NULL)
        {
            if (!process_permission_response(
                    &permission,
                    &permission_client,
                    &permission_response,
                    now))
            {
                result = EXIT_FAILURE;
                break;
            }
        }

        // ====================================
        // 17.5 Supervisar y solicitar permiso
        // 检查并申请许可
        // ====================================

        check_permission_timeout(&permission, now);

        if (!request_permission(
                &permission,
                &permission_client,
                &node,
                &permission_request,
                now))
        {
            result = EXIT_FAILURE;
            break;
        }

        now = monotonic_time_ns();

        if (now < 0)
        {
            result = EXIT_FAILURE;
            break;
        }

        check_permission_timeout(&permission, now);

        bool allowed =
            permission_valid(&permission, now);

        // ====================================
        // 17.6 Máquina de estados de seguridad
        // 安全状态机
        // ====================================

        if (control.state != EMERGENCY)
        {
            if (!allowed)
            {
                if (control.state != BLOCKED)
                {
                    if (!publish_velocity(
                            &publisher,
                            &velocity_msg,
                            0.0, 0.0))
                    {
                        result = EXIT_FAILURE;
                        break;
                    }

                    control.state = BLOCKED;
                    control.mode = STOP;

                    printf("\n[SEGURIDAD]\n");
                    printf("Movimiento cancelado\n");
                    printf("Estado: BLOCKED\n");
                }
            }
            else if (control.state == BLOCKED)
            {
                control.state = IDLE;
                control.mode = STOP;

                printf("\nEstado: IDLE\n");
                printf("Movimiento autorizado\n");
                printf("Esperando nuevo comando\n");
            }
        }

        // ====================================
        // 17.7 Comandos de voz
        // 文字指令
        // ====================================

        if (ready &&
            wait_set.subscriptions[voice_index] != NULL)
        {
            rcl_ret_t tr = rcl_take(
                &voice_subscriber,
                &voice_msg,
                NULL, NULL
            );

            if (tr == RCL_RET_OK)
            {
                const char *command =
                    voice_msg.data.data;

                printf("\nComando recibido: %s\n",
                       command);

                if (control.state == EMERGENCY ||
                    emergency_event)
                {
                    printf("Comando rechazado: "
                           "emergencia\n");
                }
                else if (!allowed ||
                         control.state == BLOCKED)
                {
                    printf("Comando rechazado: "
                           "sin permiso del gestor\n");
                }
                else if (strcmp(command, "stop") == 0)
                {
                    if (control.state == MOVING)
                    {
                        if (!finish_motion(
                                &control,
                                &publisher,
                                &velocity_msg,
                                sim_time, false))
                        {
                            result = EXIT_FAILURE;
                            break;
                        }
                    }
                    else if (!publish_velocity(
                                 &publisher,
                                 &velocity_msg,
                                 0.0, 0.0))
                    {
                        result = EXIT_FAILURE;
                        break;
                    }
                }
                else
                {
                    MotionMode requested =
                        parse_command(command);

                    if (requested == STOP)
                    {
                        printf("Comando desconocido\n");
                    }
                    else if (control.state == MOVING)
                    {
                        printf("Robot ocupado\n");
                    }
                    else if (!data_valid)
                    {
                        printf("Datos no disponibles\n");
                    }
                    else
                    {
                        start_motion(
                            &control,
                            requested,
                            x_current,
                            y_current,
                            yaw_current,
                            now,
                            sim_time
                        );
                    }
                }
            }
            else if (tr !=
                     RCL_RET_SUBSCRIPTION_TAKE_FAILED)
            {
                result = EXIT_FAILURE;
                break;
            }
        }

        // ====================================
        // 17.8 Estados bloqueados
        // 禁止运动状态
        // ====================================

        if (control.state == EMERGENCY ||
            control.state == BLOCKED)
        {
            if (clock_received &&
                now - last_stop_publish
                >= CONTROL_PERIOD_NS)
            {
                if (!publish_velocity(
                        &publisher,
                        &velocity_msg,
                        0.0, 0.0))
                {
                    result = EXIT_FAILURE;
                    break;
                }

                last_stop_publish = now;
            }

            continue;
        }

        if (control.state == IDLE)
            continue;

        // ====================================
        // 17.9 Supervisión del movimiento
        // 运动监控
        // ====================================

        if (!data_valid ||
            now - control.start_wall >=
            MAX_MOTION_TIME_NS)
        {
            printf("Movimiento cancelado: timeout\n");

            if (!finish_motion(
                    &control,
                    &publisher,
                    &velocity_msg,
                    sim_time, false))
            {
                result = EXIT_FAILURE;
                break;
            }

            continue;
        }

        // ====================================
        // 17.10 Calcular progreso
        // 计算运动进度
        // ====================================

        double dx =
            x_current - control.x_initial;

        double dy =
            y_current - control.y_initial;

        double distance =
            dx * cos(control.yaw_initial) +
            dy * sin(control.yaw_initial);

        switch (control.mode)
        {
            case FORWARD:
                control.progress = distance;
                break;

            case BACKWARD:
                control.progress = -distance;
                break;

            case TURN_LEFT:
                control.progress =
                    control.accumulated_yaw;
                break;

            case TURN_RIGHT:
                control.progress =
                    -control.accumulated_yaw;
                break;

            default:
                break;
        }

        control.error =
            control.target - control.progress;

        if (control.error <= control.tolerance)
        {
            bool completed =
                fabs(control.error) <= control.tolerance;

            if (!finish_motion(
                    &control,
                    &publisher,
                    &velocity_msg,
                    sim_time,
                    completed))
            {
                result = EXIT_FAILURE;
                break;
            }

            continue;
        }

        if (sim_time - control.last_publish
            < CONTROL_PERIOD_NS)
        {
            continue;
        }

        // ====================================
        // 17.11 Control proporcional
        // 比例控制器
        // ====================================

        double linear = 0.0;
        double angular = 0.0;

        switch (control.mode)
        {
            case FORWARD:
                linear = clamp(
                    KP_LINEAR * control.error,
                    0.0, MAX_LINEAR_SPEED);
                break;

            case BACKWARD:
                linear = -clamp(
                    KP_LINEAR * control.error,
                    0.0, MAX_LINEAR_SPEED);
                break;

            case TURN_LEFT:
                angular = clamp(
                    KP_ANGULAR * control.error,
                    0.0, MAX_ANGULAR_SPEED);
                break;

            case TURN_RIGHT:
                angular = -clamp(
                    KP_ANGULAR * control.error,
                    0.0, MAX_ANGULAR_SPEED);
                break;

            default:
                break;
        }

        // ====================================
        // 17.12 Última comprobación de permiso
        // 发布非零速度前再次检查许可
        // ====================================

        int64_t publish_time = monotonic_time_ns();

        if (publish_time < 0)
        {
            result = EXIT_FAILURE;
            break;
        }

        check_permission_timeout(
            &permission, publish_time
        );

        if (!permission_valid(
                &permission, publish_time))
        {
            control.state = BLOCKED;
            control.mode = STOP;

            if (!publish_velocity(
                    &publisher,
                    &velocity_msg,
                    0.0, 0.0))
            {
                result = EXIT_FAILURE;
                break;
            }

            printf("Permiso perdido: BLOCKED\n");
            continue;
        }

        if (!publish_velocity(
                &publisher,
                &velocity_msg,
                linear, angular))
        {
            result = EXIT_FAILURE;
            break;
        }

        control.last_publish = sim_time;
        control.publish_count++;

        if (is_linear_motion(control.mode))
        {
            printf("[%03u] %s | "
                   "Distancia: %.4f m | "
                   "Error: %.4f m | "
                   "v: %.4f m/s\n",

                   control.publish_count,
                   motion_name(control.mode),
                   control.progress,
                   control.error,
                   linear);
        }
        else
        {
            printf("[%03u] %s | "
                   "Angulo: %.2f grados | "
                   "Error: %.2f grados | "
                   "w: %.4f rad/s\n",

                   control.publish_count,
                   motion_name(control.mode),
                   control.progress * 180.0 / PI,
                   control.error * 180.0 / PI,
                   angular);
        }
    }

    // ========================================
    // BLOQUE 18: Parada del sistema
    // 系统停止
    // ========================================

    printf("\nDeteniendo el sistema...\n");

    if (rcl_context_is_valid(&context))
    {
        if (!publish_velocity(
                &publisher,
                &velocity_msg,
                0.0, 0.0))
        {
            result = EXIT_FAILURE;
        }
    }
    else
    {
        result = EXIT_FAILURE;
    }

    // ========================================
    // BLOQUE 19: Liberación de recursos
    // 释放资源
    // ========================================

    if (rcl_wait_set_fini(&wait_set) != RCL_RET_OK)
        result = EXIT_FAILURE;

cleanup_permission_response:

    std_srvs__srv__Trigger_Response__fini(
        &permission_response);

cleanup_permission_request:

    std_srvs__srv__Trigger_Request__fini(
        &permission_request);

cleanup_emergency_message:

    std_msgs__msg__Bool__fini(&emergency_msg);

cleanup_voice_message:

    std_msgs__msg__String__fini(&voice_msg);

cleanup_odom_message:

    nav_msgs__msg__Odometry__fini(&odom_msg);

cleanup_clock_message:

    rosgraph_msgs__msg__Clock__fini(&clock_msg);

cleanup_velocity_message:

    geometry_msgs__msg__TwistStamped__fini(
        &velocity_msg);

cleanup_client:

    if (rcl_client_fini(
            &permission_client, &node) != RCL_RET_OK)
        result = EXIT_FAILURE;

cleanup_emergency_subscriber:

    if (rcl_subscription_fini(
            &emergency_subscriber, &node) != RCL_RET_OK)
        result = EXIT_FAILURE;

cleanup_voice_subscriber:

    if (rcl_subscription_fini(
            &voice_subscriber, &node) != RCL_RET_OK)
        result = EXIT_FAILURE;

cleanup_odom_subscriber:

    if (rcl_subscription_fini(
            &odom_subscriber, &node) != RCL_RET_OK)
        result = EXIT_FAILURE;

cleanup_clock_subscriber:

    if (rcl_subscription_fini(
            &clock_subscriber, &node) != RCL_RET_OK)
        result = EXIT_FAILURE;

cleanup_publisher:

    if (rcl_publisher_fini(
            &publisher, &node) != RCL_RET_OK)
        result = EXIT_FAILURE;

cleanup_node:

    if (rcl_node_fini(&node) != RCL_RET_OK)
        result = EXIT_FAILURE;

cleanup_context:

    if (rcl_shutdown(&context) != RCL_RET_OK)
        result = EXIT_FAILURE;

    if (rcl_context_fini(&context) != RCL_RET_OK)
        result = EXIT_FAILURE;

cleanup_options:

    if (rcl_init_options_fini(
            &init_options) != RCL_RET_OK)
        result = EXIT_FAILURE;

    printf("%s\n",
           result == EXIT_SUCCESS
           ? "Sistema finalizado correctamente"
           : "Sistema finalizado con errores");

    return result;
}
