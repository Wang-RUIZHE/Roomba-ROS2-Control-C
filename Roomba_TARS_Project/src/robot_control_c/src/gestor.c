#define _POSIX_C_SOURCE 200809L

#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include <signal.h>

#include <rcl/rcl.h>
#include <rcl/wait.h>

#include <std_srvs/srv/trigger.h>
#include <std_srvs/srv/set_bool.h>

#include <rosidl_runtime_c/string_functions.h>

// ========================================
// BLOQUE 1: Variables globales
// 全局变量
// ========================================

#define WAIT_TIMEOUT_NS 100000000LL

static volatile sig_atomic_t running = 1;

// Permiso inicial denegado
// 初始状态禁止运动

static bool movement_allowed = false;

// ========================================
// BLOQUE 2: Gestión de señales
// 信号处理
// ========================================

static void signal_handler(int signal_number)
{
    (void)signal_number;
    running = 0;
}

// ========================================
// BLOQUE 3: Función principal
// 主函数
// ========================================

int main(int argc, char *argv[])
{
    int result = EXIT_SUCCESS;

    signal(SIGINT, signal_handler);
    signal(SIGTERM, signal_handler);

    printf("Iniciando gestor de permisos...\n");

    // ========================================
    // BLOQUE 4: Inicialización ROS2
    // 初始化 ROS2
    // ========================================

    rcl_allocator_t allocator =
        rcl_get_default_allocator();

    rcl_context_t context =
        rcl_get_zero_initialized_context();

    rcl_init_options_t init_options =
        rcl_get_zero_initialized_init_options();

    if (rcl_init_options_init(
            &init_options, allocator) != RCL_RET_OK)
    {
        fprintf(stderr, "Error en init_options\n");
        return EXIT_FAILURE;
    }

    if (rcl_init(
            argc,
            (const char * const *)argv,
            &init_options,
            &context) != RCL_RET_OK)
    {
        fprintf(stderr, "Error al inicializar ROS2\n");
        result = EXIT_FAILURE;
        goto cleanup_options;
    }

    printf("ROS2 inicializado correctamente\n");

    // ========================================
    // BLOQUE 5: Crear nodo
    // 创建管理节点
    // ========================================

    rcl_node_t node =
        rcl_get_zero_initialized_node();

    rcl_node_options_t node_options =
        rcl_node_get_default_options();

    if (rcl_node_init(
            &node,
            "permission_manager",
            "",
            &context,
            &node_options) != RCL_RET_OK)
    {
        fprintf(stderr, "Error al crear el nodo\n");
        result = EXIT_FAILURE;
        goto cleanup_context;
    }

    printf("Nodo permission_manager creado\n");

    // ========================================
    // BLOQUE 6: Servicio de permiso
    // 创建运动许可服务
    // ========================================

    rcl_service_t permission_service =
        rcl_get_zero_initialized_service();

    rcl_service_options_t permission_options =
        rcl_service_get_default_options();

    if (rcl_service_init(
            &permission_service,
            &node,
            ROSIDL_GET_SRV_TYPE_SUPPORT(
                std_srvs, srv, Trigger),
            "/movement_permission",
            &permission_options) != RCL_RET_OK)
    {
        fprintf(stderr,
                "Error al crear movement_permission\n");

        result = EXIT_FAILURE;
        goto cleanup_node;
    }

    printf("Servicio movement_permission: ACTIVO\n");

    // ========================================
    // BLOQUE 7: Servicio de administración
    // 创建管理员设置服务
    // ========================================

    rcl_service_t admin_service =
        rcl_get_zero_initialized_service();

    rcl_service_options_t admin_options =
        rcl_service_get_default_options();

    if (rcl_service_init(
            &admin_service,
            &node,
            ROSIDL_GET_SRV_TYPE_SUPPORT(
                std_srvs, srv, SetBool),
            "/set_permission",
            &admin_options) != RCL_RET_OK)
    {
        fprintf(stderr,
                "Error al crear set_permission\n");

        result = EXIT_FAILURE;
        goto cleanup_permission_service;
    }

    printf("Servicio set_permission: ACTIVO\n");

    // ========================================
    // BLOQUE 8: Mensajes Request y Response
    // 初始化请求与响应
    // ========================================

    std_srvs__srv__Trigger_Request permission_request;

    if (!std_srvs__srv__Trigger_Request__init(
            &permission_request))
    {
        result = EXIT_FAILURE;
        goto cleanup_admin_service;
    }

    std_srvs__srv__Trigger_Response permission_response;

    if (!std_srvs__srv__Trigger_Response__init(
            &permission_response))
    {
        result = EXIT_FAILURE;
        goto cleanup_permission_request;
    }

    std_srvs__srv__SetBool_Request admin_request;

    if (!std_srvs__srv__SetBool_Request__init(
            &admin_request))
    {
        result = EXIT_FAILURE;
        goto cleanup_permission_response;
    }

    std_srvs__srv__SetBool_Response admin_response;

    if (!std_srvs__srv__SetBool_Response__init(
            &admin_response))
    {
        result = EXIT_FAILURE;
        goto cleanup_admin_request;
    }

    // ========================================
    // BLOQUE 9: Crear Wait Set
    // 创建等待集合
    // ========================================

    rcl_wait_set_t wait_set =
        rcl_get_zero_initialized_wait_set();

    if (rcl_wait_set_init(
            &wait_set,
            0,  // Suscriptores
            0,  // Guard conditions
            0,  // Temporizadores
            0,  // Clientes
            2,  // Servicios
            0,  // Eventos
            &context,
            allocator) != RCL_RET_OK)
    {
        fprintf(stderr, "Error al crear Wait Set\n");
        result = EXIT_FAILURE;
        goto cleanup_admin_response;
    }

    unsigned int request_count = 0;

    // ========================================
    // BLOQUE 10: Estado inicial
    // 初始状态
    // ========================================

    printf("\n================================\n");
    printf("GESTOR DE PERMISOS ACTIVO\n");
    printf("Nodo: /permission_manager\n");
    printf("Permiso inicial: DENEGADO\n");
    printf("Servicio: /movement_permission\n");
    printf("Administracion: /set_permission\n");
    printf("Esperando solicitudes...\n");
    printf("================================\n");

    // ========================================
    // BLOQUE 11: Bucle principal
    // 主循环
    // ========================================

    while (running && rcl_context_is_valid(&context))
    {
        size_t permission_index = 0;
        size_t admin_index = 0;

        if (rcl_wait_set_clear(&wait_set) != RCL_RET_OK ||
            rcl_wait_set_add_service(
                &wait_set,
                &permission_service,
                &permission_index) != RCL_RET_OK ||
            rcl_wait_set_add_service(
                &wait_set,
                &admin_service,
                &admin_index) != RCL_RET_OK)
        {
            result = EXIT_FAILURE;
            break;
        }

        rcl_ret_t ret =
            rcl_wait(&wait_set, WAIT_TIMEOUT_NS);

        if (!running)
            break;

        if (ret == RCL_RET_TIMEOUT)
            continue;

        if (ret != RCL_RET_OK)
        {
            fprintf(stderr, "Error en rcl_wait\n");
            result = EXIT_FAILURE;
            break;
        }

        // ====================================
        // 11.1 Procesar administración
        // 优先处理管理员设置
        // ====================================

        if (wait_set.services[admin_index] != NULL)
        {
            rmw_request_id_t request_header;

            ret = rcl_take_request(
                &admin_service,
                &request_header,
                &admin_request
            );

            if (ret == RCL_RET_OK)
            {
                movement_allowed = admin_request.data;

                admin_response.success = true;

                if (!rosidl_runtime_c__String__assign(
                        &admin_response.message,
                        movement_allowed
                        ? "Permiso habilitado"
                        : "Permiso deshabilitado"))
                {
                    result = EXIT_FAILURE;
                    break;
                }

                if (rcl_send_response(
                        &admin_service,
                        &request_header,
                        &admin_response) != RCL_RET_OK)
                {
                    fprintf(stderr,
                            "Error al enviar respuesta\n");

                    result = EXIT_FAILURE;
                    break;
                }

                printf("\n[ADMINISTRACION]\n");

                printf("Nuevo estado: %s\n",
                       movement_allowed
                       ? "PERMITIDO"
                       : "DENEGADO");
            }
            else if (ret != RCL_RET_SERVICE_TAKE_FAILED)
            {
                result = EXIT_FAILURE;
                break;
            }
        }

        // ====================================
        // 11.2 Procesar solicitud del robot
        // 处理机器人的许可申请
        // ====================================

        if (wait_set.services[permission_index] != NULL)
        {
            rmw_request_id_t request_header;

            ret = rcl_take_request(
                &permission_service,
                &request_header,
                &permission_request
            );

            if (ret == RCL_RET_OK)
            {
                request_count++;

                permission_response.success =
                    movement_allowed;

                if (!rosidl_runtime_c__String__assign(
                        &permission_response.message,
                        movement_allowed
                        ? "Movimiento autorizado"
                        : "Movimiento no autorizado"))
                {
                    result = EXIT_FAILURE;
                    break;
                }

                if (rcl_send_response(
                        &permission_service,
                        &request_header,
                        &permission_response) != RCL_RET_OK)
                {
                    fprintf(stderr,
                            "Error al enviar permiso\n");

                    result = EXIT_FAILURE;
                    break;
                }

                printf("\n[SOLICITUD %03u]\n",
                       request_count);

                printf("Permiso: %s\n",
                       movement_allowed
                       ? "CONCEDIDO"
                       : "DENEGADO");
            }
            else if (ret != RCL_RET_SERVICE_TAKE_FAILED)
            {
                result = EXIT_FAILURE;
                break;
            }
        }
    }

    // ========================================
    // BLOQUE 12: Liberación de recursos
    // 释放资源
    // ========================================

    printf("\nCerrando gestor de permisos...\n");

    if (rcl_wait_set_fini(&wait_set) != RCL_RET_OK)
        result = EXIT_FAILURE;

cleanup_admin_response:

    std_srvs__srv__SetBool_Response__fini(
        &admin_response
    );

cleanup_admin_request:

    std_srvs__srv__SetBool_Request__fini(
        &admin_request
    );

cleanup_permission_response:

    std_srvs__srv__Trigger_Response__fini(
        &permission_response
    );

cleanup_permission_request:

    std_srvs__srv__Trigger_Request__fini(
        &permission_request
    );

cleanup_admin_service:

    if (rcl_service_fini(
            &admin_service, &node) != RCL_RET_OK)
        result = EXIT_FAILURE;

cleanup_permission_service:

    if (rcl_service_fini(
            &permission_service, &node) != RCL_RET_OK)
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

    if (result == EXIT_SUCCESS)
        printf("Gestor finalizado correctamente\n");
    else
        fprintf(stderr, "Gestor finalizado con errores\n");

    return result;
}
