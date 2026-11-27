#include <SDL2/SDL.h>
#include <ft2build.h>
#include FT_FREETYPE_H

#include <rcl/rcl.h>
#include <std_msgs/msg/string.h>
#include <std_msgs/msg/bool.h>
#include <rosidl_runtime_c/string_functions.h>

#include <stdio.h>
#include <stdbool.h>
#include <string.h>

/* ==================================================
 * 1. Configuracion general - 基本配置
 * ================================================== */

#define WIDTH 800
#define HEIGHT 700
#define BUTTON_COUNT 6

#define FONT_PATH \
    "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"

static const SDL_Color WHITE = {240, 245, 255, 255};
static const SDL_Color BLUE = {56, 189, 248, 255};
static const SDL_Color GRAY = {148, 163, 184, 255};
static const SDL_Color DARK = {15, 23, 42, 255};

/* ==================================================
 * 2. Estructura de botones - 按钮结构
 * ================================================== */

typedef struct
{
    SDL_Rect rect;
    const char *label;
    const char *detail;
    const char *command;
    bool emergency;

} Button;

static Button buttons[BUTTON_COUNT] =
{
    {{300, 180, 200, 90},
     "ADELANTE", "1 m", "adelante", false},

    {{70, 290, 200, 90},
     "IZQUIERDA", "360 deg", "izquierda", false},

    {{530, 290, 200, 90},
     "DERECHA", "360 deg", "derecha", false},

    {{300, 400, 200, 90},
     "ATRAS", "1 m", "atras", false},

    {{150, 520, 500, 70},
     "PARADA DE EMERGENCIA", "", "", true},

    {{310, 290, 180, 90},
     "STOP", "Parar", "stop", false}
};

/* ==================================================
 * 3. Variables ROS2 - ROS2变量
 * ================================================== */

static rcl_publisher_t voice_pub;
static rcl_publisher_t emergency_pub;

static bool emergency_active = false;

static char status_text[128] = "Sistema preparado";

/* ==================================================
 * 4. Dibujar texto - 绘制文字
 * ================================================== */

static void draw_text(
    SDL_Renderer *renderer,
    FT_Face face,
    const char *text,
    int center_x,
    int center_y,
    int size,
    SDL_Color color)
{
    if (FT_Set_Pixel_Sizes(face, 0, size) != 0)
        return;

    int text_width = 0;

    /* Calcular anchura del texto */

    for (const char *p = text; *p; p++)
    {
        if (FT_Load_Char(
                face,
                (unsigned char)*p,
                FT_LOAD_RENDER) == 0)
        {
            text_width += face->glyph->advance.x >> 6;
        }
    }

    int x = center_x - text_width / 2;

    int baseline = center_y +
        (int)((face->size->metrics.ascender +
               face->size->metrics.descender) >> 7);

    SDL_SetRenderDrawBlendMode(
        renderer, SDL_BLENDMODE_BLEND
    );

    /* Dibujar cada caracter */

    for (const char *p = text; *p; p++)
    {
        if (FT_Load_Char(
                face,
                (unsigned char)*p,
                FT_LOAD_RENDER) != 0)
            continue;

        FT_GlyphSlot glyph = face->glyph;
        FT_Bitmap *bitmap = &glyph->bitmap;

        if (bitmap->pixel_mode == FT_PIXEL_MODE_GRAY)
        {
            for (unsigned int row = 0;
                 row < bitmap->rows; row++)
            {
                for (unsigned int col = 0;
                     col < bitmap->width; col++)
                {
                    int pitch = bitmap->pitch;

                    unsigned char *line =
                        pitch >= 0
                        ? bitmap->buffer + row * pitch
                        : bitmap->buffer +
                          (bitmap->rows - 1 - row) *
                          (-pitch);

                    unsigned char alpha = line[col];

                    if (alpha == 0)
                        continue;

                    SDL_SetRenderDrawColor(
                        renderer,
                        color.r,
                        color.g,
                        color.b,
                        alpha
                    );

                    SDL_RenderDrawPoint(
                        renderer,
                        x + glyph->bitmap_left + col,
                        baseline -
                        glyph->bitmap_top + row
                    );
                }
            }
        }

        x += glyph->advance.x >> 6;
    }
}

/* ==================================================
 * 5. Publicar comandos - 发布运动及停止指令
 * ================================================== */

static void publish_command(const char *command)
{
    if (emergency_active)
    {
        snprintf(
            status_text,
            sizeof(status_text),
            "Bloqueado por emergencia local"
        );

        return;
    }

    std_msgs__msg__String msg;

    if (!std_msgs__msg__String__init(&msg))
        return;

    if (!rosidl_runtime_c__String__assign(
            &msg.data, command))
    {
        std_msgs__msg__String__fini(&msg);
        return;
    }

    size_t subscribers = 0;

    if (rcl_publisher_get_subscription_count(
            &voice_pub, &subscribers) != RCL_RET_OK ||
        subscribers == 0)
    {
        snprintf(
            status_text,
            sizeof(status_text),
            "Robot Control no conectado"
        );

        std_msgs__msg__String__fini(&msg);
        return;
    }

    if (rcl_publish(
            &voice_pub, &msg, NULL) == RCL_RET_OK)
    {
        if (strcmp(command, "stop") == 0)
        {
            snprintf(
                status_text,
                sizeof(status_text),
                "Orden STOP publicada"
            );
        }
        else
        {
            snprintf(
                status_text,
                sizeof(status_text),
                "Comando publicado: %s", command
            );
        }

        printf("[HMI] Comando: %s\n", command);
    }
    else
    {
        snprintf(
            status_text,
            sizeof(status_text),
            "Error de publicacion"
        );
    }

    std_msgs__msg__String__fini(&msg);
}

/* ==================================================
 * 6. Parada de emergencia - 紧急制动
 * ================================================== */

static void publish_emergency(bool active)
{
    std_msgs__msg__Bool msg;

    if (!std_msgs__msg__Bool__init(&msg))
        return;

    msg.data = active;

    /* Bloqueo local inmediato */

    if (active)
        emergency_active = true;

    size_t subscribers = 0;

    bool connected =
        rcl_publisher_get_subscription_count(
            &emergency_pub,
            &subscribers) == RCL_RET_OK &&
        subscribers > 0;

    if (!connected && !active)
    {
        snprintf(
            status_text,
            sizeof(status_text),
            "Rearme no enviado: sin conexion"
        );

        std_msgs__msg__Bool__fini(&msg);
        return;
    }

    rcl_ret_t result = rcl_publish(
        &emergency_pub, &msg, NULL
    );

    if (result == RCL_RET_OK && connected)
    {
        emergency_active = active;

        snprintf(
            status_text,
            sizeof(status_text),
            active
            ? "Orden de emergencia publicada"
            : "Orden de rearme publicada"
        );

        printf(
            "[HMI] Emergencia: %s\n",
            active ? "TRUE" : "FALSE"
        );
    }
    else
    {
        snprintf(
            status_text,
            sizeof(status_text),
            "Emergencia sin confirmacion de entrega"
        );
    }

    std_msgs__msg__Bool__fini(&msg);
}

/* ==================================================
 * 7. Dibujar botones - 绘制六个按钮
 * ================================================== */

static void draw_button(
    SDL_Renderer *renderer,
    FT_Face face,
    Button *button,
    int mouse_x,
    int mouse_y)
{
    SDL_Point mouse = {mouse_x, mouse_y};

    bool hover = SDL_PointInRect(
        &mouse, &button->rect
    );

    bool is_stop =
        strcmp(button->command, "stop") == 0;

    SDL_Color text_color = WHITE;

    /* Boton rojo de emergencia */

    if (button->emergency)
    {
        if (emergency_active)
            SDL_SetRenderDrawColor(
                renderer, 234, 88, 12, 255
            );
        else if (hover)
            SDL_SetRenderDrawColor(
                renderer, 239, 68, 68, 255
            );
        else
            SDL_SetRenderDrawColor(
                renderer, 185, 28, 28, 255
            );
    }

    /* Boton amarillo STOP */

    else if (is_stop)
    {
        if (emergency_active)
        {
            SDL_SetRenderDrawColor(
                renderer, 51, 65, 85, 255
            );
        }
        else
        {
            if (hover)
                SDL_SetRenderDrawColor(
                    renderer, 253, 224, 71, 255
                );
            else
                SDL_SetRenderDrawColor(
                    renderer, 234, 179, 8, 255
                );

            text_color = DARK;
        }
    }

    /* Botones azules de movimiento */

    else
    {
        if (emergency_active)
            SDL_SetRenderDrawColor(
                renderer, 51, 65, 85, 255
            );
        else if (hover)
            SDL_SetRenderDrawColor(
                renderer, 37, 99, 235, 255
            );
        else
            SDL_SetRenderDrawColor(
                renderer, 30, 58, 138, 255
            );
    }

    SDL_RenderFillRect(renderer, &button->rect);

    /* Borde del boton */

    SDL_SetRenderDrawColor(
        renderer, 100, 116, 139, 255
    );

    SDL_RenderDrawRect(renderer, &button->rect);

    int cx = button->rect.x + button->rect.w / 2;
    int cy = button->rect.y + button->rect.h / 2;

    /* Texto del boton */

    if (button->emergency)
    {
        draw_text(
            renderer, face,
            button->label,
            cx, cy, 25, WHITE
        );
    }
    else
    {
        draw_text(
            renderer, face,
            button->label,
            cx, cy - 13, 23, text_color
        );

        draw_text(
            renderer, face,
            button->detail,
            cx, cy + 17, 18,
            is_stop ? text_color : BLUE
        );
    }
}

/* ==================================================
 * 8. Interfaz grafica - 图形界面
 * ================================================== */

static void draw_interface(
    SDL_Renderer *renderer,
    FT_Face face)
{
    int mouse_x, mouse_y;

    SDL_GetMouseState(&mouse_x, &mouse_y);

    /* Fondo */

    SDL_SetRenderDrawColor(
        renderer, 15, 23, 42, 255
    );

    SDL_RenderClear(renderer);

    /* Cabecera */

    draw_text(
        renderer, face,
        "UPV  |  TARS ROBOTICS",
        400, 38, 32, BLUE
    );

    draw_text(
        renderer, face,
        "ROOMBA CONTROL SYSTEM",
        400, 85, 27, WHITE
    );

    draw_text(
        renderer, face,
        "WANG RUIZHE",
        400, 125, 23, GRAY
    );

    /* Linea separadora */

    SDL_SetRenderDrawColor(
        renderer, 51, 65, 85, 255
    );

    SDL_RenderDrawLine(
        renderer, 40, 155, 760, 155
    );

    /* Dibujar los seis botones */

    for (int i = 0; i < BUTTON_COUNT; i++)
    {
        draw_button(
            renderer,
            face,
            &buttons[i],
            mouse_x,
            mouse_y
        );
    }

    /* Estado local */

    draw_text(
        renderer, face,
        status_text,
        400, 615, 17,
        emergency_active
        ? (SDL_Color){251, 146, 60, 255}
        : BLUE
    );

    draw_text(
        renderer, face,
        "R: Rearmar emergencia",
        400, 642, 15, GRAY
    );

    draw_text(
        renderer, face,
        "ROS2 JAZZY  |  C  |  SDL2  |  2026",
        400, 675, 16, GRAY
    );

    SDL_RenderPresent(renderer);
}

/* ==================================================
 * 9. Programa principal - 主程序
 * ================================================== */

int main(int argc, char **argv)
{
    int exit_code = 1;

    bool options_ready = false;
    bool context_ready = false;
    bool node_ready = false;
    bool voice_ready = false;
    bool emergency_ready = false;
    bool sdl_ready = false;
    bool ft_ready = false;
    bool face_ready = false;

    SDL_Window *window = NULL;
    SDL_Renderer *renderer = NULL;

    FT_Library ft;
    FT_Face face;

    /* Inicializar ROS2 */

    rcl_allocator_t allocator =
        rcl_get_default_allocator();

    rcl_init_options_t init_options =
        rcl_get_zero_initialized_init_options();

    rcl_context_t context =
        rcl_get_zero_initialized_context();

    rcl_node_t node =
        rcl_get_zero_initialized_node();

    voice_pub =
        rcl_get_zero_initialized_publisher();

    emergency_pub =
        rcl_get_zero_initialized_publisher();

    if (rcl_init_options_init(
            &init_options, allocator) != RCL_RET_OK)
        goto cleanup;

    options_ready = true;

    if (rcl_init(
            argc, argv,
            &init_options,
            &context) != RCL_RET_OK)
        goto cleanup;

    context_ready = true;

    rcl_node_options_t node_options =
        rcl_node_get_default_options();

    if (rcl_node_init(
            &node,
            "hmi",
            "",
            &context,
            &node_options) != RCL_RET_OK)
        goto cleanup;

    node_ready = true;

    /* Publisher de movimiento y STOP */

    rcl_publisher_options_t pub_options =
        rcl_publisher_get_default_options();

    pub_options.qos.depth = 1;

    if (rcl_publisher_init(
            &voice_pub,
            &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(
                std_msgs, msg, String),
            "/voice_command",
            &pub_options) != RCL_RET_OK)
        goto cleanup;

    voice_ready = true;

    /* Publisher de emergencia */

    pub_options.qos.depth = 10;

    if (rcl_publisher_init(
            &emergency_pub,
            &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(
                std_msgs, msg, Bool),
            "/emergency_stop",
            &pub_options) != RCL_RET_OK)
        goto cleanup;

    emergency_ready = true;

    /* Inicializar SDL2 */

    if (SDL_Init(SDL_INIT_VIDEO) != 0)
        goto cleanup;

    sdl_ready = true;

    window = SDL_CreateWindow(
        "UPV | TARS ROBOTICS | WANG RUIZHE",
        SDL_WINDOWPOS_CENTERED,
        SDL_WINDOWPOS_CENTERED,
        WIDTH,
        HEIGHT,
        SDL_WINDOW_SHOWN
    );

    if (!window)
        goto cleanup;

    renderer = SDL_CreateRenderer(
        window, -1,
        SDL_RENDERER_ACCELERATED
    );

    if (!renderer)
    {
        renderer = SDL_CreateRenderer(
            window, -1,
            SDL_RENDERER_SOFTWARE
        );
    }

    if (!renderer)
        goto cleanup;

    /* Inicializar FreeType */

    if (FT_Init_FreeType(&ft) != 0)
        goto cleanup;

    ft_ready = true;

    if (FT_New_Face(
            ft, FONT_PATH, 0, &face) != 0)
        goto cleanup;

    face_ready = true;

    printf("[HMI] Sistema iniciado\n");
    printf("[HMI] Seis botones disponibles\n");

    bool running = true;
    SDL_Event event;

    /* Bucle principal */

    while (running)
    {
        while (SDL_PollEvent(&event))
        {
            if (event.type == SDL_QUIT)
            {
                running = false;
                break;
            }

            /* Rearme mediante teclado R */

            if (event.type == SDL_KEYDOWN &&
                event.key.repeat == 0 &&
                event.key.keysym.sym == SDLK_r &&
                emergency_active)
            {
                const SDL_MessageBoxButtonData choices[] =
                {
                    {
                        SDL_MESSAGEBOX_BUTTON_ESCAPEKEY_DEFAULT,
                        0, "Cancelar"
                    },
                    {0, 1, "Rearmar"}
                };

                const SDL_MessageBoxData dialog =
                {
                    SDL_MESSAGEBOX_WARNING,
                    window,
                    "Confirmar rearme",
                    "Desea liberar la emergencia?",
                    2,
                    choices,
                    NULL
                };

                int selected = 0;

                if (SDL_ShowMessageBox(
                        &dialog, &selected) == 0 &&
                    selected == 1)
                {
                    publish_emergency(false);
                }
            }

            /* Detectar clic del raton */

            if (event.type == SDL_MOUSEBUTTONDOWN &&
                event.button.button == SDL_BUTTON_LEFT)
            {
                SDL_Point click =
                {
                    event.button.x,
                    event.button.y
                };

                for (int i = 0; i < BUTTON_COUNT; i++)
                {
                    if (SDL_PointInRect(
                            &click, &buttons[i].rect))
                    {
                        if (buttons[i].emergency)
                        {
                            publish_emergency(true);
                        }
                        else
                        {
                            publish_command(
                                buttons[i].command
                            );
                        }

                        break;
                    }
                }
            }
        }

        if (!running)
            break;

        draw_interface(renderer, face);

        SDL_Delay(33);
    }

    exit_code = 0;

    /* ==================================================
     * 10. Liberar recursos - 释放资源
     * ================================================== */

cleanup:

    if (exit_code != 0)
        fprintf(stderr, "[HMI] Error de inicializacion\n");

    if (face_ready)
        FT_Done_Face(face);

    if (ft_ready)
        FT_Done_FreeType(ft);

    if (renderer)
        SDL_DestroyRenderer(renderer);

    if (window)
        SDL_DestroyWindow(window);

    if (sdl_ready)
        SDL_Quit();

    if (emergency_ready)
    {
        if (rcl_publisher_fini(
                &emergency_pub, &node) != RCL_RET_OK)
            fprintf(stderr, "Error emergency fini\n");
    }

    if (voice_ready)
    {
        if (rcl_publisher_fini(
                &voice_pub, &node) != RCL_RET_OK)
            fprintf(stderr, "Error voice fini\n");
    }

    if (node_ready)
    {
        if (rcl_node_fini(&node) != RCL_RET_OK)
            fprintf(stderr, "Error node fini\n");
    }

    if (context_ready)
    {
        if (rcl_shutdown(&context) != RCL_RET_OK)
            fprintf(stderr, "Error shutdown\n");

        if (rcl_context_fini(&context) != RCL_RET_OK)
            fprintf(stderr, "Error context fini\n");
    }

    if (options_ready)
    {
        if (rcl_init_options_fini(
                &init_options) != RCL_RET_OK)
            fprintf(stderr, "Error options fini\n");
    }

    return exit_code;
}
