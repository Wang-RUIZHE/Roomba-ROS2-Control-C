"""Teleop de teclado para la Roomba.

Publica:
  /diff_drive_controller/cmd_vel      geometry_msgs/TwistStamped  (moverse)
  /side_brush_controller/commands     std_msgs/Float64MultiArray  (barrer)

Parámetros (ros2 run ... --ros-args -p nombre:=valor):
  linear_speed   velocidad lineal en m/s       (0.3)
  angular_speed  velocidad angular en rad/s    (1.5)
  brush_speed    velocidad del cepillo, rad/s  (12.0)
"""

import select
import sys
import termios
import tty

import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray


HELP = """
Control de la Roomba
---------------------------
        q    w    e
        a    s    d
             x

  w/x : adelante / atrás
  a/d : girar a la izquierda / derecha
  q/e : avanzar girando
  s o espacio : parar

  b : encender / apagar el cepillo (barrer)

  CTRL-C para salir
"""


MOVE_KEYS = {
    'w': (1, 0),
    'x': (-1, 0),
    'a': (0, 1),
    'd': (0, -1),
    'q': (1, 1),
    'e': (1, -1),
    's': (0, 0),
    ' ': (0, 0),
}


class TeleopKeyboard(Node):

    def __init__(self):
        super().__init__('roomba_teleop_keyboard')

        self.linear_speed = self.declare_parameter(
            'linear_speed', 0.3
        ).value

        self.angular_speed = self.declare_parameter(
            'angular_speed', 1.5
        ).value

        self.brush_speed = self.declare_parameter(
            'brush_speed', 12.0
        ).value

        # ======================= TODO 12 =======================
        # Publisher para mover el robot.
        #   - El diff_drive_controller escucha en
        #     /<nombre_controlador>/cmd_vel
        #   - En Jazzy el tipo es TwistStamped.
        #
        # TODO 12：
        # 创建机器人速度指令 Publisher。
        # 使用 TwistStamped，把机器人的线速度和角速度
        # 发送到 diff_drive_controller。
        self.cmd_vel_pub = self.create_publisher(
            TwistStamped,
            '/diff_drive_controller/cmd_vel',
            10
        )

        # ======================= TODO 13 =======================
        # Publisher para el cepillo.
        #   - Un JointGroupVelocityController escucha en
        #     /<nombre_controlador>/commands
        #   - El tipo es Float64MultiArray.
        #
        # TODO 13：
        # 创建侧边刷速度 Publisher。
        # 使用 Float64MultiArray，把侧边刷的速度
        # 发送给 side_brush_controller。
        self.brush_pub = self.create_publisher(
            Float64MultiArray,
            '/side_brush_controller/commands',
            10
        )

        self.linear = 0.0
        self.angular = 0.0
        self.brushing = False

    def handle_key(self, key):

        # 处理机器人移动按键。
        if key in MOVE_KEYS:
            lin, ang = MOVE_KEYS[key]

            self.linear = lin * self.linear_speed
            self.angular = ang * self.angular_speed

        # ======================= TODO 14 =======================
        # Tecla B: encender / apagar el cepillo.
        #
        # TODO 14：
        # 如果按下 b 或 B，就切换侧边刷状态。
        # False -> True：打开刷子
        # True -> False：关闭刷子
        # 状态改变后立即发布新的刷子速度。
        if key in ('b', 'B'):
            self.brushing = not self.brushing
            self.publish_brush()

    def publish_cmd_vel(self):

        msg = TwistStamped()

        # Dejamos header.stamp a 0 A PROPÓSITO:
        # el controlador vive en el tiempo de Gazebo (/clock)
        # y este nodo en el del PC.
        #
        # Con stamp = 0 el controlador puede asignar correctamente
        # el tiempo cuando recibe el mensaje.

        msg.header.frame_id = 'base_footprint'

        # 速度：
        # linear.x  -> 前进 / 后退速度
        # angular.z -> 左转 / 右转角速度
        msg.twist.linear.x = self.linear
        msg.twist.angular.z = self.angular

        # 发布速度指令。
        self.cmd_vel_pub.publish(msg)

    def publish_brush(self):

        msg = Float64MultiArray()

        # ======================= TODO 15 =======================
        # msg.data es una LISTA con una velocidad (rad/s)
        # por cada joint del controlador.
        #
        # TODO 15：
        # brushing=True  -> 发送 brush_speed，刷子旋转
        # brushing=False -> 发送 0.0，刷子停止
        #
        # 当前控制器只有一个 side_brush_joint，
        # 所以列表中只需要一个速度值。
        msg.data = [
            self.brush_speed if self.brushing else 0.0
        ]

        self.brush_pub.publish(msg)

    def status(self):

        brush = 'BARRIENDO' if self.brushing else 'apagado'

        return (
            f'\rlineal {self.linear:+.2f} m/s | '
            f'angular {self.angular:+.2f} rad/s '
            f'| cepillo: {brush:<10}'
        )


def read_key(timeout):
    """Devuelve la tecla pulsada o '' si no se pulsa nada en `timeout` s."""

    ready, _, _ = select.select(
        [sys.stdin],
        [],
        [],
        timeout
    )

    return sys.stdin.read(1) if ready else ''


def main():

    rclpy.init()

    node = TeleopKeyboard()

    old_settings = termios.tcgetattr(sys.stdin)

    print(HELP)

    try:

        # cbreak:
        # las teclas llegan una a una,
        # sin tener que pulsar Enter.
        tty.setcbreak(sys.stdin.fileno())

        while rclpy.ok():

            key = read_key(0.1)

            # CTRL-C
            if key == '\x03':
                break

            node.handle_key(key)

            # Publicamos cmd_vel aproximadamente 10 veces por segundo.
            #
            # Si diff_drive_controller deja de recibir mensajes
            # durante cmd_vel_timeout, detiene el robot por seguridad.
            node.publish_cmd_vel()

            print(
                node.status(),
                end='',
                flush=True
            )

    except KeyboardInterrupt:
        pass

    finally:

        # Al salir:
        # robot parado
        # cepillo apagado
        # terminal restaurado

        node.linear = 0.0
        node.angular = 0.0
        node.brushing = False

        node.publish_cmd_vel()
        node.publish_brush()

        termios.tcsetattr(
            sys.stdin,
            termios.TCSADRAIN,
            old_settings
        )

        print()

        node.destroy_node()

        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
