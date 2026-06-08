import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster


def normalize_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_to_quaternion(yaw: float):
    half = yaw / 2.0
    return (0.0, 0.0, math.sin(half), math.cos(half))


class OdomNode(Node):
    """
    Nodo de odometria diferencial.

    Suscribe a /joint_states (sensor_msgs/JointState) que publica el TurtleBot3
    en simulacion. Cada mensaje tiene la posicion angular acumulada de cada
    rueda en radianes. El nodo calcula la diferencia entre lecturas sucesivas,
    aplica la cinematica diferencial y actualiza la pose (x, y, theta).

    Pose inicial = (0, 0, 0): la primera posicion del robot es el origen del
    frame 'odom'.
    """

    def __init__(self):
        super().__init__('odom_node')

        # TurtleBot3 Burger: R=0.033m, L=0.160m
        # TurtleBot3 Waffle: R=0.033m, L=0.287m
        # TurtleBot4:        R=0.0508m, L=0.339m
        self.declare_parameter('wheel_radius', 0.033)
        self.declare_parameter('wheel_separation', 0.160)

        self.declare_parameter('left_wheel_joint', 'wheel_left_joint')
        self.declare_parameter('right_wheel_joint', 'wheel_right_joint')

        self.declare_parameter('odom_frame', 'my_odom')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('publish_tf', True)

        self.R = float(self.get_parameter('wheel_radius').value)
        self.L = float(self.get_parameter('wheel_separation').value)
        self.left_joint = self.get_parameter('left_wheel_joint').value
        self.right_joint = self.get_parameter('right_wheel_joint').value
        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.do_publish_tf = bool(self.get_parameter('publish_tf').value)

        # Pose inicial = (0, 0, 0): origen del frame 'odom'
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0

        # La primera lectura de /joint_states establece la referencia.
        # No computamos odometria en ese paso porque no hay lectura anterior
        # con la que calcular el delta.
        self.first_reading = True
        self.last_left_angle = 0.0    # phi_l del paso anterior (rad)
        self.last_right_angle = 0.0   # phi_r del paso anterior (rad)
        self.last_time = None          # timestamp del paso anterior

        self.odom_pub = self.create_publisher(Odometry, 'my_odom', 10)
        self.tf_broadcaster = TransformBroadcaster(self) # publicatransformaciones en /tf

        # QoS por defecto (reliable, depth=10) funciona con TurtleBot3 Gazebo.
        # Para el TurtleBot4 real con wheel_ticks usabamos BEST_EFFORT.
        self.create_subscription(JointState, 'joint_states', self.on_joint_states, 10)

        self.get_logger().info(
            f'OdomNode listo | R={self.R}m L={self.L}m '
            f'joints=[{self.left_joint}, {self.right_joint}]'
        )


    def on_joint_states(self, msg: JointState):
        """
        Callback de /joint_states. Se ejecuta cada vez que el simulador
        publica la posicion de los joints.

        Paso a paso:
        1. Extrae phi_l y phi_r (angulos acumulados en rad)
        2. Calcula Dphi_l, Dphi_r (variacion desde la lectura anterior)
        3. Aplica las formulas
        4. Publica /odom y TF

        Por que usar angulos acumulados y no angulos absolutos:
        El simulador publica posicion acumulada (puede superar 2*pi).
        La diferencia entre dos lecturas consecutivas es directamente el
        Dphi que necesitamos. 
        """
        # Verificar que el mensaje tiene los joints que necesitamos
        if self.left_joint not in msg.name or self.right_joint not in msg.name:
            return

        left_idx = msg.name.index(self.left_joint)
        right_idx = msg.name.index(self.right_joint)

        left_angle = msg.position[left_idx]    # phi_l acumulado (rad)
        right_angle = msg.position[right_idx]  # phi_r acumulado (rad)
        current_time = rclpy.time.Time.from_msg(msg.header.stamp)

        if self.first_reading:
            self.first_reading = False
            self.last_left_angle = left_angle
            self.last_right_angle = right_angle
            self.last_time = current_time
            return

        dt = (current_time - self.last_time).nanoseconds / 1e9
        if dt <= 0.0:
            return

        d_phi_left = left_angle - self.last_left_angle
        d_phi_right = right_angle - self.last_right_angle


        d_s_left = self.R * d_phi_left
        d_s_right = self.R * d_phi_right

        d_s = (d_s_right + d_s_left) / 2.0
        d_theta = (d_s_right - d_s_left) / self.L

        self.x += d_s * math.cos(self.theta + d_theta / 2.0)
        self.y += d_s * math.sin(self.theta + d_theta / 2.0)
        self.theta = normalize_angle(self.theta + d_theta)

        # Velocidades en el frame del robot (para el mensaje Odometry)
        vx = d_s / dt # velocidad lineal hacia adelante (eje x del robot)
        wz = d_theta / dt # velocidad angular alrededor del eje Z

        # Actualizar referencia para el proximo paso
        self.last_left_angle = left_angle
        self.last_right_angle = right_angle
        self.last_time = current_time

        self._publish_odom(current_time, vx, wz)
        if self.do_publish_tf:
            self._publish_tf(current_time)


    def _publish_odom(self, current_time, vx: float, wz: float):
        """
        Construye y publica el mensaje nav_msgs/Odometry.

        El mensaje tiene dos partes:
        - pose: posicion (x, y, z=0) y orientacion como quaternion
        - twist: velocidades lineales y angulares en el frame del robot

        Las velocidades se expresan en el frame del robot (base_link), no en
        el frame de odometria, por eso vx es velocidad frontal y no del mundo.
        """
        msg = Odometry()
        msg.header.stamp = current_time.to_msg()
        msg.header.frame_id = self.odom_frame      
        msg.child_frame_id = self.base_frame        

        # Posicion
        msg.pose.pose.position.x = self.x
        msg.pose.pose.position.y = self.y
        msg.pose.pose.position.z = 0.0

        # Orientacion como quaternion 
        qx, qy, qz, qw = yaw_to_quaternion(self.theta)
        msg.pose.pose.orientation.x = qx
        msg.pose.pose.orientation.y = qy
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw

        # Velocidades en el frame del robot 
        msg.twist.twist.linear.x = vx
        msg.twist.twist.angular.z = wz

        self.odom_pub.publish(msg)

    def _publish_tf(self, current_time):
        """
        Publica la transformacion TF: odom -> base_link

        Esta TF es necesaria para que rviz2 y el navigation stack sepan
        donde esta el robot en el espacio. La publica en el topico /tf
        via TransformBroadcaster (transformacion dinamica, no estatica,
        porque cambia en cada paso de odometria).

        La transformacion codifica la misma informacion que el mensaje
        Odometry pero en el formato estandar del arbol de TF de ROS2.
        """
        tf_msg = TransformStamped()
        tf_msg.header.stamp = current_time.to_msg()
        tf_msg.header.frame_id = self.odom_frame    # frame padre
        tf_msg.child_frame_id = self.base_frame      # frame hijo

        tf_msg.transform.translation.x = self.x
        tf_msg.transform.translation.y = self.y
        tf_msg.transform.translation.z = 0.0

        qx, qy, qz, qw = yaw_to_quaternion(self.theta)
        tf_msg.transform.rotation.x = qx
        tf_msg.transform.rotation.y = qy
        tf_msg.transform.rotation.z = qz
        tf_msg.transform.rotation.w = qw

        self.tf_broadcaster.sendTransform(tf_msg)


def main(args=None):
    rclpy.init(args=args)
    node = OdomNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()


"""
cd /home/delfina/Documents/robotica_avanzada
colcon build --packages-select tp1_ra
source install/setup.bash
Paso 2 — Lanzar Gazebo con TurtleBot3
En una terminal nueva:

export TURTLEBOT3_MODEL=burger
source /opt/ros/humble/setup.bash
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py

Correr nodo de odometría
En otra terminal nueva:
source install/setup.bash
ros2 run tp1_ra odom_node

Mover el robot
En otra terminal nueva:
source /opt/ros/humble/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
"""