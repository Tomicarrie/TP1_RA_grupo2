
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from nav_msgs.msg import Odometry, OccupancyGrid
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Pose, TransformStamped
from tf2_ros import StaticTransformBroadcaster


class MappingNode(Node):
    """
    Nodo de mapeo por grilla de ocupacion.

    Mantiene un mapa 2D en memoria (lista plana de enteros) y lo actualiza
    con cada scan del LiDAR usando el algoritmo de Bresenham. El mapa se
    publica periodicamente como OccupancyGrid en el frame 'map'.
    """

    def __init__(self):
        super().__init__('mapping_node')
        self.declare_parameter('map_resolution', 0.05)   # metros por celda
        self.declare_parameter('map_width', 400)         # celdas en X (20m a 0.05m/celda)
        self.declare_parameter('map_height', 400)        # celdas en Y
        # El origen es la esquina inferior-izquierda del mapa en coordenadas mundo.
        # Con -10,-10 el robot que arranca en (0,0) queda en el centro del mapa.
        self.declare_parameter('map_origin_x', -10.0)
        self.declare_parameter('map_origin_y', -10.0)

        self.declare_parameter('odom_topic', 'my_odom')
        self.declare_parameter('scan_topic', 'scan')
        self.declare_parameter('map_publish_rate', 1.0) # Hz
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('odom_frame', 'my_odom')

        self.resolution = float(self.get_parameter('map_resolution').value)
        self.width = int(self.get_parameter('map_width').value)
        self.height = int(self.get_parameter('map_height').value)
        self.origin_x = float(self.get_parameter('map_origin_x').value)
        self.origin_y = float(self.get_parameter('map_origin_y').value)
        self.map_frame = self.get_parameter('map_frame').value
        self.odom_frame = self.get_parameter('odom_frame').value
        odom_topic = self.get_parameter('odom_topic').value
        scan_topic = self.get_parameter('scan_topic').value
        rate = float(self.get_parameter('map_publish_rate').value)


        # Inicializadamos grilla en -1 (desconocido)
        self.grid = [-1] * (self.width * self.height)


        # Pose actual del robot (se actualiza por /odom)
        self.robot_x = 0.0
        self.robot_y = 0.0
        self.robot_theta = 0.0
        self.odom_received = False  # para no procesar scans sin pose

    
        self.map_pub = self.create_publisher(OccupancyGrid, 'map', 10)

        _sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        self.create_subscription(Odometry, odom_topic, self.on_odom, _sensor_qos)
        self.create_subscription(LaserScan, scan_topic, self.on_scan, _sensor_qos)

        # TF estatica map --> odom, se publica una sola vez xq no cambia 
        self.static_tf_broadcaster = StaticTransformBroadcaster(self)
        self._publish_static_tf()

        # Timer para publicar el mapa
        self.create_timer(1.0 / rate, self.publish_map)

        area_x = self.width * self.resolution
        area_y = self.height * self.resolution
        self.get_logger().info(
            f'MappingNode listo | mapa {self.width}x{self.height} celdas '
            f'({area_x:.1f}x{area_y:.1f}m) @ {self.resolution}m/celda'
        )


    def _publish_static_tf(self):
        """
        Publica la TF estatica map --> odom .

        Asumimos que el robot arranca en el origen del mapa (0,0) con orientacion 0,
        por lo que la transformacion es la identidad (sin traslacion ni rotacion).
        Se publica en /tf_static 

        """
        tf_msg = TransformStamped()
        tf_msg.header.stamp = self.get_clock().now().to_msg()
        tf_msg.header.frame_id = self.map_frame
        tf_msg.child_frame_id = self.odom_frame
        # Transformacion identidad: map y odom coinciden al inicio
        tf_msg.transform.translation.x = 0.0
        tf_msg.transform.translation.y = 0.0
        tf_msg.transform.translation.z = 0.0
        tf_msg.transform.rotation.x = 0.0
        tf_msg.transform.rotation.y = 0.0
        tf_msg.transform.rotation.z = 0.0
        tf_msg.transform.rotation.w = 1.0
        self.static_tf_broadcaster.sendTransform(tf_msg)


    def on_odom(self, msg: Odometry):
        """
        Actualiza la pose del robot a partir del mensaje de odometria.
        """
        self.robot_x = msg.pose.pose.position.x
        self.robot_y = msg.pose.pose.position.y

        q = msg.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.robot_theta = math.atan2(siny_cosp, cosy_cosp)

        self.odom_received = True


    def on_scan(self, msg: LaserScan):
        """
        Procesa un scan del LiDAR y actualiza la grilla de ocupacion.

        Por cada rayo del scan:
        1. Calcula el angulo global del rayo (angulo LiDAR + orientacion robot)
        2. Calcula el punto final en coordenadas mundo
        3. Convierte posiciones a celdas de la grilla
        4. Aplica Bresenham para obtener todas las celdas del rayo
        5. Marca celdas libres y celdas ocupadas segun corresponda

        Asumimos que el LiDAR esta en el mismo punto que el centro del robot.
        """
        if not self.odom_received:
            return

        # Convertir posicion del robot a celda de la grilla
        rx, ry = self._world_to_grid(self.robot_x, self.robot_y)

        for i, r in enumerate(msg.ranges):
            # Angulo del rayo en el frame global (theta_robot + angulo_lidar)
            ray_angle = self.robot_theta + msg.angle_min + i * msg.angle_increment

            # Decidir si la medicion es valida (dentro del rango del sensor)
            valid = msg.range_min <= r <= msg.range_max

            # Si no es valido (inf o nan), usar range_max para marcar espacio libre
            ray_len = r if valid else msg.range_max

            # Punto final del rayo en coordenadas mundo
            end_x = self.robot_x + ray_len * math.cos(ray_angle)
            end_y = self.robot_y + ray_len * math.sin(ray_angle)
            ex, ey = self._world_to_grid(end_x, end_y)

            # Raycasting con Bresenham 
            cells = self._bresenham(rx, ry, ex, ey)

            if valid:
                # Celdas intermedias del rayo: marcar como LIBRE (0)
                for cx, cy in cells[:-1]:
                    if self._in_bounds(cx, cy):
                        idx = cy * self.width + cx
                        # No sobreescribir una celda ocupada con libre:
                        # una pared detectada previamente no desaparece.
                        if self.grid[idx] != 100:
                            self.grid[idx] = 0
                # Celda final del rayo: marcar como OCUPADO (100)
                if self._in_bounds(ex, ey):
                    self.grid[ey * self.width + ex] = 100
            else:
                # Rayo sin impacto (fuera de rango): todo el recorrido es libre
                for cx, cy in cells:
                    if self._in_bounds(cx, cy):
                        idx = cy * self.width + cx
                        if self.grid[idx] != 100:
                            self.grid[idx] = 0


    def _bresenham(self, x0: int, y0: int, x1: int, y1: int) -> list:
        cells = []
        dx = abs(x1 - x0)
        dy = abs(y1 - y0)
        sx = 1 if x0 < x1 else -1
        sy = 1 if y0 < y1 else -1
        err = dx - dy

        while True:
            cells.append((x0, y0))
            if x0 == x1 and y0 == y1:
                break
            e2 = 2 * err
            if e2 > -dy:
                err -= dy
                x0 += sx
            if e2 < dx:
                err += dx
                y0 += sy

        return cells


    def _world_to_grid(self, wx: float, wy: float):
        """
        Convierte coordenadas en el mundo (metros) a indices de celda.
        La celda (0,0) corresponde al punto (origin_x, origin_y) en el mundo.
        Cada celda tiene tamano 'resolution' metros.
        """
        cx = int((wx - self.origin_x) / self.resolution)
        cy = int((wy - self.origin_y) / self.resolution)
        return cx, cy

    def _in_bounds(self, cx: int, cy: int) -> bool:
        """Devuelve True si la celda (cx, cy) esta dentro de los limites del mapa."""
        return 0 <= cx < self.width and 0 <= cy < self.height

    def publish_map(self):
        """
        Publica la grilla actual como nav_msgs/OccupancyGrid
        """
        msg = OccupancyGrid()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.map_frame

        msg.info.resolution = self.resolution
        msg.info.width = self.width
        msg.info.height = self.height

        msg.info.origin = Pose()
        msg.info.origin.position.x = self.origin_x
        msg.info.origin.position.y = self.origin_y
        msg.info.origin.position.z = 0.0
        msg.info.origin.orientation.w = 1.0  # sin rotacion

        # Convertir la grilla a lista de int: OccupancyGrid usa int8 (-1, 0, 100)
        msg.data = [int(v) for v in self.grid]

        self.map_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = MappingNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
