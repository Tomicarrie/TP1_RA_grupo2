# TP1 Robotica Avanzada — Localizacion y Mapeo

Paquete ROS2 con dos nodos:
- `odom_node` — odometria diferencial desde encoders (Seccion 1)
- `mapping_node` — grilla de ocupacion con Bresenham (Seccion 2)
---

## Build

```bash
cd {tu workspace}
colcon build 
```

---

## Correr en simulacion (Gazebo + TurtleBot3 Burger)

Abrir **5 terminales**:

**Terminal 1 — Gazebo**
```bash
export TURTLEBOT3_MODEL=burger
source /opt/ros/humble/setup.bash
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py
```

**Terminal 2 — Odometria**
```bash
source /opt/ros/humble/setup.bash
cd {tu workspace} && source install/setup.bash
ros2 run tp1_ra odom_node
```

**Terminal 3 — Mapeo**
```bash
source /opt/ros/humble/setup.bash
cd {tu workspace} && source install/setup.bash
ros2 run tp1_ra mapping_node
```

**Terminal 4 — Teleop**
```bash
source /opt/ros/humble/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```
Teclas: `i` adelante, `,` atras, `j`/`l` rotar, espacio frenar.

**Terminal 5 — Visualizacion**
```bash
source /opt/ros/humble/setup.bash
rviz2
```

En rviz2:
- Fixed Frame → `map`
- Add → **Map** → `/map`
---