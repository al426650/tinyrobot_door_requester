# tinyrobot_door_requester (Open-RMF)

Repositorio con un nodo ROS 2 (Python) para **gestionar automáticamente una puerta** en un escenario Open-RMF:
- Solicita **abrir/cerrar** una puerta publicando en `/door_requests`
- Mantiene la puerta **abierta (keep-alive)** mientras el robot está cerca para evitar oscilaciones abrir/cerrar
- **Pausa/reanuda** el robot con `/robot_pause_requests` para que **no se estrelle** contra la puerta mientras está cerrada o moviéndose

---

## Qué hace el nodo

Para un robot y una puerta concretos:

1. Lee la pose del robot desde `/fleet_states` (`rmf_fleet_msgs/msg/FleetState`)
2. Lee el estado de la puerta desde `/door_states` (`rmf_door_msgs/msg/DoorState`)
3. Calcula la distancia del robot a la puerta, modelada como un **segmento**:
   - `x = door_x`
   - `y ∈ [door_ymin, door_ymax]`
4. Si `d <= open_radius_m` → pide `MODE_OPEN`
5. Si `d <= keep_open_radius_m` → re-publica periódicamente `MODE_OPEN` (keep-alive)
6. Si `d <= stop_radius_m` y la puerta **no está OPEN** → publica `PauseRequest.TYPE_PAUSE_IMMEDIATELY`
7. Cuando la puerta está `OPEN` → publica `PauseRequest.TYPE_RESUME`
8. Después de detectar que el robot ha pasado por el marco (umbral `passed_radius_m`) y se aleja lo suficiente → pide `MODE_CLOSED`
9. Al cerrar el nodo (Ctrl+C): hace **best-effort** de `RESUME` si estaba pausado y manda un `CLOSE` único

---

## Requisitos

- ROS 2 (entornos tipo **Jazzy** con RMF)
- Open-RMF instalado (mensajes):
  - `rmf_fleet_msgs`
  - `rmf_door_msgs`
- Deben existir/publicarse estos tópicos:
  - `/fleet_states` (`rmf_fleet_msgs/msg/FleetState`)
  - `/door_states` (`rmf_door_msgs/msg/DoorState`)
- Debe existir un consumidor de:
  - `/door_requests` (door supervisor/door manager)
  - `/robot_pause_requests` (por ejemplo `plugin_tinyRobot1` en RMF demos)

---

## Estructura típica del repo

Suele ser un workspace colcon:

```
ros_ws/
  src/
    tinyrobot_door_requester/
      package.xml
      setup.py
      tinyrobot_door_requester/
        door_requester.py
```

---

## Build

Desde el directorio del workspace:

```bash
cd ros_ws
source /opt/ros/jazzy/setup.bash   # o tu distro
colcon build --symlink-install
source install/setup.bash
```

Verifica que ROS ve el paquete:

```bash
ros2 pkg list | grep tinyrobot_door_requester
```

---

## Ejecución

```bash
ros2 run tinyrobot_door_requester door_requester --ros-args -p use_sim_time:=true
```

---

## Tópicos usados

### Publica
- `/door_requests` (`rmf_door_msgs/msg/DoorRequest`) — abrir/cerrar
- `/robot_pause_requests` (`rmf_fleet_msgs/msg/PauseRequest`) — pausar/reanudar robot

### Se suscribe
- `/fleet_states` (`rmf_fleet_msgs/msg/FleetState`) — posición del robot
- `/door_states` (`rmf_door_msgs/msg/DoorState`) — estado de la puerta

---

## Configuración

Los valores suelen estar hardcodeados en `door_requester.py` (recomendación: pasarlos a parámetros ROS).

### Identidad
- `fleet_name` (ej. `tinyRobot`)
- `robot_name` (ej. `tinyRobot1`)
- `map_name` (ej. `L1`)
- `door_name` (ej. `door1`)

### Geometría de la puerta
- `door_x`
- `door_ymin`
- `door_ymax`

Se obtienen de tu `nav_graph` o `building.yaml`. Ejemplo:

```yaml
doors:
  door1:
    endpoints:
    - [5.0, -2.6666]
    - [5.0, -4.0]
```

Entonces:
- `door_x = 5.0`
- `door_ymin = -4.0`
- `door_ymax = -2.6666`

### Radios (anti-oscilación)
- `open_radius_m`: empieza a pedir abrir
- `keep_open_radius_m`: mantiene la puerta abierta (keep-alive)
- `stop_radius_m`: pausa si la puerta no está OPEN
- `passed_radius_m`: marca “he llegado al marco”
- `close_distance_m`: umbral para cerrar tras alejarse (debe ser claramente mayor que `keep_open_radius_m`)

### Timers
- `open_keepalive_s`: periodo de keep-alive OPEN
- `cmd_cooldown_s`: limita spam de comandos

---

## Verificación rápida

QoS y conexión de pause (debería haber un suscriptor, p. ej. `plugin_tinyRobot1`):

```bash
ros2 topic info /robot_pause_requests -v
```

Ver requests de puerta:

```bash
ros2 topic echo --qos-durability volatile /door_requests
```

Ver estado de puerta (filtra `door1`):

```bash
ros2 topic echo /door_states | grep -n -A2 "door_name: door1"
```

Ver posición del robot:

```bash
ros2 topic echo /fleet_states | grep -E "level_name:|x:|y:"
```

---

## Troubleshooting

### “Incompatible QoS” en `/door_states` o no recibes estados
Mira el QoS real:

```bash
ros2 topic info /door_states -v
```

Ajusta el `QoSProfile` del subscriber en el código para que coincida (en RMF demos suele ser `RELIABLE + VOLATILE`).

### La puerta abre/cierra en bucle cerca del marco
Suele arreglarse con:
- Subir `keep_open_radius_m`
- Bajar `open_keepalive_s` (insistir más a menudo)
- Aumentar `close_distance_m` (que cierre mucho más lejos que el área de keep-open)

### El robot se queda parado con la puerta en `MOVING`
Si el sistema intenta cerrar por falta de “petición activa”, asegúrate de que el keep-alive está activo dentro de `keep_open_radius_m`.

---

## Licencia

Define una licencia (MIT/BSD/Apache-2.0) y actualiza `package.xml` y `setup.py` en consecuencia.
