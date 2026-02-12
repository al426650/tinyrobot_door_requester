#!/usr/bin/env python3
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy

from rmf_fleet_msgs.msg import FleetState, PauseRequest
from rmf_door_msgs.msg import DoorRequest, DoorMode, DoorState


class DoorRequester(Node):
    def __init__(self):
        super().__init__('tinyrobot_door_requester')

        # Identidad
        self.fleet_name = 'tinyRobot'
        self.robot_name = 'tinyRobot1'
        self.map_name = 'L1'
        self.door_name = 'door1'

        # Geometría door1 (según 0.yaml): x=5.0, y in [-4.0, -2.6666...]
        self.door_x = 5.0
        self.door_ymin = -4.0
        self.door_ymax = -2.6666666666666665

        # Zonas
        self.open_radius_m = 1.5          # empezar a pedir abrir
        self.keep_open_radius_m = 1.5     # dentro de esta zona: mantener OPEN (keep-alive)
        self.passed_radius_m = 0.35       # considera “he llegado al marco”
        self.close_extra_m = 1.0
        self.close_distance_m = 1.5

        # Pausa/Reanuda
        self.stop_radius_m = 1
        self.resume_hysteresis_m = 0.3

        # Keep-alive de OPEN (clave para evitar abre/cierra)
        self.open_keepalive_s = 0.4
        self._last_open_keepalive_t = 0.0

        # Cooldowns de comandos
        self.cmd_cooldown_s = 0.5
        self._last_door_cmd_t = 0.0

        # Logs
        self.log_period_s = 0.5
        self._last_log_t = 0.0

        # Estado puerta
        self._door_mode = DoorMode.MODE_UNKNOWN

        # Estado pausa
        self._pause_active = False
        self._mode_req_id = 1

        # Estado cruce
        self._crossing_armed = False
        self._passed_door = False

        # QoS (según tus introspecciones)
        qos_fleet_states = QoSProfile(
            history=HistoryPolicy.KEEP_LAST, depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )
        qos_door_states = QoSProfile(
            history=HistoryPolicy.KEEP_LAST, depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE
        )
        qos_pause = QoSProfile(
            history=HistoryPolicy.KEEP_LAST, depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE
        )
        qos_door_req = QoSProfile(
            history=HistoryPolicy.KEEP_LAST, depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE
        )

        self.pause_pub = self.create_publisher(PauseRequest, '/robot_pause_requests', qos_pause)
        self.req_pub = self.create_publisher(DoorRequest, '/door_requests', qos_door_req)

        self.create_subscription(FleetState, '/fleet_states', self.on_fleet_state, qos_fleet_states)
        self.create_subscription(DoorState, '/door_states', self.on_door_state, qos_door_states)

        self.get_logger().info('DoorRequester: OPEN keep-alive + pausa/reanuda + cierre al alejarse.')

    def _door_mode_str(self) -> str:
        return {
            DoorMode.MODE_CLOSED: "CLOSED",
            DoorMode.MODE_MOVING: "MOVING",
            DoorMode.MODE_OPEN: "OPEN",
            DoorMode.MODE_OFFLINE: "OFFLINE",
            DoorMode.MODE_UNKNOWN: "UNKNOWN",
        }.get(self._door_mode, f"({self._door_mode})")

    def _dist_to_door_segment(self, x: float, y: float) -> float:
        dx = abs(x - self.door_x)
        if y < self.door_ymin:
            dy = self.door_ymin - y
        elif y > self.door_ymax:
            dy = y - self.door_ymax
        else:
            dy = 0.0
        return math.hypot(dx, dy)

    def _publish_pause(self, pause_type: int, at_checkpoint: int = 0):
        pr = PauseRequest()
        pr.fleet_name = self.fleet_name
        pr.robot_name = self.robot_name
        pr.mode_request_id = self._mode_req_id
        pr.type = pause_type
        pr.at_checkpoint = at_checkpoint
        self.pause_pub.publish(pr)
        self._mode_req_id += 1

    def _publish_door_mode(self, mode_value: int, now: float):
        # cooldown global para no spamear
        if (now - self._last_door_cmd_t) < self.cmd_cooldown_s:
            return
        req = DoorRequest()
        req.request_time = self.get_clock().now().to_msg()
        req.requester_id = 'tinyrobot_auto'
        req.door_name = self.door_name
        req.requested_mode.value = mode_value
        self.req_pub.publish(req)
        self._last_door_cmd_t = now

    def _publish_door_mode_force(self, mode_value: int):
        req = DoorRequest()
        req.request_time = self.get_clock().now().to_msg()
        req.requester_id = 'tinyrobot_auto'
        req.door_name = self.door_name
        req.requested_mode.value = mode_value
        self.req_pub.publish(req)

    def on_door_state(self, msg: DoorState):
        if msg.door_name != self.door_name:
            return
        if hasattr(msg, 'current_mode'):
            self._door_mode = msg.current_mode.value
        elif hasattr(msg, 'mode'):
            self._door_mode = msg.mode.value
        elif hasattr(msg, 'door_mode'):
            self._door_mode = msg.door_mode.value
        else:
            self._door_mode = DoorMode.MODE_UNKNOWN

    def on_fleet_state(self, msg: FleetState):
        for robot in msg.robots:
            if robot.name != self.robot_name:
                continue

            level = robot.location.level_name
            x = robot.location.x
            y = robot.location.y
            now = time.time()

            if level != self.map_name:
                if now - self._last_log_t >= self.log_period_s:
                    self.get_logger().info(f"[{self.robot_name}] level={level} (esperado {self.map_name})")
                    self._last_log_t = now
                return

            d = self._dist_to_door_segment(x, y)
            door_open = (self._door_mode == DoorMode.MODE_OPEN)
            door_closed = (self._door_mode == DoorMode.MODE_CLOSED)

            # Armar cruce
            if d <= self.open_radius_m:
                self._crossing_armed = True
            if self._crossing_armed and d <= self.passed_radius_m:
                self._passed_door = True

            # LOG
            if now - self._last_log_t >= self.log_period_s:
                self.get_logger().info(
                    f"[{self.robot_name}] x={x:.2f} y={y:.2f} d={d:.2f}m door={self._door_mode_str()} "
                    f"pause={self._pause_active} armed={self._crossing_armed} passed={self._passed_door} "
                    f"open<={self.open_radius_m:.2f} keep<={self.keep_open_radius_m:.2f} close>={self.close_distance_m:.2f}"
                )
                self._last_log_t = now

            # 1) Pedir abrir al acercarse
            if (d <= self.open_radius_m) and (not door_open):
                self._publish_door_mode(DoorMode.MODE_OPEN, now)

            # 1b) KEEP-ALIVE: mientras estés cerca (zona keep_open), insiste en OPEN cada open_keepalive_s
            if d <= self.keep_open_radius_m:
                if (now - self._last_open_keepalive_t) >= self.open_keepalive_s:
                    self._publish_door_mode(DoorMode.MODE_OPEN, now)
                    self._last_open_keepalive_t = now

            # 2) Pausar si estás muy cerca y todavía no está OPEN
            should_stop = (d <= self.stop_radius_m) and (not door_open)
            if should_stop and (not self._pause_active):
                self._publish_pause(PauseRequest.TYPE_PAUSE_IMMEDIATELY, at_checkpoint=0)
                self._pause_active = True
                self.get_logger().warn(f"[{self.robot_name}] PAUSE_IMMEDIATELY (d={d:.2f}, door={self._door_mode_str()})")

            # 3) Reanudar cuando esté OPEN (o si te alejas un poco)
            if self._pause_active and (door_open or d > (self.stop_radius_m + self.resume_hysteresis_m)):
                self._publish_pause(PauseRequest.TYPE_RESUME, at_checkpoint=0)
                self._pause_active = False
                self.get_logger().warn(f"[{self.robot_name}] RESUME (door={self._door_mode_str()}, d={d:.2f})")

            # 4) Cerrar SOLO si has pasado por el marco y luego te has alejado bastante
            #    y ya no estás en la zona de keep-open.
            if self._crossing_armed and self._passed_door:
                if (d >= self.close_distance_m) and (d > self.keep_open_radius_m) and (not door_closed):
                    self._publish_door_mode(DoorMode.MODE_CLOSED, now)
                    self._crossing_armed = False
                    self._passed_door = False

            return


def main():
    rclpy.init()
    node = DoorRequester()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Best-effort al salir: reanuda si quedó pausado y cierra una vez
        try:
            if node._pause_active:
                node._publish_pause(PauseRequest.TYPE_RESUME, at_checkpoint=0)
            node._publish_door_mode_force(DoorMode.MODE_CLOSED)
            time.sleep(0.2)
        except Exception:
            pass
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

