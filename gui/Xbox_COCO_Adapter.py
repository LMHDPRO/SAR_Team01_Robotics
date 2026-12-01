"""Xbox Series -> SAR Robot Controller (COCO OS 1.1).

Windows: py -m pip install pygame==2.6.1
Vista previa USB o Bluetooth: python -m gui.Xbox_COCO_Adapter
Con SAR: python -m gui.Xbox_COCO_Adapter --connect-main
En SAR, escribe 127.0.0.1 en COCO y pulsa Connect COCO.
"""

import argparse
from dataclasses import dataclass
from datetime import datetime
import json
import os
from pathlib import Path
import secrets
import socket
import time


HOTKEYS = {"UP": "HOME", "LEFT": "PICK", "RIGHT": "ARUCO", "DOWN": "UNPICK"}
JOINTS = ("Base", "Hombro", "Codo", "Muñeca R", "Muñeca E", "Pinza")
SPEEDS = ("LOW", "MID", "HIGH")
ARM_STEPS = (0.5, 10.0, 10.0)  # Encoder COCO en sensibilidad FINE.
TRIGGER_THRESHOLDS = (50, 65, 80, 95)
TRIGGER_PERIOD = 0.5
TURN_DEGREES = 90
PREVIEW_TURN_SECONDS = (1.5, 1.2, 0.9)
BUTTONS = {
    "LB": "LEFTSHOULDER", "RB": "RIGHTSHOULDER", "VIEW": "BACK", "MENU": "START",
    "UP": "DPAD_UP", "LEFT": "DPAD_LEFT", "RIGHT": "DPAD_RIGHT", "DOWN": "DPAD_DOWN",
    "A": "A", "B": "B", "X": "X", "Y": "Y",
    "LS": "LEFTSTICK", "RS": "RIGHTSTICK",
}
PORT = 4210


@dataclass(frozen=True)
class Input:
    buttons: frozenset = frozenset()
    axes: tuple = (0, 0, 0, 0)  # Brazo X/Y, avance, giro.
    lt: int = 0
    rt: int = 0

    @property
    def neutral(self):
        return max(map(abs, self.axes)) <= 10 and max(self.lt, self.rt) <= 45


def stick(raw):
    value = raw / (32768 if raw < 0 else 32767)
    magnitude = round(100 * max(0, (abs(value) - .10) / .90))
    return magnitude if raw >= 0 else -magnitude


def direction(value, previous):
    if previous and value * previous >= 45:
        return previous
    if abs(value) >= 70:
        return 1 if value > 0 else -1
    return 0


def trigger_rate(percent):
    return sum(percent >= threshold for threshold in TRIGGER_THRESHOLDS)


def read_pad(pg, device):
    def axis(name):
        return device.get_axis(getattr(pg, "CONTROLLER_AXIS_" + name))

    buttons = frozenset(
        name for name, code in BUTTONS.items()
        if device.get_button(getattr(pg, "CONTROLLER_BUTTON_" + code))
    )
    return Input(buttons, (stick(axis("RIGHTX")), -stick(axis("RIGHTY")),
                           -stick(axis("LEFTY")), -stick(axis("LEFTX"))),
                 round(axis("TRIGGERLEFT") * 100 / 32767),
                 round(axis("TRIGGERRIGHT") * 100 / 32767))


class Controls:
    def __init__(self, live, log):
        self.live = live
        self.log = log
        self.boot = secrets.randbelow(2**32 - 1) + 1
        self.seq = self.owner_id = self.power_id = self.action_id = 0
        self.joint = self.joint_selection = self.ticks = 0
        self.z = self.grip = 0.0
        self.mode = "TCP"
        self.gripper = False
        self.agv_speed = 0
        self.arm_speed = 1
        self.precise_turn = False
        self.turn_ready = False
        self.turn_goal = self.turn_progress = 0
        self.turn_state = "IDLE"
        self.turn_started = 0.0
        self.joint_neutral = True
        self.device = False
        self.connected = False
        self.owner = self.relays = self.estop = self.request_stop = False
        self.fresh = self.fault = self.protocol = False
        self.state_at = self.protocol_at = self.last_rx = -100.0
        self.owner_pending = self.power_pending = None
        self.action = ""
        self.action_status = ""
        self.enabled = self.release_sent = False
        self.drive = self.steer = 0
        self.previous = frozenset()
        self.trigger_direction = 0
        self.last_trigger_step = 0.0
        self.present = Input()

    def lock(self):
        self.enabled = self.release_sent = False
        self.drive = self.steer = 0
        self.trigger_direction = 0
        self.turn_ready = False
        if self.turn_state == "RUN":
            self.turn_state = "CANCEL"
            self.log("Giro cancelado")
        if self.action:
            self.log(f"Cancelar {self.action}")
        self.action = ""

    def attach(self, values, name):
        self.lock()
        self.device = True
        self.previous = values.buttons - {"LB"}
        self.log(f"Mando conectado · {name}")

    def detach(self):
        self.lock()
        self.device = False
        self.present = Input()
        self.previous = frozenset()
        self.owner_pending = self.power_pending = None
        if not self.live:
            self.owner = self.relays = False
        self.log("Mando desconectado · movimiento bloqueado")

    def link(self, connected):
        self.lock()
        self.turn_state = "IDLE"
        self.turn_goal = self.turn_progress = 0
        self.connected = connected
        self.owner = self.relays = self.fresh = self.protocol = False
        self.state_at = self.protocol_at = self.last_rx = -100.0
        self.owner_pending = self.power_pending = None
        self.log("SAR conectado" if connected else "Enlace con SAR cerrado")

    def ready(self, now):
        return (self.device and self.owner and self.relays and not self.estop
                and not self.request_stop and self.owner_pending is None
                and self.power_pending is None and
                (not self.live or (self.connected and self.fresh and not self.fault
                                  and now - self.state_at < .5
                                  and now - self.protocol_at < .5)))

    def receive(self, line, now):
        name, _, body = line.partition(":")
        fields = body.split(",")
        if name == "CTRL" and body in ("0", "1"):
            owner = body == "1"
            if owner != self.owner:
                self.lock()
                self.owner = owner
                self.log("Control confirmado · " + ("Xbox" if owner else "PC"))
        elif name == "OWNER" and len(fields) == 3 and self.owner_pending:
            expected = (str(self.boot), str(self.owner_id))
            if tuple(fields[:2]) == expected and fields[2] in ("0", "1"):
                target, _ = self.owner_pending
                self.owner_pending = None
                self.log("Solicitud de control confirmada" if target == (fields[2] == "1")
                         else "SAR rechazó el cambio de control")
        elif name == "STATE" and len(fields) == 10 and all(v in ("0", "1") for v in fields[7:]):
            self.fresh, armed, self.fault = (v == "1" for v in fields[7:])
            self.state_at = now
            if armed != self.relays:
                self.lock()
                self.relays = armed
                self.log("Relays confirmados · " + ("ON" if armed else "OFF"))
            if self.power_pending and self.fresh and self.power_pending[0] == armed:
                self.power_pending = None
        elif name == "COCO11" and len(fields) == 3:
            self.protocol = True
            self.protocol_at = now
        elif name == "ESTOP" and body in ("0", "1"):
            old = self.estop
            self.estop = body == "1"
            if self.estop:
                self.request_stop = False
                self.owner_pending = self.power_pending = None
                self.lock()
            if old != self.estop:
                self.log("Paro confirmado por SAR" if self.estop else "Paro liberado desde SAR")
        elif name == "ACTION":
            if body != self.action_status:
                self.action_status = body
                if self.action:
                    self.log(f"{self.action} · {body}")
        elif name == "TURN" and len(fields) == 3:
            try:
                goal, progress = int(fields[1]), round(float(fields[2]))
            except (ValueError, OverflowError):
                pass
            else:
                self.turn_state, self.turn_goal, self.turn_progress = fields[0], goal, progress
        self.last_rx = now

    def request(self, button, now):
        if self.owner_pending is not None or self.power_pending is not None:
            self.log("Espera la confirmación de SAR")
            return
        if self.live and (not self.connected or now - self.protocol_at >= .5):
            self.log("Conecta SAR mediante Connect COCO")
            return
        if button == "MENU":
            target = not self.owner
            self.lock()
            self.owner_id += 1
            if self.live:
                self.owner_pending = (target, now + 2.5)
            else:
                self.owner = target
            self.log("Solicitar control · " + ("Xbox" if target else "PC"))
        else:
            target = not self.relays
            if not self.owner or self.estop or self.request_stop:
                self.log("Relays bloqueados · toma control y libera el paro")
                return
            if self.live and (not self.fresh or self.fault or now - self.state_at >= .5):
                self.log("Relays bloqueados · espera telemetría válida del AGV")
                return
            self.lock()
            self.power_id += 1
            if self.live:
                self.power_pending = (target, now + 2.5)
            else:
                self.relays = target
            self.log("Solicitar relays · " + ("ON" if target else "OFF"))

    def update(self, values, now):
        self.present = values
        for field in ("owner_pending", "power_pending"):
            pending = getattr(self, field)
            if pending and now >= pending[1]:
                setattr(self, field, None)
                self.lock()
                self.log("SAR no confirmó la solicitud")
        buttons = values.buttons
        pressed = buttons - self.previous
        if "RB" in self.previous and "RB" not in buttons:
            self.lock()
        self.previous = buttons
        if pressed:
            self.log("Botón · " + " + ".join(sorted(pressed)))
        if "LB" in pressed:
            self.lock()
            self.owner_pending = self.power_pending = None
            if self.live:
                self.request_stop = True
            else:
                self.estop = True
                self.relays = False
            self.log("Paro de emergencia solicitado")
        if "LB" in buttons or not self.ready(now):
            self.lock()
        rb = "RB" in buttons
        special = pressed & {"A", "B", "X", "Y", "MENU", "VIEW", "LS", "RS", *HOTKEYS}
        if special and "LB" not in buttons:
            if rb or not values.neutral or len(special) != 1:
                self.log("Suelta RB, centra sticks y pulsa un solo botón")
            else:
                button = next(iter(special))
                if button in {"A", "MENU"}:
                    self.request(button, now)
                elif button == "X":
                    self.agv_speed = (self.agv_speed + 1) % len(SPEEDS)
                    self.log(f"Velocidad AGV · {SPEEDS[self.agv_speed]}")
                elif button == "B":
                    self.arm_speed = (self.arm_speed + 1) % len(SPEEDS)
                    self.log(f"Velocidad brazo · {SPEEDS[self.arm_speed]}")
                elif button == "LS" and self.mode == "TCP":
                    self.lock()
                    self.precise_turn = not self.precise_turn
                    self.turn_state = "IDLE"
                    self.turn_goal = self.turn_progress = 0
                    self.log("Giro AGV · " + ("90° preciso" if self.precise_turn else "normal"))
                elif button == "VIEW":
                    self.lock()
                    self.mode = "JOINTS" if self.mode == "TCP" else "TCP"
                    self.log(f"Modo · {self.mode}")
                elif button == "Y":
                    if self.live:
                        self.log("Usa Desbloquear E-STOP en SAR")
                    elif self.estop:
                        self.estop = False
                        self.lock()
                        self.log("Paro liberado en vista previa")
                elif button == "RS" and self.mode == "TCP":
                    self.lock()
                    self.gripper = not self.gripper
                    self.log("Gatillos · " + ("Pinza" if self.gripper else "Z"))
                elif button in HOTKEYS and self.ready(now):
                    self.lock()
                    self.action = HOTKEYS[button]
                    self.action_status = ""
                    self.action_id += 1
                    self.log(f"{self.action} seleccionado · mantén RB")
                elif button in HOTKEYS:
                    self.log("Acción bloqueada · requiere control Xbox y relays ON")

        if "RB" in pressed:
            self.enabled = (self.release_sent and values.neutral and self.ready(now)
                            and "LB" not in buttons and not special)
            self.release_sent = False
            self.log("RB · movimiento habilitado" if self.enabled
                     else "RB bloqueado · centra, suelta y vuelve a pulsar")

        _, arm_y, advance, turn = values.axes
        if self.mode == "JOINTS" and not self.action:
            if abs(arm_y) < 15:
                self.joint_neutral = True
            if self.joint_neutral and abs(arm_y) > 55:
                self.joint_neutral = False
                self.joint = (self.joint + (1 if arm_y > 0 else -1)) % len(JOINTS)
                self.joint_selection += 1
                self.ticks = 0
                self.log("Articulación · " + JOINTS[self.joint])

        self.update_triggers(values, now)

        driving = self.enabled and not self.action and self.mode == "TCP"
        # On a circular stick, a mostly longitudinal pull can have substantial lateral travel.
        self.drive = direction(advance, self.drive) if driving and abs(advance) > abs(turn) else 0
        self.steer = direction(turn, self.steer) if driving and abs(turn) > abs(advance) else 0
        if driving and self.precise_turn:
            if self.live:
                if self.turn_state == "RUN":
                    self.drive = 0
            else:
                self.preview_turn(turn, now)
        if not self.live:
            self.sent(now)
        return "LB" in pressed

    def update_triggers(self, values, now):
        left_rate, right_rate = trigger_rate(values.lt), trigger_rate(values.rt)
        if not self.enabled or self.action or bool(left_rate) == bool(right_rate):
            self.trigger_direction = 0
            return

        step = 1 if right_rate else -1
        interval = TRIGGER_PERIOD / (left_rate or right_rate)
        if step == self.trigger_direction and now - self.last_trigger_step < interval:
            return
        # Emit a single step and start the next interval from this sample.
        self.trigger_direction = step
        self.last_trigger_step = now

        delta = ARM_STEPS[self.arm_speed] * step
        if self.mode == "JOINTS":
            self.ticks += step
            self.log(f"{JOINTS[self.joint]} · {step:+d}°")
        elif self.gripper:
            self.grip += delta
            self.log(f"Pinza · paso COCO {delta:+g}%")
        else:
            self.z += delta
            self.log(f"Z · paso COCO {delta:+g} mm")

    def preview_turn(self, lateral, now):
        if self.turn_state == "RUN":
            self.drive = 0
            fraction = min(1.0, (now - self.turn_started) / PREVIEW_TURN_SECONDS[self.agv_speed])
            self.turn_progress = round(self.turn_goal * fraction)
            if fraction == 1.0:
                self.turn_state = "DONE"
                self.log("Giro de 90° completado en vista previa")
            return
        if abs(lateral) <= 20:
            self.turn_ready = True
        if self.steer and self.turn_ready:
            self.turn_ready = False
            self.turn_goal = TURN_DEGREES * self.steer
            self.turn_started = now
            self.turn_progress = 0
            self.turn_state = "RUN"
            self.log("Giro 90° " + ("izquierda" if self.steer > 0 else "derecha"))

    def sent(self, now):
        if self.ready(now) and "RB" not in self.present.buttons and self.present.neutral:
            self.release_sent = True

    def packet(self, now):
        self.seq += 1
        arm_x, arm_y, advance, turn = self.present.axes
        enabled = self.enabled and self.ready(now)
        precise = self.mode == "TCP" and self.precise_turn
        return {
            "type": "coco", "control_style": "manual90", "coco_os": 11,
            "boot_id": self.boot, "seq": self.seq,
            "mode": ("B" if precise else "C") if self.mode == "TCP" else "A",
            "menu_open": int(self.owner_pending is not None), "debug_open": 0,
            "deadman": int(self.device and "RB" in self.present.buttons),
            "motion_enabled": int(enabled),
            "arm_filtered_x": arm_x, "arm_filtered_y": arm_y,
            "agv_filtered_x": advance, "agv_filtered_y": turn,
            "action": self.action, "action_id": self.action_id,
            "estop_request": int(self.request_stop),
            "arm_joint_index": self.joint, "joint_selection": self.joint_selection,
            "joint_ticks": self.ticks, "arm_ik_method": 0, "arm_quintic": 0,
            "drive": self.drive if enabled else 0, "steer": self.steer if enabled else 0,
            "arm_mode": "XY",
            "encoder_mode": "GRIP" if self.gripper else "Z",
            "z_change_mm": self.z, "grip_change_pct": self.grip,
            "arm_speed_level": self.arm_speed, "agv_speed_level": self.agv_speed,
            "turn_step_deg": TURN_DEGREES if precise else 0,
            "power_request_id": self.power_id, "power_pending": int(self.power_pending is not None),
            "power_enable": int(self.power_pending[0] if self.power_pending else self.relays),
            "owner_request_id": self.owner_id, "owner_pending": int(self.owner_pending is not None),
            "owner_target": "COCO" if self.owner_pending and self.owner_pending[0] else "PC",
        }


class CocoLink:
    def __init__(self, controls, frame_log=None, port=PORT):
        self.controls = controls
        self.frame_log = frame_log
        self.listener = socket.socket()
        self.listener.bind(("127.0.0.1", port))
        self.listener.listen(1)
        self.listener.setblocking(False)
        self.peer = None
        self.buffer = b""
        self.next_tx = 0.0
        self.accepted = 0.0
        self.last_urgent = None

    def read(self, now):
        if self.peer is None:
            try:
                self.peer, _ = self.listener.accept()
            except BlockingIOError:
                return
            self.peer.setblocking(False)
            self.peer.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            self.buffer = b""
            self.next_tx = now
            self.accepted = now
            self.last_urgent = None
            self.controls.link(True)
        try:
            try:
                chunk = self.peer.recv(8192)
            except BlockingIOError:
                chunk = None
            if chunk == b"":
                self.drop()
                return
            if chunk:
                parts = (self.buffer + chunk).split(b"\n")
                self.buffer = parts.pop()
                if len(self.buffer) > 4096:
                    self.drop()
                    return
                for part in parts:
                    self.controls.receive(part.decode("ascii", errors="ignore").strip(), now)
            if now - max(self.accepted, self.controls.last_rx) > 1.5:
                self.drop()
        except OSError:
            self.drop()

    def send(self, now):
        if self.peer is None:
            return
        c = self.controls
        urgent = (c.device, c.enabled, c.request_stop, c.mode, c.owner_pending, c.power_pending)
        if now < self.next_tx and urgent == self.last_urgent:
            return
        try:
            frame = c.packet(now)
            self.peer.sendall((json.dumps(frame, separators=(",", ":")) + "\n").encode("ascii"))
            self.next_tx = now + .05
            self.last_urgent = urgent
            c.sent(now)
            if self.frame_log:
                self.frame_log.write(json.dumps({"event": "TX", "frame": frame}) + "\n")
        except OSError:
            self.drop()

    def drop(self):
        if self.peer is not None:
            self.peer.close()
            self.peer = None
            self.controls.link(False)

    def close(self):
        self.drop()
        self.listener.close()


def draw(pg, screen, fonts, c, name, events, now):
    bg = (16, 24, 36)
    panel = (28, 39, 55)
    edge = (52, 71, 93)
    white = (235, 241, 249)
    muted = (169, 187, 207)
    blue = (69, 131, 207)
    green = (112, 224, 171)
    red = (255, 148, 150)

    def text(value, x, y, size=1, color=white):
        screen.blit(fonts[size].render(value, True, color), (x, y))

    def box(x, y, w, h, color=panel):
        pg.draw.rect(screen, color, (x, y, w, h), border_radius=9)

    screen.fill(bg)
    text("Xbox / COCO", 24, 16, 2)
    link = ("SAR conectado" if c.connected else "Esperando conexión local de SAR"
            ) if c.live else "Vista previa local"
    text(link, 24, 59, color=green if c.connected else muted)
    text(name if c.device else "Conecta un mando Xbox por USB o Bluetooth", 24, 83, color=muted)
    if c.estop or c.request_stop:
        status, status_color = "PARO ACTIVO", red
    elif c.enabled:
        status, status_color = "RB HABILITADO", green
    elif c.ready(now):
        status, status_color = "LISTO · MANTÉN RB", green
    else:
        status, status_color = "MOVIMIENTO BLOQUEADO", muted
    text(status, 518, 27, color=status_color)
    owner = "Xbox" if c.owner else "PC"
    relay_state = "ON" if c.relays else "OFF"
    if c.live and now - c.state_at >= .5:
        relay_state = "sin datos"
    text(f"{c.mode}    Control {owner}    Relays {relay_state}", 518, 59)
    pending = "Esperando confirmación de SAR" if c.owner_pending or c.power_pending else ""
    text(pending, 518, 83, color=muted)

    ax, ay, advance, turn = c.present.axes
    arm_label = ("Stick der. · " + JOINTS[c.joint] if c.mode == "JOINTS" else
                 "Stick der. · brazo XY")
    agv_label = ("Stick izq. · AGV bloqueado" if c.mode == "JOINTS" else
                 "Stick izq. · avance / giro 90°" if c.precise_turn else
                 "Stick izq. · avance / giro normal")
    for x, label, sx, sy, speed in (
        (24, agv_label, -turn, advance, c.agv_speed),
        (406, arm_label, ax, ay, c.arm_speed),
    ):
        box(x, 118, 370, 137)
        text(label, x + 15, 129)
        center = (x + 61, 202)
        pg.draw.circle(screen, edge, center, 34, 2)
        pg.draw.line(screen, edge, (center[0] - 32, center[1]), (center[0] + 32, center[1]))
        pg.draw.line(screen, edge, (center[0], center[1] - 32), (center[0], center[1] + 32))
        pg.draw.circle(screen, green, (center[0] + round(sx * .29), center[1] - round(sy * .29)), 6)
        text(f"X {sx:+4d}%   Y {sy:+4d}%", x + 117, 180, color=muted)
        text(f"Velocidad  {SPEEDS[speed]}", x + 117, 205, color=green)
        if x == 24 and c.mode == "TCP":
            command = ("Reversa" if c.drive < 0 else "Avance" if c.drive > 0 else
                       "Giro" if c.steer else "Detenido")
            text(command, x + 117, 226, size=0, color=muted)

    step_label = ("1° por paso" if c.mode == "JOINTS" else
                  "Pinza" if c.gripper else "Altura Z")
    text(f"Gatillos · {step_label} · 1 a 4 pasos cada 500 ms desde 50%", 24, 266)
    for j, (label, value) in enumerate((("LT  −", c.present.lt), ("RT  +", c.present.rt))):
        x = 24 + 382 * j
        rate = trigger_rate(value)
        text(f"{label}  {value}%  ·  {rate}/0.5 s", x, 293, size=0, color=green if rate else muted)
        box(x + 145, 297, 209, 10, edge)
        if value:
            box(x + 145, 297, min(209, round(value * 2.09)), 10, green if rate else blue)

    keys = (
        ("LB", "Paro"), ("RB", "Hombre muerto"), ("VIEW", "TCP / JOINTS"), ("MENU", "Control PC / Xbox"),
        ("UP", "HOME"), ("LEFT", "PICK"), ("RIGHT", "ARUCO"), ("DOWN", "UNPICK"),
        ("A", "Relays ON / OFF"), ("X", "Velocidad AGV"), ("B", "Velocidad brazo"),
        ("Y", "Desbloqueo" if not c.live else "Desbloqueo en SAR"),
        ("LS", "Giro normal / 90°"), ("RS", "Z / Pinza"),
    )
    titles = {"UP": "↑", "LEFT": "←", "RIGHT": "→", "DOWN": "↓", "MENU": "Menú", "VIEW": "View"}
    for index, (key, label) in enumerate(keys):
        x = 24 + index % 4 * 191
        y = 327 + index // 4 * 48
        active = key in c.present.buttons
        box(x, y, 181, 40, blue if active else panel)
        text(titles.get(key, key), x + 9, y + 10, color=white if active else green)
        text(label, x + 58, y + 11, size=0, color=white if active else muted)

    if c.device and not c.estop and not c.request_stop:
        hint = ("Menú para tomar control" if not c.owner else
                "A para encender relays" if not c.relays else
                "Suelta RB para cambiar ajustes" if c.enabled else
                "Centra los sticks y mantén RB")
        text(hint, 406, 485, size=0, color=muted)

    status = "Acción · " + (c.action or "—")
    if c.action and c.action_status and c.enabled:
        status += "   " + c.action_status
    elif c.mode == "TCP" and c.precise_turn and c.turn_goal:
        turn_status = {"RUN": "en curso", "DONE": "completo", "CANCEL": "cancelado",
                       "NO IMU": "sin IMU"}.get(c.turn_state, c.turn_state)
        side = "izquierda" if c.turn_goal > 0 else "derecha"
        status = f"Giro {side} · {abs(c.turn_progress)}° / {abs(c.turn_goal)}° · {turn_status}"
    text(status, 24, 527, color=green)
    for row, entry in enumerate(events[-4:]):
        text(entry[:102], 24, 555 + row * 20, size=0, color=muted)
    pg.display.flip()


def main():
    parser = argparse.ArgumentParser(description="Vista previa y adaptador Xbox para SAR")
    parser.add_argument("--connect-main", action="store_true", help="publica COCO en 127.0.0.1:4210")
    parser.add_argument("--managed", action="store_true", help="elige un puerto local para la aplicación SAR")
    parser.add_argument("--index", type=int, help="índice SDL del mando si su nombre no contiene Xbox")
    parser.add_argument("--wire-log", action="store_true", help="también guarda las tramas TX")
    args = parser.parse_args()
    os.environ["SDL_JOYSTICK_ALLOW_BACKGROUND_EVENTS"] = "1"
    try:
        import pygame as pg
        from pygame._sdl2 import controller
    except ImportError:
        parser.exit(1, "Instala pygame con: py -m pip install pygame==2.6.1\n")

    pg.display.init()
    pg.font.init()
    controller.init()
    screen = pg.display.set_mode((800, 642))
    pg.display.set_caption("Xbox / COCO — SAR Robot Controller")
    fonts = [pg.font.SysFont("segoeui,dejavusans", size) for size in (13, 16, 30)]
    clock = pg.time.Clock()
    device = None
    device_name = ""
    events = []
    log_path = Path(f"xbox_coco_{datetime.now():%Y%m%d_%H%M%S_%f}.jsonl")

    with log_path.open("x", encoding="utf-8", buffering=1) as output:
        def log(message):
            stamp = datetime.now().astimezone().isoformat(timespec="milliseconds")
            output.write(json.dumps({"time": stamp, "message": message}, ensure_ascii=False) + "\n")
            events.append(f"{stamp[11:19]}  {message}")
            del events[:-4]

        c = Controls(args.connect_main, log)
        network = None
        if args.connect_main:
            try:
                network = CocoLink(c, output if args.wire_log else None, port=0 if args.managed else PORT)
                if args.managed:
                    print(f"READY {network.listener.getsockname()[1]}", flush=True)
            except OSError as error:
                parser.exit(1, f"No se pudo abrir 127.0.0.1:{PORT}: {error}\n")
        log("Registro · " + log_path.name)
        last_scan = -100.0
        last_draw = -100.0
        pulse_at = []
        try:
            while True:
                if any(event.type == pg.QUIT for event in pg.event.get()):
                    break
                now = time.monotonic()
                if network:
                    network.read(now)
                if device is not None and not device.attached():
                    device.quit()
                    device = None
                    c.detach()
                    if network:
                        network.drop()
                    pulse_at.clear()
                if device is None and now - last_scan >= .5:
                    last_scan = now
                    for index in range(controller.get_count()):
                        if not controller.is_controller(index):
                            continue
                        name = controller.name_forindex(index) or f"SDL {index}"
                        matches = index == args.index if args.index is not None else "xbox" in name.lower()
                        if matches:
                            try:
                                device = controller.Controller(index)
                                c.attach(read_pad(pg, device), name)
                                device_name = name
                            except pg.error:
                                if device is not None:
                                    device.quit()
                                device = None
                            break
                if device is not None:
                    try:
                        if c.update(read_pad(pg, device), now):
                            pulse_at = [now, now + .2, now + .4]
                        if pulse_at and now >= pulse_at[0]:
                            pulse_at.pop(0)
                            if not device.rumble(.65, .75, 100):
                                pulse_at.clear()
                                log("Vibración no disponible para esta conexión")
                    except pg.error as error:
                        log(f"Error de lectura · {error}")
                        device.quit()
                        device = None
                        c.detach()
                        if network:
                            network.drop()
                        pulse_at.clear()
                if network:
                    network.send(now)
                if now - last_draw >= 1 / 30:
                    draw(pg, screen, fonts, c, device_name, events, now)
                    last_draw = now
                clock.tick(100)
        except KeyboardInterrupt:
            pass
        finally:
            if device is not None:
                if device.attached():
                    device.stop_rumble()
                device.quit()
                c.detach()
            if network:
                network.send(time.monotonic())
                network.close()
            controller.quit()
            pg.quit()


if __name__ == "__main__":
    main()
