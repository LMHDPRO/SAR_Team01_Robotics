"""Supervised arm pickup: advance only after the firmware reports each target."""

GRIPPER_HOLD_DEG = 15
ALIGNMENT_BASE_DEG = 117
GRIPPER_OPEN_DEG = 75
GRASP_ANGLES = (117, 71, 159, 178)
# Wrist rotation stays at 90 degrees. These waypoints preserve the taught
# shoulder - elbow + wrist pitch while approaching at grasp height.
SIDE_APPROACH = (109, 73, 163, 180)
SIDE_ENTRY = (117, 73, 163, 180)
SAFE_RESCUE_ANGLES = (115, 110.5, 121.2, 99.7)
RELEASE_APPROACH_ANGLES = (120, 111.1, 160.6, 125.1)
PICKUP_SETTLE_SECONDS = {'PICK': 1, 'Cerrar pinza': 2, 'Abrir pinza': 2}


def pickup_servo_target(joints, gripper):
    base, shoulder, elbow, wrist = map(round, joints)
    return (base, shoulder, elbow, 90, wrist, gripper)


class PickupSequence:
    def __init__(self, now, release=False):
        self.release = release
        approach_grip = GRIPPER_HOLD_DEG if release else GRIPPER_OPEN_DEG
        depart_grip = GRIPPER_OPEN_DEG if release else GRIPPER_HOLD_DEG
        self.steps = []
        if not release:
            self.steps.append(('Orientar base', (109, 149.4, 180, 6.8), approach_grip))
        self.steps.extend([
            ('Entrada al costado', SIDE_APPROACH, approach_grip),
            ('Entrada lateral', SIDE_ENTRY, approach_grip),
            ('PICK', GRASP_ANGLES, approach_grip),
            ('Abrir pinza' if release else 'Cerrar pinza', GRASP_ANGLES, depart_grip),
            ('Retirar pinza', SIDE_ENTRY, depart_grip),
            ('DEPART', SIDE_APPROACH, depart_grip),
            ('Approach', RELEASE_APPROACH_ANGLES, depart_grip) if release else
            ('SAFE_Rescue', SAFE_RESCUE_ANGLES, depart_grip),
        ])
        self.index = -1
        self.started = now
        self.seen_busy = False
        self.wait_until = None
        self.done = False

    def next_step(self, now):
        self.index += 1
        if self.index == len(self.steps):
            self.done = True
            return None
        self.started = now
        self.seen_busy = False
        return self.steps[self.index]

    def observe(self, channels, busy, now):
        name, joints, grip = self.steps[self.index]
        target = pickup_servo_target(joints, grip)
        if self.wait_until is not None:
            if busy or any(abs(a-b)>1 for a,b in zip(channels,target)):
                raise RuntimeError('La pose estimada cambió durante la espera')
            if now < self.wait_until:return None
            self.wait_until = None
            return self.next_step(now)
        if now-self.started > 6:raise RuntimeError('Brazo sin confirmación de la etapa')
        if busy:self.seen_busy = True
        if self.seen_busy and not busy and now-self.started >= 3 and all(abs(a-b)<=1 for a,b in zip(channels,target)):
            if name in PICKUP_SETTLE_SECONDS:
                self.wait_until = now+PICKUP_SETTLE_SECONDS[name]
                return None
            return self.next_step(now)
        return None
