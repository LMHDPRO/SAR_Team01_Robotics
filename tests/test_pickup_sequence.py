import unittest
import time
from unittest.mock import Mock
from control.pickup_sequence import PickupSequence
from gui.main import Engine


class PickupTests(unittest.TestCase):
    def test_pickup_steps_wait_and_keep_gripper_closed_through_safe_rescue(self):
        seq=PickupSequence(0)
        from control.pickup_sequence import pickup_servo_target
        step=seq.next_step(0)
        now=0.
        while step:
            name,joints,grip=step
            self.assertEqual(grip,15 if name in ('Cerrar pinza','Retirar pinza','DEPART','SAFE_Rescue') else 75)
            channels=pickup_servo_target(joints,grip)
            seq.observe(channels,True,now+1)
            now+=3.1
            step=seq.observe(channels,False,now)
            if seq.wait_until is not None:
                now=seq.wait_until
                step=seq.observe(channels,False,now)
        self.assertTrue(seq.done)

    def test_pick_and_release_approach_at_taught_pitch_and_height(self):
        import numpy as np
        from kinematics.arm import ArmKinematics
        model = ArmKinematics()
        taught = (117, 71, 159, 178)
        contact, frames = model.compute_fk(taught)
        pitch_sine = frames[-1][2, 0]
        for release in (False, True):
            steps = PickupSequence(0, release).steps
            contact_index = next(i for i, step in enumerate(steps) if step[0] == 'PICK')
            approach = [s[1] for s in steps[contact_index-2:contact_index+1]]
            self.assertEqual(approach[-1], taught)
            self.assertGreater(np.linalg.norm(model.compute_fk(approach[0])[0][:2]-contact[:2]), 35)
            self.assertEqual([s[1] for s in steps[contact_index+1:contact_index+4]], approach[::-1])
            for first, last in zip(approach, approach[1:]):
                for joints in np.linspace(first, last, 31):
                    xyz, frames = model.compute_fk(joints)
                    self.assertAlmostEqual(frames[-1][2, 0], pitch_sine)
                    self.assertLess(abs(xyz[2]-contact[2]), 2)

    def test_release_opens_only_after_reaching_drop_pose(self):
        from control.pickup_sequence import pickup_servo_target
        seq = PickupSequence(0, release=True)
        step = seq.next_step(0)
        now = 0
        opened = False
        while step:
            name, joints, grip = step
            if name == 'Abrir pinza':
                self.assertEqual(joints, (117, 71, 159, 178))
                opened = True
            self.assertEqual(grip, 75 if opened else 15)
            channels = pickup_servo_target(joints, grip)
            seq.observe(channels, True, now+1)
            now += 3.1
            step = seq.observe(channels, False, now)
            if name in ('PICK', 'Abrir pinza'):
                self.assertIsNone(step)
                now += 1 if name == 'PICK' else 2
                self.assertIsNone(seq.observe(channels, False, now-.1))
                step = seq.observe(channels, False, now)
        self.assertTrue(opened and seq.done)

    def test_pose_change_during_wait_cancels(self):
        seq=PickupSequence(0)
        while seq.next_step(0)[0]!='PICK':
            pass
        seq.observe([117,71,159,90,178,75],True,1)
        seq.observe([117,71,159,90,178,75],False,3.1)
        with self.assertRaisesRegex(RuntimeError,'espera'):
            seq.observe([117,71,159,90,178,70],False,3.2)

    def test_does_not_advance_without_busy_confirmation(self):
        seq=PickupSequence(0);seq.next_step(0)
        self.assertIsNone(seq.observe([109,149,180,90,7,75],False,3.1))
        with self.assertRaisesRegex(RuntimeError,'confirmación'):seq.observe([109,149,180,90,7,75],False,6.1)

    def test_release_requires_safe_estimate_and_stop_cancels(self):
        engine=Engine();self.addCleanup(engine.pool.shutdown)
        engine.robot=Mock();engine.last_robot=time.monotonic()
        engine.telemetry={'protocol':1,'armed':1,'pwm_ok':1,'pca_ready':1,'arm_protocol':1,'estop':0,
                          'arm_angles':[108,149,180,90,7,15]}
        with self.assertRaisesRegex(ValueError,'SAFE_Rescue.*pinza a 15'):engine.handle('release_start',None)
        engine.telemetry['arm_angles']=[115,110,121,90,100,25]
        with self.assertRaisesRegex(ValueError,'SAFE_Rescue.*pinza a 15'):engine.handle('release_start',None)
        engine.telemetry['arm_angles'][5]=15
        engine.handle('release_start',None)
        self.assertTrue(engine.pickup_sequence.release)
        engine.robot.send.assert_called_once_with('ARM:109,73,163,90,180,15,3000\n')
        engine.handle('stop',False)
        self.assertIsNone(engine.pickup_sequence)
