"""Contact closure: digital channels are exactly 0/1 at r_on derived from the snap curve."""
import json,math,unittest
from pathlib import Path
from unittest.mock import patch
from xbox_gamepad_physics.controller import (GamepadSignalController,SplitSignalMapping,
    RadialSourceGroup,AxisSignalMapping,ScalarSignalMapping,contact_threshold_from_curve)
from xbox_gamepad_physics.errors import StateValidationError
from xbox_gamepad_physics.state import BUTTON_NAMES,GamepadState

ROOT=Path(__file__).resolve().parents[1]
CHANNELS=('dpad_up','dpad_down','dpad_left','dpad_right')
REFERENCES=json.loads((ROOT/'references/full_controls.json').read_text())
RECORD=REFERENCES['signal_policy']['contact_closure']
PLACEHOLDER='snap_prototype_placeholder_v3'


def recorded_r_on(channel):
    return RECORD['channels'][channel]['r_on']


def make(**policy):
    return GamepadSignalController.xbox_one_s(
        (AxisSignalMapping('left_x','stick_x',-1,1),AxisSignalMapping('left_y','stick_y',-1,1)),
        scalar_mappings=(ScalarSignalMapping('south','button',0,1),ScalarSignalMapping('left_trigger','trigger',0,1)),
        split_mappings=(SplitSignalMapping('dpad_left','dpad_right','dx',-1,1),
                        SplitSignalMapping('dpad_up','dpad_down','dy',-1,1)),
        radial_source_groups=(RadialSourceGroup(('dx','dy'),1,1e-4),),**policy)


def policy(peak,valley,r_on):
    return {'contact_closure':{'curves':{'c':{'u_p_peak':peak,'u_v_valley':valley}},
            'channels':{n:{'curve':'c','r_on':r_on} for n in ('south',)+CHANNELS}}}


class ContactClosureTest(unittest.TestCase):
    def setUp(self):
        self.controller=make()
        self.r_on=recorded_r_on('south')
        self.dpad_r_on=recorded_r_on('dpad_right')

    def encode(self,x,y,button=.7,controller=None):
        return (controller or self.controller).encode(dict(dx=x,dy=y,stick_x=.3,stick_y=-.2,button=button,trigger=.6))

    def test_record_curves_match_their_registered_sources(self):
        families=REFERENCES['snap_switch_model']['families']
        protocol=ROOT/'experiments/common/snap_prototype/protocol.json'
        for name,record in RECORD['channels'].items():
            curve=RECORD['curves'][record['curve']]
            self.assertAlmostEqual(record['r_on'],(curve['u_p_peak']+curve['u_v_valley'])/2,places=12)
            if record['curve']==PLACEHOLDER:
                self.assertIn(name,('left_stick','right_stick'))
                if protocol.is_file():
                    registered=json.loads(protocol.read_text())['curves']['placeholder_positions_u']
                    self.assertEqual({k:curve[k] for k in registered},registered,name)
                continue
            family=families[record['curve']]
            for key in ('u_p_peak','u_v_valley','u_r_release','u_a_unload_rejoin'):
                self.assertEqual(curve[key],family[key]['value'],(name,key))

    def test_family_curves_cross_r_on_only_during_snaps(self):
        # Load drop (u_p, u_v) and unload snap (u_a, u_r) both contain r_on, so no
        # stable rest is at r_on. The stick placeholder is the documented exception.
        for name,record in RECORD['channels'].items():
            curve,r_on=RECORD['curves'][record['curve']],record['r_on']
            self.assertLess(curve['u_p_peak'],r_on,name);self.assertLess(r_on,curve['u_v_valley'],name)
            if record['curve']==PLACEHOLDER:
                self.assertLess(curve['u_r_release'],r_on,name)
                continue
            self.assertLess(curve['u_a_unload_rejoin'],r_on,name);self.assertLess(r_on,curve['u_r_release'],name)
            self.assertLess(curve['u_r_release'],curve['u_v_valley'],name)

    def test_every_xbox_digital_channel_has_a_policy(self):
        from xbox_gamepad_physics.motion import load_motion_contract
        try:
            controller=load_motion_contract('full_controls').signal_controller
        except Exception as error:  # resources are optional in code-only checkouts
            self.skipTest(f'motion resources unavailable: {error}')
        digital={n for n in controller.available_channels if n in BUTTON_NAMES}
        self.assertEqual(set(controller.contact_thresholds),digital)
        self.assertEqual(len(digital),15)
        for name,value in controller.contact_thresholds.items():
            self.assertAlmostEqual(value,recorded_r_on(name),places=12,msg=name)

    def test_outputs_are_exactly_zero_or_one(self):
        for x,y,b in ((1,0,1),(0,0,0),(.2,-.96,.3),(.8,-.6,.6),(-1,-1,.549),(.55,0,.55)):
            s=self.encode(x,y,b)
            for name in CHANNELS+('south',):
                self.assertIn(s.channel(name),(0.0,1.0),(name,x,y,b))
        self.assertEqual(self.encode(0,0).channel('left_trigger'),.6)
        self.assertEqual(self.encode(0,0).channel('left_x'),.3)

    def test_dpad_and_button_close_at_their_own_thresholds(self):
        for channel,r_on in (('dpad_right',self.dpad_r_on),('south',self.r_on)):
            below=r_on-1e-9
            self.assertEqual(self.encode(below,0,below).channel(channel),0,channel)
            self.assertEqual(self.encode(r_on,0,r_on).channel(channel),1,channel)
        self.assertEqual(self.controller.dpad_contact_threshold,self.dpad_r_on)
        self.assertEqual(self.controller.contact_thresholds['south'],self.r_on)

    def test_diagonals_and_small_orthogonal_motion(self):
        s=self.encode(.8,-.6);self.assertEqual((s.channel('dpad_right'),s.channel('dpad_up')),(1,1))
        s=self.encode(-1,-1);self.assertEqual((s.channel('dpad_left'),s.channel('dpad_up')),(1,1))
        s=self.encode(-.005,-.96);self.assertEqual((s.channel('dpad_left'),s.channel('dpad_up')),(0,1))

    def test_travel_is_continuous_telemetry(self):
        travel=self.controller.encode_travel(dict(dx=.4,dy=0,stick_x=.3,stick_y=-.2,button=.7,trigger=.6))
        self.assertEqual((travel['dpad_right'],travel['south'],travel['left_trigger']),(.4,.7,.6))
        self.assertEqual(self.encode(.4,0).channel('dpad_right'),0)

    def test_decode_selects_reachable_targets(self):
        targets=self.controller.decode_joint_targets(GamepadState.xbox_one_s({'dpad_left':1,'dpad_up':1,'south':1}))
        self.assertAlmostEqual(targets['dx'],-2**-.5);self.assertAlmostEqual(targets['dy'],-2**-.5)
        self.assertEqual(targets['button'],1)
        again=self.controller.encode(targets)
        self.assertEqual((again.channel('dpad_left'),again.channel('dpad_up'),again.channel('south')),(1,1,1))

    def test_threshold_is_computed_from_the_curve(self):
        self.assertAlmostEqual(contact_threshold_from_curve({'u_p_peak':.3,'u_v_valley':.5}),.4)
        c=make(signal_policy=policy(.3,.5,.4))
        self.assertEqual(self.encode(.39,0,.39,c).channel('dpad_right'),0)
        self.assertEqual(self.encode(.4,0,.4,c).channel('south'),1)
        with self.assertRaisesRegex(StateValidationError,'does not match'):
            make(signal_policy=policy(.3,.5,.45))
        for peak,valley in ((.5,.5),(.6,.5),(0,.5),(.5,1),(math.nan,.5)):
            with self.assertRaises(StateValidationError):
                contact_threshold_from_curve({'u_p_peak':peak,'u_v_valley':valley})

    def test_default_reads_the_packaged_record(self):
        payload={'signal_policy':policy(.2,.4,.3)}
        with patch('xbox_gamepad_physics.controller.Path.read_text',return_value=json.dumps(payload)):
            c=make()
        self.assertEqual(self.encode(.31,0,.31,c).channel('dpad_right'),1)
        self.assertEqual(self.encode(.29,0,.29,c).channel('south'),0)
        legacy=make(signal_policy={'superseded_dpad_contact_closure':{'threshold':.3}})
        self.assertEqual(legacy.dpad_contact_threshold,self.dpad_r_on)

    def test_state_rejects_continuous_digital_values(self):
        with self.assertRaisesRegex(StateValidationError,'must be 0 or 1'):
            GamepadState.xbox_one_s({'south':.5})
        self.assertEqual(GamepadState.xbox_one_s({'left_trigger':.5}).channel('left_trigger'),.5)


if __name__=='__main__':
    unittest.main()
