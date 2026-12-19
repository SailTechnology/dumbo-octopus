import unittest
from types import SimpleNamespace
from unittest.mock import Mock

from installation import InstallationService


class AirDirectionTests(unittest.TestCase):
    def setUp(self):
        self.app = Mock(server=SimpleNamespace(stop_epoch=2))
        self.app.require_live.return_value = 'mock'
        self.service = InstallationService(self.app)
        self.identity = dict(device_id='fixture',boot_id=9)
        self.body = dict(self.identity,action='air_start',revision='stable',servo=4,unloaded=True)
        self.service.current = dict(self.identity,revision='stable',
                                    motion=dict(center_us=[1500]*5,trim_us=[0]*5))
        self.service.read = Mock(return_value=self.service.current)
        self.service.board = dict(self.identity,active=False,pwm_enabled=False,parameter_revision=10)
        self.app.parameters.board.return_value = self.service.board
        self.idle = dict(self.identity,air_supported=True,active=False,pwm_enabled=False,revision=5)
        self.busy = dict(self.idle,active=True,pwm_enabled=True,servo=4,driver_ok=True,
                         mode='air_direction',session_id=3,reason='air_direction',revision=6)
        self.done = dict(self.busy,active=False,pwm_enabled=False,reason='air_complete',revision=7,pulse_us=1500)
        self.app.transport.return_value = dict(self.identity,accepted=True)

    def test_single_post_then_independent_status(self):
        self.app.servo_live.program_status.side_effect = [self.idle,self.busy,self.done]
        job = self.service.command(self.body,2)
        self.assertTrue(job['active'])
        end = self.service.command(dict(self.body,**{**job,'action':'air_status'}),2)
        self.assertFalse(end['active'])
        self.app.transport.assert_called_once_with('mock','/api/servo-program',
            dict(self.identity,action='air_direction',servo=4,expected_revision=5,parameter_revision=10,unloaded=True),timeout=3)

    def test_refuse_busy_old_board_changed_boot_and_stop_before_start(self):
        for mutation,epoch in [({'boot_id':2},2),({'air_supported':False},2),({'pwm_enabled':True},2),({},3)]:
            self.app.servo_live.program_status.return_value = {**self.idle,**mutation}
            with self.assertRaises(RuntimeError):
                self.service.command(self.body,epoch)
        self.app.transport.assert_not_called()

    def test_refuse_fault_session_change_and_wrong_center(self):
        for mutation in [{'reason':'manual'},{'driver_ok':False},{'pulse_us':1520},{'session_id':9}]:
            self.app.servo_live.program_status.return_value = {**self.done,**mutation}
            with self.assertRaises(RuntimeError):
                self.service.command(dict(self.body,action='air_status',before=5,session_id=3),2)
        self.app.transport.assert_not_called()
