"""Embedded monitor uses the station connection and survives HTTP failures."""
import unittest
from viewer import Monitor


class SharedTransportTests(unittest.TestCase):
    def test_status_cache_and_no_frame_poll_without_online_eyes(self):
        monitor=Monitor('http://127.0.0.2','fixture')
        monitor.status_provider=lambda:{'device_id':'fixture'}
        calls=[]
        def transport(url,endpoint,timeout):
            calls.append(endpoint);monitor.stop.set()
            return {'started':True,'boot_id':1,'eyes':[{'online':False},{'online':False}]}
        monitor.transport=transport;monitor.run()
        self.assertEqual(calls,['/api/eyes']);self.assertIsNone(monitor.connection)

    def test_auxiliary_http_error_does_not_kill_worker(self):
        monitor=Monitor('http://127.0.0.2','fixture');calls=[]
        def transport(url,endpoint,timeout):
            calls.append(endpoint)
            if endpoint=='/api/led-test':raise RuntimeError('HTTP 409')
            monitor.stop.set()
            return {'fresh':True,'age_ms':0,'updated_ms':100,'rpy':[0,0,0]}
        monitor.transport=transport;monitor.run_aux()
        self.assertEqual(calls,['/api/led-test','/api/imu'])
        self.assertTrue(monitor.imu['fresh'])


if __name__=='__main__':unittest.main()
