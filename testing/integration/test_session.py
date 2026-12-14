import unittest
from types import SimpleNamespace
import yaml
import session


class SessionTest(unittest.TestCase):
    def test_device_limits(self):
        services = yaml.safe_load((session.ROOT/'compose.yaml').read_text())['services']
        for name, spec in services.items():
            self.assertTrue(spec['read_only'])
            self.assertFalse(spec.get('privileged'))
            self.assertEqual(spec['restart'], 'no')
            self.assertNotIn('ttyTHS', str(spec))
            self.assertNotIn('docker.sock', str(spec))
            if name in ('vision', 'safety-test', 'rehearsal', 'navigation-test'):
                self.assertEqual(spec['network_mode'], 'none')
                self.assertNotIn('devices', spec)

    def test_modes(self):
        args = SimpleNamespace(action='start', target='red bag', seconds=60,
                               port=8767, layout='corner')
        self.assertIn('--hallway', session.command(args, 'test'))
        args.action = 'rehearse'
        self.assertEqual(session.command(args, 'test')[-2:], ['find red bag', 'corner'])
        args.action = 'navigation-test'
        self.assertIn('navigation_view.py',session.command(args, 'test')[4])
        args.action = 'mapping'
        self.assertIn('--passive-map',session.command(args,'test'))
        args.action = 'mission'
        with self.assertRaises(ValueError):
            session.command(args, 'test')
