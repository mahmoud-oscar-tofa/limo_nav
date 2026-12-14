"""Loopback HTTP test using a private fake supervisor, no ROS or hardware."""
import http.client
from pathlib import Path
import tempfile
import threading
import unittest
from unittest.mock import patch

import hallway
import mission_stop


class StopTest(unittest.TestCase):
    def test_scoped_stop(self):
        with tempfile.TemporaryDirectory() as root, patch.object(
                mission_stop.tempfile, 'gettempdir', return_value=root):
            board = hallway.Board('observe','black box',300,None)
            with hallway.ThreadingHTTPServer(('127.0.0.1',0),hallway.Handler) as server:
                server.board = board
                threading.Thread(target=server.serve_forever,daemon=True).start()
                try:
                    def post(path='/stop', header='viewer'):
                        conn = http.client.HTTPConnection(*server.server_address, timeout=2)
                        conn.request('POST', path, headers={'X-Limo':header})
                        response = conn.getresponse()
                        response.read()
                        conn.close()
                        return response.status
                    self.assertEqual(post(),403)
                    board.stop_enabled = True
                    self.assertEqual(post(),503)
                    run = Path(root)/(mission_stop.PREFIX+'test')
                    run.mkdir(mode=0o700)
                    beat = run/'heartbeat'
                    beat.touch()
                    self.assertEqual(board.report()['stop'],'available')
                    self.assertEqual(post(header=''),403)
                    self.assertEqual(post('/resume'),403)
                    self.assertFalse((run/mission_stop.STOP).exists())
                    self.assertEqual(post(),200)
                    self.assertEqual(post(),200)
                    self.assertEqual(board.report()['stop'],'requested')
                    beat.unlink()
                    self.assertEqual(post(),503)
                    self.assertEqual(board.report()['stop'],'unavailable')
                finally:
                    server.shutdown()
