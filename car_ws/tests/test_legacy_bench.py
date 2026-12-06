from pathlib import Path
import sys
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from serial_test import LegacyDecoder, legacy_command, legacy_offset

class LegacyBenchTests(unittest.TestCase):
    def test_commands_and_offset_bytes(self):
        self.assertEqual(legacy_command(2), bytes.fromhex('ab 02 fd 55'))
        self.assertEqual(legacy_command(1), bytes.fromhex('ab 01 fe 55'))
        self.assertEqual(legacy_offset(-30), bytes.fromhex('aa ff e2 00 00 55'))
        with self.assertRaises(ValueError): legacy_offset(101)
        with self.assertRaises(ValueError): legacy_command(3)

    def test_partial_noise_and_resync_without_fake_ack(self):
        d=LegacyDecoder()
        self.assertEqual(d.feed(bytes.fromhex('00 bb 02 00')),[])
        rows=d.feed(bytes.fromhex('00 00 00 55 bb 01 ff ff 00 02 55'))
        self.assertEqual(rows[0]['speeds_le'],(0,0))
        self.assertEqual(rows[1]['speeds_be'],(-1,2))
        self.assertNotIn('fault',rows[0])
        self.assertNotIn('last_command',rows[0])

if __name__=='__main__': unittest.main()
