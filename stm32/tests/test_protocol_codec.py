from pathlib import Path
import struct
import sys
import unittest
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"tools"))
from protocol_codec import Decoder, encode, encode_command, encode_targets, START, SPEEDS, STATE

class CodecTests(unittest.TestCase):
    def test_fixed_vectors_and_signed_feedback(self):
        self.assertEqual(encode_command(START), bytes.fromhex('aa 55 02 01 00 00 00 03 0d'))
        self.assertEqual(encode_targets(80, 100), bytes.fromhex('aa 55 01 50 00 64 00 35 0d'))
        frames=Decoder().feed(encode(SPEEDS,struct.pack('<hh',-123,456))+encode(STATE,bytes((3,1,2,0))))
        self.assertEqual(frames[0].wheel_speeds(),(-123,456))
        self.assertEqual(frames[1].state(),(3,1,2))

    def test_chunking_and_resynchronization(self):
        packet=encode_command(START)
        for split in range(10):
            decoder=Decoder()
            self.assertEqual(len(decoder.feed(b'noise\xaa'+packet[:split])+decoder.feed(packet[split:])),1)
        for i in range(9):
            bad=bytearray(packet);bad[i]^=1
            self.assertEqual(len(Decoder().feed(bad+packet)),1)
        packet=encode(0xAA,bytes((0xAA,0x55,0x0D,0xFF)))
        self.assertEqual(Decoder().feed(packet)[0].data,bytes((0xAA,0x55,0x0D,0xFF)))

    def test_targets_reject_reverse_and_over_limit(self):
        for left,right in [(-1,0),(0,501),(1.5,1),(True,1)]:
            with self.assertRaises(ValueError):encode_targets(left,right)

if __name__=='__main__':unittest.main()
