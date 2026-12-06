from pathlib import Path
import struct
import sys
import unittest
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'tools'))
from protocol_codec import (encode, encode_pid, encode_sample, Decoder, PID_SET, PID_GET,
                            PID_ACK, PID_VALUE, PID_ERROR, SPEEDS, STATE,
                            SAMPLE_TARGETS, SAMPLE_DUTY, SAMPLE_TIME, COMMAND, START, STOP)
from pid_tune import TuningLink


class Transport:
    def __init__(self):
        self.rx = bytearray()
        self.tx = []
        self.closed = False
        self.values = {(s,c): (2200,500,0)[c] for s in range(2) for c in range(3)}
        self.state = 0
        self.command = STOP
        self.tick = 0

    @property
    def in_waiting(self): return len(self.rx)

    def read(self, count):
        result=bytes(self.rx[:count]); del self.rx[:count]; return result

    def status(self):
        self.rx += encode(SPEEDS, bytes(4))+encode(STATE, bytes((self.state,0,self.command,0)))

    def write(self, frame):
        self.tx.append(frame)
        f=Decoder().feed(frame)[0]
        if f.kind in (PID_GET, PID_SET):
            key=tuple(f.data[:2])
            if f.kind==PID_SET:
                self.values[key]=struct.unpack('<H',f.data[2:])[0]
            self.rx+=encode(PID_VALUE if f.kind==PID_GET else PID_ACK,
                            bytes(key)+struct.pack('<H', self.values[key]))
        elif f.kind==COMMAND:
            self.command=f.data[0]; self.state=1 if self.command==START else 0
            self.status()
        elif f.kind==5:
            self.tick+=40
            self.status()
            self.rx+=encode(SAMPLE_TARGETS,struct.pack('<hh',80,90))
            self.rx+=encode(SAMPLE_DUTY,struct.pack('<HH',300,320))
            self.rx+=encode(SAMPLE_TIME,struct.pack('<I',self.tick))
        return len(frame)

    def close(self): self.closed=True


class PidTuningTests(unittest.TestCase):
    def test_codec_boundaries_and_fixed_point(self):
        self.assertEqual(encode_pid(0,0,2.2),encode(PID_SET,bytes.fromhex('00 00 98 08')))
        self.assertEqual(encode_pid(1,2),encode(PID_GET,bytes((1,2,0,0))))
        for args in ((2,0,1),(0,3,1),(0,0,20.001),(0,1,50.001),(0,2,2.001),
                     (0,0,-1),(0,0,float('nan')),(0,0,float('inf')),(0,0,True)):
            with self.assertRaises(ValueError): encode_pid(*args)
        self.assertEqual(len(encode_sample()),9)

    def test_set_ack_readback_and_get_does_not_start(self):
        port=Transport(); link=TuningLink(port)
        self.assertEqual(link.pid(0,0),2.2)
        self.assertEqual(link.pid(0,0,3.125),3.125)
        self.assertEqual(link.pid(0,0),3.125)
        self.assertEqual(link.pid(1,0),2.2)
        self.assertFalse(any(Decoder().feed(f)[0].kind==COMMAND for f in port.tx))

    def test_firmware_error_and_short_write(self):
        port=Transport(); link=TuningLink(port)
        port.write=lambda frame: (port.rx.extend(encode(PID_ERROR,bytes((PID_SET,0,0,2)))) or len(frame))
        with self.assertRaisesRegex(RuntimeError,'未停车'): link.pid(0,0,3.)
        port.write=lambda frame: 0
        with self.assertRaises(OSError): link.write(encode_sample())

    def test_snapshot_missing_frame_does_not_reuse_old_values(self):
        port=Transport(); link=TuningLink(port)
        link.write(encode_sample()); link.poll()
        self.assertEqual(link.samples[0]['left_pwm'],300)
        self.assertEqual(link.samples[0]['right_target_mm_s'],90)
        port.rx+=encode(SPEEDS,bytes(4))+encode(STATE,bytes((0,0,2,0)))
        port.rx+=encode(SAMPLE_DUTY,bytes(4))+encode(SAMPLE_TIME,struct.pack('<I',80))
        link.poll(); self.assertEqual(len(link.samples),1)
        link.write(encode_sample()); link.poll(); self.assertEqual(len(link.samples),2)

    def test_run_handshake_and_cleanup(self):
        port=Transport(); link=TuningLink(port)
        link.run(80,90,.05)
        self.assertGreater(len(link.samples),0)
        commands=[Decoder().feed(f)[0].data[0] for f in port.tx if Decoder().feed(f)[0].kind==COMMAND]
        self.assertEqual(commands,[STOP,START,STOP])
        link.close(); self.assertTrue(port.closed)
        self.assertEqual(Decoder().feed(port.tx[-1])[0].data[0],STOP)

    def test_no_ack_timeout_sends_no_speed(self):
        port=Transport(); clock=[0.]
        def tick(): clock[0]+=.05; return clock[0]
        link=TuningLink(port,clock=tick)
        port.write=lambda f: (port.tx.append(f) or len(f))
        with self.assertRaises(RuntimeError): link.run(80,80,1)
        self.assertEqual(len(port.tx),1)
        self.assertEqual(Decoder().feed(port.tx[0])[0].data[0],STOP)

if __name__=='__main__': unittest.main()
