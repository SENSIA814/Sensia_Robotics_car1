"""Test-only gateway backend. This file NEVER opens hardware."""
from pathlib import Path
import sys
import struct
import time
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from ht_experiment import gateway


class FakeAdapter:
    def __init__(self,library,enable_motion=False):
        self.enabled=enable_motion;self.tx_count=0;self.usb_node='SIMULATED'
        self.returns={'SIMULATION_ONLY':True};self.payload=bytes.fromhex('0101000000000000')
        self.turn_began=None
    def receive(self):
        time.sleep(.003)
        warning='--bms-11-low-speed' in sys.argv
        vx,vy,wz=struct.unpack_from('<hhh',self.payload,2)
        if vx==vy==0 and wz and self.turn_began is None:self.turn_began=time.monotonic()
        elapsed=0. if self.turn_began is None else time.monotonic()-self.turn_began
        angle=int(4500*min(1.,elapsed/.9))  # Test delay only; no real HT geometry.
        reported=self.payload if not (vx==vy==0 and wz and elapsed<.9) else bytes.fromhex('0101000000000000')
        frames=[(0x10,reported),(0x11,bytes.fromhex('f000000000000050')),(0x30,bytes(8)),
                (0x50,bytes.fromhex(('0e' if warning else '0c')+'02f00000002003')),
                (0x52,bytes([0x11 if warning else 0,0,0,0,0,0,0,0]))]
        frames.extend((0x13,struct.pack('<BBh4x',0,wheel,angle)) for wheel in range(1,5))
        return frames
    def transmit(self,payload):
        assert self.enabled
        self.payload=payload;self.tx_count+=1
    def close(self):self.returns['last_simulated_payload']=self.payload.hex()


gateway.Adapter=FakeAdapter
raise SystemExit(gateway.main())
