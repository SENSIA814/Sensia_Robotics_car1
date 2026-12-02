import ctypes as C
import fcntl
import os
import subprocess
from pathlib import Path

U8, U16, U32 = C.c_uint8, C.c_uint16, C.c_uint32


class Frame(C.Structure):
    _fields_ = [('id',U32),('timestamp',U32),('time_flag',U8),('send_type',U8),
                ('remote',U8),('extended',U8),('length',U8),('data',U8*8),('reserved',U8*3)]


class Config(C.Structure):
    _fields_ = [('code',U32),('mask',U32),('reserved',U32),('filter',U8),
                ('timing0',U8),('timing1',U8),('mode',U8)]


class Board(C.Structure):
    _fields_ = [('hardware',U16),('firmware',U16),('driver',U16),('interface',U16),
                ('irq',U16),('can_count',U8),('serial',C.c_char*20),
                ('hardware_type',C.c_char*40),('reserved',U16*4)]


class Adapter:
    def __init__(self, library, enable_motion=False):
        expected_serial = os.environ.get('HT_CAN_SERIAL', '').strip()
        if not expected_serial:
            raise ValueError('Set HT_CAN_SERIAL to the expected USB2CAN serial number')
        self.enable_motion = enable_motion
        self.started = self.opened = False
        self.tx_count = 0
        self.returns = {}
        self.lock = None
        assert C.sizeof(Frame)==24 and C.sizeof(Config)==16 and C.sizeof(Board)==80
        matches=[]
        for p in Path('/sys/bus/usb/devices').iterdir():
            try:
                if (p/'idVendor').read_text().strip()=='04d8' and (p/'idProduct').read_text().strip()=='0053':
                    matches.append(f"/dev/bus/usb/{int((p/'busnum').read_text()):03d}/{int((p/'devnum').read_text()):03d}")
            except FileNotFoundError: pass
        if len(matches)!=1 or not os.access(matches[0],os.R_OK|os.W_OK):
            raise RuntimeError('Exactly one writable USB2CAN required')
        self.usb_node=matches[0]
        owner=subprocess.run(['fuser',self.usb_node],capture_output=True,text=True,timeout=3)
        if owner.returncode!=1:raise RuntimeError('USB device may already be owned by another process')
        try: fd=os.open('/tmp/ht_s600_usbcan.lock',os.O_RDWR|os.O_NOFOLLOW)
        except FileNotFoundError: fd=os.open('/tmp/ht_s600_usbcan.lock',os.O_RDWR|os.O_CREAT|os.O_EXCL|os.O_NOFOLLOW,0o600)
        self.lock=os.fdopen(fd,'r+')
        fcntl.flock(self.lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        self.lib=C.CDLL(str(Path(library).resolve()))
        signatures={'VCI_FindUsbDevice2':[C.POINTER(Board)],
                    'VCI_OpenDevice':[U32,U32,U32], 'VCI_CloseDevice':[U32,U32],
                    'VCI_InitCAN':[U32,U32,U32,C.POINTER(Config)],'VCI_StartCAN':[U32,U32,U32],
                    'VCI_ResetCAN':[U32,U32,U32],
                    'VCI_Receive':[U32,U32,U32,C.POINTER(Frame),U32,C.c_int32]}
        if enable_motion: signatures['VCI_Transmit']=[U32,U32,U32,C.POINTER(Frame),U32]
        for name,args in signatures.items():
            f=getattr(self.lib,name);f.argtypes=args;f.restype=U32
        try:
            # Keep the proven vendor sequence: enumeration prepares SDK device
            # records; calling OpenDevice directly returned UINT32_MAX here.
            boards=(Board*50)()
            self.call('VCI_FindUsbDevice2',boards)
            self.serial=boards[0].serial.decode(errors='replace')
            if self.serial!=expected_serial:raise RuntimeError('Unexpected adapter serial; refusing this session')
            self.call('VCI_OpenDevice',4,0,0,accepted=(0,1));self.opened=True
            cfg=Config(0,0xFFFFFFFF,0,1,0,0x1C,0)
            self.call('VCI_InitCAN',4,0,0,C.byref(cfg))
            self.call('VCI_StartCAN',4,0,0);self.started=True
        except Exception:
            self.close();raise
        self.buffer=(Frame*256)()

    def call(self,name,*args,accepted=(1,)):
        value=getattr(self.lib,name)(*args);self.returns[name]=value
        if value not in accepted:raise RuntimeError(f'{name} returned {value:#x}')
        return value

    def receive(self):
        n=self.lib.VCI_Receive(4,0,0,self.buffer,len(self.buffer),2)
        if n>len(self.buffer):raise RuntimeError(f'VCI_Receive returned {n:#x}')
        return [(f.id,bytes(f.data)) for f in self.buffer[:n]
                if not f.extended and not f.remote and f.length==8 and f.id<=0x7FF]

    def transmit(self,payload):
        if not self.enable_motion:raise RuntimeError('Transmit disabled in preflight')
        if len(payload)!=8:raise ValueError('Expected 8-byte payload')
        f=Frame();f.id=1;f.length=8;f.data[:]=payload
        count=self.lib.VCI_Transmit(4,0,0,C.byref(f),1)
        if count!=1:raise RuntimeError(f'VCI_Transmit sent {count} frames, expected 1')
        self.tx_count+=1

    def close(self):
        if getattr(self,'started',False):
            self.returns['VCI_ResetCAN']=self.lib.VCI_ResetCAN(4,0,0);self.started=False
        if getattr(self,'opened',False):
            self.returns['VCI_CloseDevice']=self.lib.VCI_CloseDevice(4,0);self.opened=False
        if self.lock:self.lock.close();self.lock=None
