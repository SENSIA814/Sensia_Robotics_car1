"""Read only the desktop state of the seven motion keys; never inject input.

XQueryKeymap does not depend on delivery of a Tk KeyRelease event. It reports
the X server's logical state, not a safety-rated physical switch. A stalled
desktop/control loop must still be covered by the S600 command watchdog.
Reference: https://www.x.org/releases/current/doc/libX11/libX11/libX11.html
"""
import ctypes as C


MOTION_KEYS = frozenset(('space', 'w', 's', 'a', 'd', 'q', 'e'))


class X11KeyState:
    """Own one X connection, used and closed on the GUI thread only."""
    name = 'x11_query_keymap'

    def __init__(self):
        self.lib = C.CDLL('libX11.so.6')
        self.lib.XOpenDisplay.argtypes = [C.c_char_p]
        self.lib.XOpenDisplay.restype = C.c_void_p
        self.lib.XCloseDisplay.argtypes = [C.c_void_p]
        self.lib.XCloseDisplay.restype = C.c_int
        self.lib.XStringToKeysym.argtypes = [C.c_char_p]
        self.lib.XStringToKeysym.restype = C.c_ulong
        self.lib.XKeysymToKeycode.argtypes = [C.c_void_p, C.c_ulong]
        self.lib.XKeysymToKeycode.restype = C.c_ubyte
        self.lib.XQueryKeymap.argtypes = [C.c_void_p, C.POINTER(C.c_ubyte)]
        self.lib.XQueryKeymap.restype = C.c_int
        self.display = self.lib.XOpenDisplay(None)
        if not self.display:
            raise RuntimeError('无法读取当前桌面的按键状态')
        try:
            self.codes = {key: self.lib.XKeysymToKeycode(
                self.display, self.lib.XStringToKeysym(key.encode('ascii')))
                for key in MOTION_KEYS}
            if any(code == 0 for code in self.codes.values()):
                raise RuntimeError('当前键盘映射缺少运动按键')
            self.pressed()  # Fail before enabling, rather than silently fall back.
        except Exception:
            self.close()
            raise

    def pressed(self):
        if not self.display:
            raise RuntimeError('键盘状态连接已关闭')
        bits = (C.c_ubyte * 32)()
        if not self.lib.XQueryKeymap(self.display, bits):
            raise RuntimeError('读取键盘状态失败')
        return {key for key, code in self.codes.items()
                if bits[code // 8] & (1 << (code % 8))}

    def close(self):
        if self.display:
            display, self.display = self.display, None
            self.lib.XCloseDisplay(display)
