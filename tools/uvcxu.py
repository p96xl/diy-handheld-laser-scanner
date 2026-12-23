"""Raw UVC extension-unit access (read-only by default).  python tools/uvcxu.py [dev] [unit]"""
import ctypes, fcntl, os, sys
GET = dict(CUR=0x81, MIN=0x82, MAX=0x83, RES=0x84, LEN=0x85, INFO=0x86, DEF=0x87)
SET_CUR = 0x01
class Q(ctypes.Structure):
    _fields_ = [("unit", ctypes.c_uint8), ("selector", ctypes.c_uint8), ("query", ctypes.c_uint8),
                ("size", ctypes.c_uint16), ("data", ctypes.POINTER(ctypes.c_uint8))]
IOC = (3 << 30) | (ctypes.sizeof(Q) << 16) | (ord('u') << 8) | 0x21

def query(fd, unit, sel, q, size, data=None):
    buf = (ctypes.c_uint8 * max(size, 1))(*(data or []))
    s = Q(unit, sel, q, size, ctypes.cast(buf, ctypes.POINTER(ctypes.c_uint8)))
    fcntl.ioctl(fd, IOC, s)
    return bytes(buf[:size])

def length(fd, unit, sel):
    return int.from_bytes(query(fd, unit, sel, GET["LEN"], 2), "little")

def read(fd, unit, sel, what="CUR"):
    return query(fd, unit, sel, GET[what], length(fd, unit, sel))

def write(fd, unit, sel, data):
    return query(fd, unit, sel, SET_CUR, len(data), list(data))

if __name__ == "__main__":
    dev = sys.argv[1] if len(sys.argv) > 1 else "/dev/video0"
    unit = int(sys.argv[2]) if len(sys.argv) > 2 else 3
    fd = os.open(dev, os.O_RDWR)
    for sel in range(1, 33):
        try:
            n = length(fd, unit, sel)
            info = query(fd, unit, sel, GET["INFO"], 1)[0]
        except OSError:
            continue
        row = [f"sel {sel:2d} len {n:3d} info 0x{info:02x} ({'G' if info & 1 else ''}{'S' if info & 2 else ''})"]
        for w in ("CUR", "DEF", "MIN", "MAX", "RES"):
            try:
                row.append(f"{w}={query(fd, unit, sel, GET[w], n).hex()}")
            except OSError as e:
                row.append(f"{w}=err{e.errno}")
        print("  ".join(row))
