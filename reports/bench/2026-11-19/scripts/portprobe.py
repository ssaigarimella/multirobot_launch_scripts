import glob, os, select, termios, time
def hubport(tty):
    d = os.path.realpath('/sys/class/tty/%s/device' % os.path.basename(tty))
    for _ in range(5):
        if os.path.isfile(d + '/idVendor'):
            return os.path.basename(d), open(d + '/idVendor').read().strip() + ':' + open(d + '/idProduct').read().strip()
        d = os.path.dirname(d)
    return '?', '?'
def setraw(fd, baud):
    a = termios.tcgetattr(fd)
    a[0] = 0; a[1] = 0; a[3] = 0
    a[2] = (a[2] & ~termios.CSIZE & ~termios.PARENB & ~termios.CSTOPB & ~termios.CRTSCTS) | termios.CS8 | termios.CLOCAL | termios.CREAD
    a[4] = a[5] = baud
    a[6][termios.VMIN] = 0; a[6][termios.VTIME] = 0
    termios.tcsetattr(fd, termios.TCSANOW, a)
    termios.tcflush(fd, termios.TCIFLUSH)
def listen(fd, secs):
    buf = b''; t1 = time.monotonic() + secs
    while time.monotonic() < t1:
        r, _, _ = select.select([fd], [], [], 0.1)
        if r:
            try: buf += os.read(fd, 4096)
            except OSError: pass
    return buf
def lora_frames(b):
    n = 0; i = 0
    while i + 3 < len(b):
        if b[i] != 0xAA: i += 1; continue
        ln = b[i + 2]
        if i + 3 + ln >= len(b): break
        c = b[i + 1] ^ ln
        for x in b[i + 3:i + 3 + ln]: c ^= x
        if c == b[i + 3 + ln]: n += 1; i += 4 + ln
        else: i += 1
    return n
for tty in sorted(glob.glob('/dev/ttyUSB*')):
    hp, vp = hubport(tty)
    try:
        fd = os.open(tty, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    except OSError as e:
        print('%s hub %s %s OPEN FAILED %s' % (tty, hp, vp, e)); continue
    setraw(fd, termios.B115200); a = listen(fd, 2.5)
    setraw(fd, termios.B921600); b = listen(fd, 4.0)
    os.close(fd)
    print('%s hub %s %s | 115200: %4d B, %2d valid radio frames | 921600: %4d B, %2d x 0x7E, head %s' % (
        tty, hp, vp, len(a), lora_frames(a), len(b), b.count(b'\x7e'), b[:12].hex()))
