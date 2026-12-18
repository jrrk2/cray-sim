#!/usr/bin/env python3
"""A terminal for the FPGA's IOS consoles on the UART, in place of picocom.

The board's UART carries every console's output, tagged CR LF "[k] " when the speaker changes
(k: the console's number, or F for the firmware: rtl/xmp_system.sv).  The IOS consoles write the
IOP terminal's control codes; this translates them to ANSI as the simulator's console does
(simulator/sim_lib/iop_console.cpp, IopConsole_c::ChannelTO_c::DoIo), with an escape state of
its own per console, so the CRAY STATION's full-screen display shows on an ANSI terminal:

    ESC = r c   cursor address (row, column: offset by ' ')   ESC *  clear the screen
    ESC T       erase to the end of the line                  ESC R  delete a line
    ESC j / k   reverse video on / off                        ESC n / o  flashing on / off
    ESC G A..K  box-drawing characters                        ^L     cursor right
    DEL         eaten (the first of DEL BS SP BS)

Keyboard: passed to the board as typed (ESC and a digit chooses the console input goes to, as the
FPGA has it), except that backspace (^H or DEL) is sent as DEL, as the simulator maps it, and
LF is dropped.  Ctrl-] quits.

Tags: 'auto' (the default) shows them, except while the screen belongs to a console that has
used cursor addressing (their CR LF would scramble its display); 'on' always; 'off' never.
"""
import argparse, os, select, sys, termios, tty

try:
    import serial
except ImportError:
    sys.exit('ioscon: needs pyserial (pip install pyserial, or apt install python3-serial)')

DEFAULT_PORT = '/dev/serial/by-id/usb-Silicon_Labs_CP2103_USB_to_UART_Bridge_Controller_0001-if00-port0'
TAG = b'\r\n['                      # then the source, '] ', 6 bytes in all

BOX = {'A': 0x6c, 'B': 0x6b, 'C': 0x6d, 'D': 0x6a, 'E': 0x77, 'F': 0x75,
       'G': 0x74, 'H': 0x76, 'I': 0x71, 'J': 0x78, 'K': 0x6e}
SIMPLE = {'T': '\x1b[0K', '*': '\x1b[2J', 'R': '\x1b[1M', 'j': '\x1b[7m',
          'k': '\x1b[27m', 'n': '\x1b[5m', 'o': '\x1b[25m'}


class Console:
    """One console's output translation: ChannelTO_c's fn 014, byte by byte."""
    def __init__(self, raw=False):
        self.esc = ''
        self.raw = raw              # the firmware: passed through
        self.screen = False         # has used cursor addressing or clear screen

    def put(self, b):
        if self.raw:
            return chr(b)
        ch = chr(b & 0x7f)
        e = self.esc
        if not e:
            if ch == '\x1b':
                self.esc = ch; return ''
            if ch == '\x0c':
                return '\x1b[1C'
            if ch == '\x7f':
                return ''
            return ch
        if len(e) == 1:
            if ch in SIMPLE:
                self.esc = ''
                if ch == '*': self.screen = True
                return SIMPLE[ch]
            if ch in '=G':
                self.esc += ch; return ''
            self.esc = ''; return e + ch
        if len(e) == 2:
            if e[1] == 'G':
                self.esc = ''
                return '\x1b(0' + chr(BOX[ch]) + '\x1b(B' if ch in BOX else e + ch
            if e[1] == '=':
                self.esc += ch; return ''
            self.esc = ''; return e + ch
        # len 3: ESC = r, and now c
        row, col = ord(e[2]) - 0x20 + 1, ord(ch) - 0x20 + 1
        self.esc = ''; self.screen = True
        return f'\x1b[{row};{col}H'


class Demux:
    """The UART's byte stream: the tags taken out (and shown, or not), each source's bytes through
    its own Console."""
    def __init__(self, tags='auto'):
        self.tags = tags
        self.cons = {}
        self.cur = '?'              # until the first tag: not known (started mid-stream), so translated
        self.pend = b''             # the start of what may be a tag, cut by a read

    def con(self, k):
        if k not in self.cons: self.cons[k] = Console(raw=(k == 'F'))
        return self.cons[k]

    def _emit(self, bs):
        c = self.con(self.cur)
        return ''.join(c.put(b) for b in bs)

    def _tag(self, k):
        prev, self.cur = self.cur, k
        if self.tags == 'on' or (self.tags == 'auto' and not self.con(k).screen and not self.con(prev).screen):
            return f'\r\n\x1b[2m[{k}]\x1b[22m '
        return ''

    @staticmethod
    def _is_tag(t):
        """t (up to 6 bytes from a CR): 1 a tag, 0 not one, None too short to tell."""
        for j, b in enumerate(t):
            if j < 3 and b != TAG[j]: return 0
            if j == 3 and chr(b) not in '0123456789F': return 0
            if j == 4 and b != 0x5d: return 0
            if j == 5 and b != 0x20: return 0
        return 1 if len(t) == 6 else None

    def feed(self, data):
        buf, self.pend = self.pend + data, b''
        out, start, i = [], 0, 0
        while True:
            i = buf.find(b'\r', i)
            if i < 0: break
            t = self._is_tag(buf[i:i + 6])
            if t is None:
                self.pend = buf[i:]; out.append(self._emit(buf[start:i])); return ''.join(out)
            if t:
                out.append(self._emit(buf[start:i])); out.append(self._tag(chr(buf[i + 3])))
                i += 6; start = i
            else:
                i += 1
        out.append(self._emit(buf[start:]))
        return ''.join(out)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('port', nargs='?', default=DEFAULT_PORT)
    ap.add_argument('-b', '--baud', type=int, default=115200)
    ap.add_argument('--tags', choices=('auto', 'on', 'off'), default='auto')
    ap.add_argument('--log', help='append the raw bytes from the board to this file')
    a = ap.parse_args()

    ser = serial.Serial(a.port, a.baud, bytesize=8, parity='N', stopbits=1, timeout=0,
                        xonxoff=False, rtscts=False)
    log = open(a.log, 'ab') if a.log else None
    dm = Demux(a.tags)
    out = sys.stdout

    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    out.write(f'ioscon: {a.port} at {a.baud}; Ctrl-] quits\r\n')
    out.flush()
    try:
        tty.setraw(fd)
        while True:
            r, _, _ = select.select([ser.fileno(), fd], [], [])
            if ser.fileno() in r:
                data = ser.read(4096)
                if data:
                    if log: log.write(data); log.flush()
                    out.write(dm.feed(data))
                    out.flush()
            if fd in r:
                k = os.read(fd, 1024)
                if b'\x1d' in k:
                    k = k[:k.index(b'\x1d')]
                    if k: ser.write(k.replace(b'\x08', b'\x7f').replace(b'\n', b''))
                    break
                ser.write(k.replace(b'\x08', b'\x7f').replace(b'\n', b''))
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)
        out.write('\x1b[0m\r\nioscon: closed\r\n')
        out.flush()
        if log: log.close()


if __name__ == '__main__':
    main()
