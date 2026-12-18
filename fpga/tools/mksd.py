#!/usr/bin/env python3
"""SD card image for the IOS device processor (fw/ios_fw.c): the Peripheral Expander's devices and the
DD-29 disks of a simulator configuration, each device's medium in a partition of its own.

  mksd.py <config> <run directory> <image> [--epoch SECONDS] [--verbose]

  block 0      MBR: a partition per tape or disk, from block 2048, 1 MiB aligned; with more than four,
               the first three are primary and the rest logical partitions in an extended fourth (DOS:
               an EBR, 1 MiB before each)
  block 1      the device table (fw/ios_fw.c load_table): "CRAYIOS1", the device count, the clock's
               time at power on (seconds since 2000-01-01 00:00, local time), the expander's IOP node and
               channel, then 32 bytes a device
  partitions   a tape: the .tap file with the configuration's pokes applied (PokedTapFile_c); a disk: its
               image (a missing image is an empty disk, as IopExpDiskAmpexDM980_c::Create makes it)

The image is written sparse.  Anything in the configuration's expander this does not know how to put
on the card stops it (no device is left out without saying so)."""
import argparse, os, re, struct, sys, time, calendar

ap = argparse.ArgumentParser()
ap.add_argument('config'); ap.add_argument('rundir'); ap.add_argument('image')
ap.add_argument('--epoch', type=int, help='clock time at power on, seconds since 2000-01-01 (default: now, local)')
ap.add_argument('--verbose', action='store_true', help='the firmware logs every expander operation')
a = ap.parse_args()

def die(msg):
    sys.exit(f'mksd: {msg}')

# ---------------------------------------------------------------- the configuration's syntax
def parse(text):
    """[(key, [values] | [children])] -- a block's value is a list of (key, value) pairs, marked by type."""
    toks = []
    for ln, line in enumerate(text.splitlines(), 1):
        line = line.split(';')[0]
        for t in re.findall(r'"[^"]*"|\{|\}|[^\s{}"]+', line):
            toks.append((ln, t))
        toks.append((ln, '\n'))
    pos = 0
    def block(top):
        nonlocal pos
        out = []
        while pos < len(toks):
            ln, t = toks[pos]
            if t == '\n':
                pos += 1; continue
            if t == '}':
                if top: die(f'line {ln}: unmatched }}')
                pos += 1; return out
            if t == '{': die(f'line {ln}: block without a name')
            pos += 1
            if pos < len(toks) and toks[pos][1] == '{':
                pos += 1
                out.append((t, Block(block(False))))
            else:
                # INFO syntax (boost::property_tree): a key and at most one value; more on the line are
                # further keys
                val = ''
                if pos < len(toks) and toks[pos][1] not in ('\n', '}', '{'):
                    val = toks[pos][1]; pos += 1
                out.append((t, val))
        if not top: die('unterminated block')
        return out
    return Block(block(True))

class Block(list):
    def get(self, key, default=None):
        for k, v in self:
            if k == key: return v
        return default
    def need(self, key):
        v = self.get(key)
        if v is None: die(f'missing {key}')
        return v
    def find(self, key):
        """every block named key, depth first, with the path to it"""
        for k, v in self:
            if isinstance(v, Block):
                if k == key: yield [k], v
                for p, b in v.find(key): yield [k] + p, b

def num(s): return int(s, 0) if not re.fullmatch(r'0[0-7]+', s) else int(s, 8)
def flag(s, default):
    if s is None: return default
    if s.lower() in ('yes', 'true', '1', 'on'): return True
    if s.lower() in ('no', 'false', '0', 'off'): return False
    die(f'not a yes/no value: {s}')

cfg = parse(open(a.config).read())
exps = list(cfg.find('Expander'))
if len(exps) != 1: die(f'{len(exps)} expanders in the configuration; the firmware serves one')
path, exp = exps[0]
# .../Iops/<n>/Channels/Expander: the cluster's IOP nodes are its IOPs in order (0, 1, 3 -> nodes 0, 1, 2)
iops = None
for p, b in cfg.find('Iops'):
    iops = b
# the cluster's IOP nodes (rtl/iop/iop_cluster.sv IOP_IDS): IOPs 0, 1 and 3; the DIOP (2) is not built
NODE_OF = {'0': 0, '1': 1, '3': 2}
iop_num = path[path.index('Iops') + 1]
if iop_num not in NODE_OF: die(f'the expander is on IOP {iop_num}, which the FPGA does not have')
node = NODE_OF[iop_num]
iop = iops.get(iop_num)
burst = num(iop.get('InstructionBurstSize', '1'))
exp_chan = num(exp.need('ChannelIdx'))
if num(exp.get('DeviceCount', '64')) != 64: die('DeviceCount other than 64')
if flag(exp.get('UseDummyDevices'), False): die('UseDummyDevices is not supported')

# ---------------------------------------------------------------- the devices
T_TAPE, T_AMPEX, T_PRINTER, T_CLOCK, T_DUMMY, T_DD29, T_CONC = 1, 2, 3, 4, 5, 6, 7
devs, media = [], []          # media: (bytes, source) per partition
for kind, d in exp.need('Devices'):
    intr = num(d.need('Interrupt'))
    if intr >= 16: die(f'{kind}: interrupt {intr} too large')
    e = dict(type=0, chan=0, chan2=0, intr=intr, part=0xff, flags=0, node=0, p=[0, 0, 0, 0], lba=0, bytes=0)
    if kind == 'Tape':
        e.update(type=T_TAPE, chan=num(d.need('ChannelIdx')))
        if flag(d.get('ReadOnly'), False): e['flags'] |= 1
        name = d.need('Tape')
        data = bytearray(open(os.path.join(a.rundir, name), 'rb').read())
        pokes = d.get('Pokes', Block())
        for tname, files in pokes:
            if tname != name: die(f'pokes for {tname}, which is not the mounted tape {name}')
            # file index -> {byte offset in the file's data: value}
            pk = {}
            for fidx, items in files:
                for addr, p in items:
                    size = num(p.need('Size')); val = num(p.need('Value'))
                    if size not in (1, 2, 4, 8): die('poke size must be 1, 2, 4 or 8')
                    be = flag(p.get('BigEndien'), True)
                    for k in p:
                        if k[0] not in ('Size', 'Value', 'BigEndien'): die(f'poke: unknown {k[0]}')
                    off = num(addr) * size
                    bs = val.to_bytes(size, 'big' if be else 'little')
                    for i, c in enumerate(bs):
                        pk.setdefault(num(fidx), {})[off + i] = c
            # walk the tape: records, tape marks; offsets count data bytes from the file's start
            pos, fidx, fofs, done = 0, 0, 0, set()
            while pos + 4 <= len(data):
                n = struct.unpack_from('<I', data, pos)[0]; pos += 4
                if n == 0:
                    fidx += 1; fofs = 0; continue
                for o, c in pk.get(fidx, {}).items():
                    if fofs <= o < fofs + n:
                        data[pos + o - fofs] = c; done.add((fidx, o))
                pos += n + 4; fofs += n
            want = {(f, o) for f, m in pk.items() for o in m}
            if want - done: die(f'pokes outside the tape: {sorted(want - done)[:4]}')
        e['part'] = len(media); e['bytes'] = len(data); media.append(bytes(data))
    elif kind == 'AmpexDM980Disk':
        e.update(type=T_AMPEX, chan=num(d.need('ChannelIdx')))
        h, s, t, ss = (num(d.get(k, v)) for k, v in (('Heads', '5'), ('Sectors', '35'), ('Tracks', '823'), ('SectorSize', '512')))
        if flag(d.get('ReadOnly'), False): e['flags'] |= 1
        e['p'] = [h, s, t, ss]
        size = h * s * t * ss
        name = os.path.join(a.rundir, d.need('ImageFileName'))
        img = open(name, 'rb').read() if os.path.exists(name) else b''
        if len(img) > size: die(f'{name}: {len(img)} bytes, more than the disk\'s {size}')
        e['part'] = len(media); e['bytes'] = size; media.append(img if img else size)
    elif kind == 'Printer':
        e.update(type=T_PRINTER, chan=num(d.need('ChannelIdx')))
    elif kind == 'Clock':
        prim = num(d.need('PrimaryChannelIdx'))
        req = num(d.get('RequestChannelIdx', str(prim + 1)))
        resp = num(d.get('ResponseChannelIdx', str(prim)))
        if resp != prim: die('clock: a response channel other than the primary one')
        e.update(type=T_CLOCK, chan=resp, chan2=req)
        if flag(d.get('YearLimit'), True): e['flags'] |= 2
        # ResponseTimeout counts the expander's ticks: an IOP burst each, about 4 clocks an instruction
        e['p'][0] = num(d.get('ResponseTimeout', '100')) * burst * 4
    elif kind == 'Dummy':
        e.update(type=T_DUMMY, chan=num(d.need('ChannelIdx')))
    else:
        die(f'device type {kind} is not supported by the firmware')
    devs.append(e)
# the DD-29s: channels of the cluster's IOPs
for iname, iblk in iops:
    for kind, c in iblk.get('Channels', Block()):
        if kind != 'DD29': continue
        if iname not in NODE_OF: die(f'a DD-29 on IOP {iname}, which the FPGA does not have')
        e = dict(type=T_DD29, chan=num(c.need('ChannelIdx')), chan2=0, intr=0, part=len(media), flags=0, node=NODE_OF[iname],
                 p=[num(c.get(k, v)) for k, v in (('Heads', '10'), ('Sectors', '18'), ('Tracks', '823'), ('SectorSize', '4096'))],
                 lba=0, bytes=0)
        if flag(c.get('ReadOnly'), False): e['flags'] |= 1
        size = e['p'][0] * e['p'][1] * e['p'][2] * e['p'][3]
        name = os.path.join(a.rundir, c.need('ImageFileName'))
        img = open(name, 'rb').read() if os.path.exists(name) else b''
        if len(img) > size: die(f'{name}: {len(img)} bytes, more than the disk\'s {size}')
        e['bytes'] = size
        media.append(img if img else size)
        devs.append(e)
# the concentrators: a pair of channels of a cluster IOP; the firmware has no station behind them
# (as the simulator with nothing connected to its port)
for iname, iblk in iops:
    for kind, c in iblk.get('Channels', Block()):
        if kind != 'CONC': continue
        if iname not in NODE_OF: die(f'a concentrator on IOP {iname}, which the FPGA does not have')
        devs.append(dict(type=T_CONC, chan=num(c.need('InputChannelIdx')), chan2=num(c.need('OutputChannelIdx')), intr=0,
                         part=0xff, flags=0, node=NODE_OF[iname], p=[0, 0, 0, 0], lba=0, bytes=0))
if len(devs) > 16: die('more than 16 devices')
if sum(e['type'] == T_DD29 for e in devs) > 10: die('more than 10 DD-29s')
if len(media) > 16: die('more than 16 partitions')

# ---------------------------------------------------------------- the card
def align(n): return (n + 2047) // 2048 * 2048
def entry(buf, i, typ, start, blocks):
    struct.pack_into('<B3sB3sII', buf, 446 + 16 * i, 0, b'\xfe\xff\xff', typ, b'\xfe\xff\xff', start, blocks)
def ptype(i): return 0x7f if any(e['part'] == i and e['type'] == T_TAPE for e in devs) else 0xda
nprim = len(media) if len(media) <= 4 else 3
lba = 2048
parts, ebrs = [], {}        # parts: (lba, blocks) of each medium
mbr = bytearray(512)
ext_base = 0
for i, m in enumerate(media):
    n = m if isinstance(m, int) else len(m)
    blocks = (n + 511) // 512
    if i == nprim:
        ext_base = lba
    if i >= nprim:
        ebrs[i] = lba; lba += 2048           # the EBR, then the partition 1 MiB on
    parts.append((lba, blocks))
    lba += align(blocks)
total = lba
for i, (start, blocks) in enumerate(parts):
    if i < nprim:
        entry(mbr, i, ptype(i), start, blocks)
if len(media) > nprim:
    entry(mbr, 3, 0x0f, ext_base, total - ext_base)
mbr[510:512] = b'\x55\xaa'
# partition numbers: 1..nprim primary, then 5, 6, ... logical (the device table counts from 0: 4 is the
# first logical partition)
pnum = {i: (i if i < nprim else 4 + i - nprim) for i in range(len(media))}
for e in devs:
    if e['part'] != 0xff:
        e['lba'] = parts[e['part']][0]; e['part'] = pnum[e['part']]
ebr_blocks = {}
logical = [i for i in range(len(media)) if i >= nprim]
for k, i in enumerate(logical):
    b = bytearray(512)
    entry(b, 0, ptype(i), parts[i][0] - ebrs[i], parts[i][1])
    if k + 1 < len(logical):
        j = logical[k + 1]
        entry(b, 1, 0x05, ebrs[j] - ext_base, parts[j][0] + align(parts[j][1]) - ebrs[j])
    b[510:512] = b'\x55\xaa'
    ebr_blocks[ebrs[i]] = b
if a.epoch is None:
    t = time.localtime()
    epoch = calendar.timegm(t) - calendar.timegm((2000, 1, 1, 0, 0, 0, 0, 0, 0))
else:
    epoch = a.epoch
tab = bytearray(512)
tab[0:8] = b'CRAYIOS1'
struct.pack_into('<IIBBB', tab, 8, len(devs), epoch, node, exp_chan, 1 if a.verbose else 0)
for i, e in enumerate(devs):
    struct.pack_into('<8B4III', tab, 32 + 32 * i, e['type'], e['chan'], e['chan2'], e['intr'], e['part'], e['flags'], e['node'], 0,
                     *e['p'], e['lba'], e['bytes'])
with open(a.image, 'wb') as f:
    f.truncate(total * 512)
    f.write(mbr); f.write(tab)
    for at, b in ebr_blocks.items():
        f.seek(at * 512); f.write(b)
    for (start, blocks), m in zip(parts, media):
        if not isinstance(m, int):
            # sparse: megabytes of zeros are skipped
            for o in range(0, len(m), 1 << 20):
                chunk = m[o:o + (1 << 20)]
                if chunk.count(0) != len(chunk):
                    f.seek(start * 512 + o); f.write(chunk)
names = {T_TAPE: 'tape', T_AMPEX: 'disk', T_PRINTER: 'printer', T_CLOCK: 'clock', T_DUMMY: 'dummy', T_DD29: 'DD-29',
         T_CONC: 'concentrator (no station)'}
for e in devs:
    where = f', partition {e["part"] + 1} at block {e["lba"]}, {e["bytes"]} bytes' if e['part'] != 0xff else ''
    on = f'IOP node {e["node"]} channel ' if e['type'] in (T_DD29, T_CONC) else ''
    if e['type'] == T_CONC: on += f'{e["chan"]:03o}/'; e = dict(e, chan=e['chan2'])
    print(f'mksd: {on}{e["chan"]:03o} {names[e["type"]]}{where}')
print(f'mksd: {a.image}: {total} blocks, expander on IOP node {node} channel {exp_chan:03o}')
