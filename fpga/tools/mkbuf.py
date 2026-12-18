#!/usr/bin/env python3
"""Buffer memory image for the RTL IOP cluster: the BufferImageFiles and BufferMemoryPokes of a
simulator configuration, as $readmemh text (one 64-bit word per line, from word 0).

  mkbuf.py <config> <run directory> <words> > buf.hex

Buffer memory words are big-endian 64-bit words, the parcel at the lowest address in the high
bits; pokes address 16-bit parcels (IopCluster_c: BufferMemAccessByType<IopInt_t>)."""
import re, sys

cfg, rundir, nwords = sys.argv[1], sys.argv[2], int(sys.argv[3], 0)
text = open(cfg).read()

def block(name):
    m = re.search(r'\b' + name + r'\s*\{', text)
    if not m:
        return []
    depth, i, out = 1, m.end(), []
    start = i
    while depth:
        c = text[i]
        depth += (c == '{') - (c == '}')
        i += 1
    for line in text[start:i - 1].splitlines():
        line = line.split(';')[0].strip()
        if line:
            out.append(line.split())
    return out

mem = bytearray(nwords * 8)
for addr, fname in block('BufferImageFiles'):
    data = open(f'{rundir}/{fname}', 'rb').read()
    a = int(addr, 0) * 8
    if a + len(data) > len(mem):
        sys.exit(f'{fname} does not fit in {nwords} words')
    mem[a:a + len(data)] = data
for addr, val in block('BufferMemoryPokes'):
    a = int(addr, 0) * 2
    if a + 2 > len(mem):
        sys.exit(f'poke {addr} outside {nwords} words')
    mem[a:a + 2] = int(val, 0).to_bytes(2, 'big')
last = max((i // 8 for i in range(len(mem)) if mem[i]), default=0)
for w in range(last + 1):
    print(mem[w * 8:w * 8 + 8].hex())
