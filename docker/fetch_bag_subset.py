#!/usr/bin/env python3
"""Extract a few small topics from the 12.6 GB SIAR experiment bag over HTTP
without downloading it, using HTTP multi-range requests against the rosbag v2.0
index (chunks are uncompressed).

Extracted: /odom (nav_msgs/Odometry, subsampled), /up/rgb/image_raw/compressed
(only the std_msgs/Header part of each message: seq + stamp, enough for the
repo's fake_detector.py label player). Output: a pickle consumed by make_bag.py.

usage: fetch_bag_subset.py URL OUT.pkl [start_s] [end_s] [odom_every]
"""
import struct, sys, pickle, urllib.request, re, time
from concurrent.futures import ThreadPoolExecutor

URL = sys.argv[1]; OUT = sys.argv[2]
T_START = float(sys.argv[3]) if len(sys.argv) > 3 else 945.0
T_END = float(sys.argv[4]) if len(sys.argv) > 4 else 1e9
ODOM_EVERY = int(sys.argv[5]) if len(sys.argv) > 5 else 5
ODOM_TOPIC, IMG_TOPIC = '/odom', '/up/rgb/image_raw/compressed'

def fields(b):
    d = {}; i = 0
    while i < len(b):
        l = struct.unpack_from('<i', b, i)[0]; i += 4
        k, v = b[i:i+l].split(b'=', 1); i += l; d[k.decode()] = v
    return d

def get(rng_list, tries=5):
    """Fetch a list of (a,b) inclusive ranges; returns dict a->bytes."""
    hdr = 'bytes=' + ','.join('%d-%d' % r for r in rng_list)
    for t in range(tries):
        try:
            req = urllib.request.Request(URL, headers={'Range': hdr, 'User-Agent': 'bag-subset/1.0'})
            with urllib.request.urlopen(req, timeout=120) as r:
                ctype = r.headers.get('Content-Type', ''); body = r.read()
                cr = r.headers.get('Content-Range')
            break
        except Exception as e:
            print('retry', e, file=sys.stderr); time.sleep(2 + 3 * t)
    else:
        raise RuntimeError('fetch failed')
    parts = []  # (start, bytes)
    if 'multipart/byteranges' in ctype:
        bnd = re.search(r'boundary=(\S+)', ctype).group(1).encode()
        for seg in body.split(b'--' + bnd)[1:]:
            if seg.startswith(b'--'): break
            h, _, data = seg.partition(b'\r\n\r\n')
            m = re.search(rb'Content-Range: bytes (\d+)-(\d+)/', h, re.I)
            a, b = int(m.group(1)), int(m.group(2))
            parts.append((a, data[:b - a + 1]))
    else:
        a = int(re.search(r'bytes (\d+)-', cr).group(1)); parts.append((a, body))
    out = {}
    for a, b in rng_list:
        for s, d in parts:
            if s <= a and b < s + len(d):
                out[a] = d[a - s:b - s + 1]; break
        else:
            raise RuntimeError('range %d-%d missing' % (a, b))
    return out

def get_many(ranges, per=150, threads=6):
    batches = [ranges[i:i+per] for i in range(0, len(ranges), per)]
    res = {}
    with ThreadPoolExecutor(threads) as ex:
        for k, d in enumerate(ex.map(get, batches)):
            res.update(d)
            if k % 20 == 0: print('  batch %d/%d' % (k + 1, len(batches)), file=sys.stderr, flush=True)
    return res

# 1. bag header -> index_pos ; index section -> connections + chunk infos
h = get([(0, 4095)])[0]
hl = struct.unpack_from('<i', h, 13)[0]
index_pos = struct.unpack('<q', fields(h[17:17+hl])['index_pos'])[0]
req = urllib.request.Request(URL, method='HEAD'); size = int(urllib.request.urlopen(req).headers['Content-Length'])
buf = get([(index_pos, size - 1)])[index_pos]
conns = {}; chunks = []; i = 0
while i < len(buf):
    l = struct.unpack_from('<i', buf, i)[0]; hd = fields(buf[i+4:i+4+l]); i += 4 + l
    l = struct.unpack_from('<i', buf, i)[0]; d = buf[i+4:i+4+l]; i += 4 + l
    if hd['op'][0] == 7:
        dd = fields(d); c = struct.unpack('<i', hd['conn'])[0]
        conns[c] = dict(topic=hd['topic'].decode(), type=dd['type'].decode(), md5=dd['md5sum'].decode(),
                        defn=dd['message_definition'].decode())
    elif hd['op'][0] == 6:
        st = struct.unpack('<II', hd['start_time']); n = struct.unpack('<i', hd['count'])[0]
        cc = dict(struct.unpack_from('<ii', d, 8 * k) for k in range(n))
        chunks.append(dict(pos=struct.unpack('<q', hd['chunk_pos'])[0], start=st[0] + st[1] * 1e-9, counts=cc))
t0 = chunks[0]['start']
print('bag: %d chunks, %d connections' % (len(chunks), len(conns)), file=sys.stderr)
odom_c = [c for c, v in conns.items() if v['topic'] == ODOM_TOPIC][0]
img_c = [c for c, v in conns.items() if v['topic'] == IMG_TOPIC][0]

# 2. per-chunk IndexData records (they sit right before the next chunk)
sel = [k for k, ch in enumerate(chunks) if T_START - 5 <= ch['start'] - t0 <= T_END]
rngs = []
for k in sel:
    nxt = chunks[k + 1]['pos'] if k + 1 < len(chunks) else index_pos
    isz = sum(55 + 12 * n for n in chunks[k]['counts'].values())
    rngs.append((nxt - isz, nxt - 1))
print('fetching index records of %d chunks (%.1f MB)' % (len(sel), sum(b - a + 1 for a, b in rngs) / 1e6), file=sys.stderr)
idx = get_many(rngs)
want = []  # (abs_offset, conn, t)
for k, (a, b) in zip(sel, rngs):
    d = idx[a]; j = 0; dstart = chunks[k]['pos'] + 49
    while j < len(d):
        l = struct.unpack_from('<i', d, j)[0]; hd = fields(d[j+4:j+4+l]); j += 4 + l
        l = struct.unpack_from('<i', d, j)[0]; body = d[j+4:j+4+l]; j += 4 + l
        c = struct.unpack('<i', hd['conn'])[0]
        if c not in (odom_c, img_c): continue
        for e in range(len(body) // 12):
            s, ns, off = struct.unpack_from('<IIi', body, 12 * e)
            if T_START <= s + ns * 1e-9 - t0 <= T_END:
                want.append((dstart + off, c, s, ns))
want.sort()
odom = [w for w in want if w[1] == odom_c][::ODOM_EVERY]; img = [w for w in want if w[1] == img_c]
print('messages: %d odom (every %d), %d image headers' % (len(odom), ODOM_EVERY, len(img)), file=sys.stderr)

# 3. message records: header len(4)+hdr(38)+data len(4) then data
rngs = [(o, o + 46 + 760) for o, _, _, _ in odom] + [(o, o + 46 + 64) for o, _, _, _ in img]
raw = get_many(sorted(rngs))
msgs = []
for o, c, s, ns in odom + img:
    r = raw[o]; l = struct.unpack_from('<i', r, 0)[0]
    dl = struct.unpack_from('<i', r, 4 + l)[0]; data = r[8 + l:8 + l + dl]
    if c == odom_c and len(data) < dl:
        data = get([(o + 8 + l, o + 8 + l + dl - 1)])[o + 8 + l]
    msgs.append((c, s, ns, data))   # image data truncated: header only
msgs.sort(key=lambda m: (m[1], m[2]))
pickle.dump(dict(conns={c: conns[c] for c in (odom_c, img_c)}, msgs=msgs, t0=t0), open(OUT, 'wb'), protocol=2)
print('wrote %s: %d messages' % (OUT, len(msgs)), file=sys.stderr)
