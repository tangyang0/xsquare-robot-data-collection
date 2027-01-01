import time, struct, collections, sys
from xsquare_data.recording.runstream import stream, close_stream
from xsquare_data.recording.topics import topics

p = stream()
counts = collections.defaultdict(list)
start = time.time()
while time.time() - start < float(sys.argv[1]):
    i, t, r, x, n = struct.unpack("<BQQII", p.stdout.read(25))
    extra = p.stdout.read(x)
    raw = p.stdout.read(n)
    if not counts[i] and x:
        print(topics[i][0], struct.unpack("<" + "d" * (x // 8), extra))
    counts[i].append(t)
close_stream(p)
for i, (name, *_) in enumerate(topics):
    a = counts[i]
    print(
        name,
        len(a),
        round((len(a) - 1) * 1e9 / (a[-1] - a[0]), 2)
        if len(a) > 1 and a[-1] > a[0]
        else 0,
        round(max([0] + [y - x for x, y in zip(a, a[1:])]) / 1e6),
    )
