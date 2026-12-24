#!/usr/bin/env python3
"""Fetch the topics LIO-EKF uses from one complete M2DGR sequence (street_08).

The published rosbag is 31.2 GB, mostly camera images. This script reads the index of the
remote bag and downloads, with HTTP range requests, every message of the LiDAR and IMU
topics (5.4 GB) over the full duration. The message records are copied unchanged into
a new, smaller bag. Only the Python standard library is needed.

usage: python3 fetch_data.py <data_dir>      (safe to interrupt and run again)
"""
import concurrent.futures
import http.client
import http.cookiejar
import pathlib
import re
import struct
import sys
import threading
import time
import urllib.error
import urllib.request

# The first link published by the dataset authors (README of SJTU-ViSYS/M2DGR until 2025).
BAG_URL = ("https://sjtueducn-my.sharepoint.com/:u:/g/personal/594666_sjtu_edu_cn/"
           "EdgojePkM2ZNszS6JM80D90B-2q68wWQ1vZijzeaH-IQrw?e=iwVIiX&download=1")
GT_URL = "https://media.githubusercontent.com/media/SJTU-ViSYS/M2DGR/main/GT/street_08.txt"
NAME = "street_08"
TOPICS = ("/velodyne_points", "/handsfree/imu")
MAGIC = b"#ROSBAG V2.0\n"
CHUNK_HEAD = 49     # bytes from the chunk record start to its data (compression=none)
THREADS = 4
TRIES = 12
_local = threading.local()
_bytes = [0]
_lock = threading.Lock()


def opener(renew=False):
    """Return this thread's opener; the share link sets an anonymous session cookie."""
    if renew or not hasattr(_local, "opener"):
        jar = http.cookiejar.CookieJar()
        _local.opener = urllib.request.build_opener(urllib.request.HTTPCookieProcessor(jar))
    return _local.opener


def request(url, ranges):
    """GET byte ranges [(first, last)]; return {first: bytes} and the total size."""
    spec = "bytes=" + ",".join(f"{a}-{b}" for a, b in ranges)
    for attempt in range(TRIES):
        try:
            req = urllib.request.Request(url, headers={"Range": spec})
            with opener(renew=attempt > 0).open(req, timeout=120) as res:
                body, ctype = res.read(), res.headers.get("Content-Type", "")
                crange, status = res.headers.get("Content-Range", ""), res.status
            if status != 206:
                raise OSError(f"HTTP {status} instead of 206")
            with _lock:
                _bytes[0] += len(body)
            parts, total = split(body, ctype, crange)
            if all(len(parts.get(a, b"")) == b - a + 1 for a, b in ranges):
                return parts, total
            raise OSError("short answer")
        except urllib.error.HTTPError as err:
            wait = int(err.headers.get("Retry-After") or 0) or 5 * (attempt + 1)
            print(f"  HTTP {err.code}, waiting {wait} s", flush=True)
        except (OSError, ValueError, http.client.HTTPException) as err:  # also a cut connection
            wait = 5 * (attempt + 1)
            print(f"  {err}, waiting {wait} s", flush=True)
        time.sleep(wait)
    raise SystemExit("[fetch] the server kept failing; run the script again to resume")


def split(body, ctype, crange):
    """Split a 206 answer (plain or multipart/byteranges) into its ranges."""
    found = re.match(r"bytes (\d+)-(\d+)/(\d+)", crange)
    if found:
        return {int(found[1]): body}, int(found[3])
    if "multipart/byteranges" not in ctype:
        raise ValueError("not a byte-range answer")
    parts, pos, total = {}, 0, 0
    pattern = re.compile(rb"content-range: *bytes (\d+)-(\d+)/(\d+)", re.I)
    while True:
        head = pattern.search(body, pos)
        if not head:
            return parts, total
        first, last, total = (int(v) for v in head.groups())
        start = body.index(b"\r\n\r\n", head.end()) + 4
        pos = start + last - first + 1
        parts[first] = body[start:pos]


def fields(header):
    """Parse the header fields of a bag record."""
    out, i = {}, 0
    while i < len(header):
        size = struct.unpack_from("<I", header, i)[0]
        key, value = header[i + 4:i + 4 + size].split(b"=", 1)
        out[key.decode()] = value
        i += 4 + size
    return out


def record(buf, i):
    """Read the record at offset i; return header fields, data and the next offset."""
    size = struct.unpack_from("<I", buf, i)[0]
    head = fields(buf[i + 4:i + 4 + size])
    i += 4 + size
    size = struct.unpack_from("<I", buf, i)[0]
    return head, buf[i + 4:i + 4 + size], i + 4 + size


def make_record(data, **items):
    """Serialise one bag record."""
    head = b""
    for key, value in items.items():
        field = key.encode() + b"=" + value
        head += struct.pack("<I", len(field)) + field
    return struct.pack("<I", len(head)) + head + struct.pack("<I", len(data)) + data


def u32(value):
    """Little-endian uint32."""
    return struct.pack("<I", value)


def batches(spans, max_ranges, max_bytes):
    """Group spans so that each request stays small."""
    group, size = [], 0
    for span in spans:
        length = span[1] - span[0] + 1
        if group and (len(group) >= max_ranges or size + length > max_bytes):
            yield group
            group, size = [], 0
        group.append(span)
        size += length
    if group:
        yield group


def fetch_all(spans, cache, label, max_ranges=60, max_bytes=8_000_000):
    """Download spans in parallel, one cache file per request; yield (first, bytes) in order."""
    cache.mkdir(parents=True, exist_ok=True)
    groups = list(batches(spans, max_ranges, max_bytes))

    def job(number):
        path = cache / f"{number:06d}"
        want = sum(b - a + 1 for a, b in groups[number])
        if path.exists() and path.stat().st_size == want:
            return
        parts, _ = request(BAG_URL, groups[number])
        temp = path.with_suffix(".tmp")
        temp.write_bytes(b"".join(parts[a] for a, _ in groups[number]))
        temp.rename(path)

    with concurrent.futures.ThreadPoolExecutor(THREADS) as pool:
        for done, _ in enumerate(pool.map(job, range(len(groups))), 1):
            if done % 100 == 0 or done == len(groups):
                print(f"[fetch] {label}: {done}/{len(groups)} requests, "
                      f"{_bytes[0] / 1e9:.2f} GB received", flush=True)
    for number, group in enumerate(groups):
        data, i = (cache / f"{number:06d}").read_bytes(), 0
        for first, last in group:
            yield first, data[i:i + last - first + 1]
            i += last - first + 1


def read_index(cache):
    """Return the connection records, the chunk list and the end of the chunk section."""
    cache.mkdir(parents=True, exist_ok=True)
    path = cache / "index"
    head, total = request(BAG_URL, [(0, 4200)])
    end = struct.unpack("<Q", record(head[0], len(MAGIC))[0]["index_pos"])[0]
    if not path.exists() or path.stat().st_size != total - end:
        path.write_bytes(request(BAG_URL, [(end, total - 1)])[0][end])
    tail, i, conns, chunks = path.read_bytes(), 0, {}, []
    while i < len(tail):
        start = i
        items, data, i = record(tail, i)
        if items["op"] == b"\x07":
            conns[struct.unpack("<I", items["conn"])[0]] = (items["topic"].decode(), tail[start:i])
        elif items["op"] == b"\x06":
            counts = dict(struct.iter_unpack("<II", data))
            chunks.append((struct.unpack("<Q", items["chunk_pos"])[0], counts))
    chunks.sort(key=lambda c: c[0])
    print(f"[fetch] {NAME}: remote bag {total / 1e9:.1f} GB, {len(chunks)} chunks", flush=True)
    return conns, chunks, end


def message_spans(conns, chunks, end, cache):
    """Locate the wanted message records with the per-chunk index records."""
    wanted = {c for c, (topic, _) in conns.items() if topic in TOPICS}
    tails, limits = [], {}
    for n, (pos, counts) in enumerate(chunks):
        if wanted & set(counts):
            stop = chunks[n + 1][0] if n + 1 < len(chunks) else end
            first = stop - sum(55 + 12 * c for c in counts.values())
            tails.append((first, stop - 1))
            limits[first] = pos + CHUNK_HEAD
    spans = []
    for first, data in fetch_all(tails, cache / "chunk_index", "index records"):
        i, entries = 0, []
        while i < len(data):
            items, body, i = record(data, i)
            if items["op"] != b"\x04":
                raise SystemExit("[fetch] unexpected record in the bag index")
            conn = struct.unpack("<I", items["conn"])[0]
            entries += [(struct.unpack_from("<I", body, k + 8)[0], conn)
                        for k in range(0, len(body), 12)]
        entries.sort()
        base = limits[first]
        stops = [e[0] for e in entries[1:]] + [first - base]
        spans += [(base + off, base + stop - 1)
                  for (off, conn), stop in zip(entries, stops) if conn in wanted]
    return wanted, spans


def write_bag(path, conns, wanted, messages):
    """Write the records, unchanged, into a new uncompressed bag; return counts per topic."""
    totals = dict.fromkeys(wanted, 0)
    infos = []

    def head(index_pos, count):
        data = make_record(b"", op=b"\x03", index_pos=struct.pack("<Q", index_pos),
                           conn_count=u32(len(wanted)), chunk_count=u32(count))
        pad = 4096 - len(data)
        return data[:-4] + u32(pad) + b" " * pad

    with open(path, "wb") as out:
        out.write(MAGIC + head(0, 0))
        chunk, index, known = bytearray(), {}, set()

        def flush():
            if not chunk:
                return
            times = [t for entries in index.values() for t, _ in entries]
            infos.append((out.tell(), min(times), max(times), {c: len(e) for c, e in index.items()}))
            out.write(make_record(bytes(chunk), op=b"\x05", compression=b"none",
                                  size=u32(len(chunk))))
            for conn, entries in index.items():
                body = b"".join(struct.pack("<II", *t) + u32(off) for t, off in entries)
                out.write(make_record(body, op=b"\x04", ver=u32(1), conn=u32(conn),
                                      count=u32(len(entries))))
            chunk.clear()
            index.clear()

        for _, raw in messages:
            items, _, size = record(raw, 0)
            conn = struct.unpack("<I", items["conn"])[0]
            # A connection record, which the index does not list, may follow the message.
            extra = record(raw, size)[0]["op"] if size < len(raw) else b"\x07"
            if items["op"] != b"\x02" or conn not in wanted or extra != b"\x07":
                raise SystemExit("[fetch] a downloaded record is not the expected message")
            if conn not in known:
                chunk += conns[conn][1]
                known.add(conn)
            index.setdefault(conn, []).append((struct.unpack("<II", items["time"]), len(chunk)))
            chunk += raw[:size]
            totals[conn] += 1
            if len(chunk) > 768 * 1024:
                flush()
        flush()
        index_pos = out.tell()
        for conn in sorted(wanted):
            out.write(conns[conn][1])
        for pos, first, last, counts in infos:
            body = b"".join(struct.pack("<II", c, n) for c, n in counts.items())
            out.write(make_record(body, op=b"\x06", ver=u32(1), chunk_pos=struct.pack("<Q", pos),
                                  start_time=struct.pack("<II", *first),
                                  end_time=struct.pack("<II", *last), count=u32(len(counts))))
        out.seek(len(MAGIC))
        out.write(head(index_pos, len(infos)))
    return {conns[c][0]: n for c, n in totals.items()}


def main():
    """Download the ground truth and the two topics."""
    if len(sys.argv) != 2:
        raise SystemExit(__doc__)
    data = pathlib.Path(sys.argv[1])
    data.mkdir(parents=True, exist_ok=True)
    truth, bag = data / f"{NAME}_gt.txt", data / f"{NAME}_lidar_imu.bag"
    if not truth.exists():
        with urllib.request.urlopen(GT_URL, timeout=120) as res:  # nosec B310 (fixed https URL)
            truth.write_bytes(res.read())
    if bag.exists():
        print(f"[fetch] {bag} is already there")
        return
    cache = data / f"{NAME}_parts"
    conns, chunks, end = read_index(cache)
    wanted, spans = message_spans(conns, chunks, end, cache)
    print(f"[fetch] {len(spans)} messages, {sum(b - a + 1 for a, b in spans) / 1e9:.2f} GB", flush=True)
    temp = bag.with_suffix(".tmp")
    got = write_bag(temp, conns, wanted, fetch_all(spans, cache / "messages", "messages"))
    want = {conns[c][0]: sum(n.get(c, 0) for _, n in chunks) for c in wanted}
    if got != want:
        raise SystemExit(f"[fetch] incomplete: {got} instead of {want}")
    temp.rename(bag)
    for path in sorted(cache.rglob("*"), reverse=True):
        path.rmdir() if path.is_dir() else path.unlink()
    cache.rmdir()
    print(f"[fetch] {bag}: {got} (complete), {_bytes[0] / 1e9:.2f} GB received")


if __name__ == "__main__":
    main()
