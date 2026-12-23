#!/usr/bin/env python3
"""iPad test page: (1) can the iPad run both USB cameras through a hub, (2) how fast does it do the scanner's maths.

    ./.venv/bin/python tools/ipadtest/server.py            then open the printed https:// address in Safari

HTTPS because Safari only gives pages camera access over a secure connection; the certificate is self-signed, so
Safari warns once (Show Details -> visit this website). Every result is saved to tools/camprobe_out/ipadtest/.
The speed test replays real frames of an interleaved recording: JPEG decode, dot finding, laser lines, stereo
points. The rig poses come from the PC's tracker (that step is NOT part of the iPad timing).
"""
import argparse, csv, json, socket, ssl, subprocess, sys, time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT), str(ROOT / "tools")]
HERE, OUT = Path(__file__).resolve().parent, ROOT / "tools" / "camprobe_out" / "ipadtest"
SCAN = ROOT / "runs/real/scan_20261214_205934/raw"
VERSION = 1


def build(scan, first, n):
    """Frames + calibration + the PC's own answers -> bundle.json / bundle.bin."""
    import cv2, numpy as np
    import dottrack as D, realscan as RS
    cv2.setNumThreads(1)
    t = {"A": [], "B": []}
    for name, _, ts, fn in csv.reader(open(scan / "frames.csv")):
        t[name].append((float(ts), fn))
    tb = np.array([x[0] for x in t["B"]])
    pairs = []
    for ts, fn in t["A"]:
        j = int(np.argmin(np.abs(tb - ts)))
        if abs(tb[j] - ts) <= 10:
            pairs.append((fn, t["B"][j][1]))
    pairs = pairs[first:first + n]
    rc = D.Rect()
    sc = D.Scanner(rc)
    sc.online, sc.interleave = False, True
    st, blob, off, frames, ms = rc.st, [], 0, [], 0.0

    def add(b):
        nonlocal off
        blob.append(b)
        off += len(b)
        return [off - len(b), len(b)]
    maps = {}
    for k, m in (("A", st.mA), ("B", st.mB)):
        maps[k] = [add(m[0].astype("<i2").tobytes()), add(m[1].astype("<u2").tobytes())]
    for fa, fb in pairs:
        ja, jb = (scan / "A" / fa).read_bytes(), (scan / "B" / fb).read_bytes()
        t0 = time.perf_counter()
        ga, gb = (cv2.imdecode(np.frombuffer(j, np.uint8), cv2.IMREAD_GRAYSCALE) for j in (ja, jb))
        nd = [len(D.detect_dots(g)[0]) for g in (ga, gb)]
        ms += time.perf_counter() - t0
        delta = float(sc.delta)
        sc.process(ga, gb)
        f = dict(a=add(ja), b=add(jb), dots=nd, kind=sc.last_kind, delta=delta, n=sc.n_frames)
        if sc.last_kind == "laser":
            t0 = time.perf_counter()
            pa, pb = (RS.laser_peaks(st.rect(g, k), D.LASER_THRESH_DARK) for g, k in ((ga, "A"), (gb, "B")))
            if delta and len(pb):
                pb[:, 1] = np.round(pb[:, 1] + rc.f * delta)
                pb = pb[(pb[:, 1] >= 0) & (pb[:, 1] < RS.H)]
            L = RS.triangulate(RS.match_rows(pa, pb, st, zmin=D.Z_RANGE[0], zmax=D.Z_RANGE[1]), st)
            ms += time.perf_counter() - t0
            f.update(pts=len(L), mean=L.mean(0).tolist() if len(L) else None)
        frames.append(f)
    for f in frames:
        r = sc.rec.get(f["n"])
        f["T"] = np.asarray(r["T"]).tolist() if r else None
    meta = dict(version=VERSION, W=RS.W, H=RS.H, maps=maps, Q=st.Q.tolist(), f=float(st.f), base=float(st.base),
                sign=float(st.sign), z=list(D.Z_RANGE), thresh=D.LASER_THRESH_DARK, seg=D.DOT_SEG, peak=D.DOT_PEAK,
                area=list(D.DOT_AREA), ring=list(D.RING), ring_max=D.RING_MAX, planes=[
                    [np.asarray(p).tolist(), float(c)] for p, c in (sc.planes or [])],
                frames=frames, pc_ms=1000 * ms / len(pairs), scan=scan.parent.name, size=off)
    (OUT / "bundle.bin").write_bytes(b"".join(blob))
    (OUT / "bundle.json").write_text(json.dumps(meta))


def cert(ips):
    crt, key = OUT / "cert.pem", OUT / "key.pem"
    san = ",".join(["DNS:localhost"] + [f"IP:{i}" for i in ips])
    tag = OUT / "cert.san"
    if not (crt.exists() and key.exists() and tag.exists() and tag.read_text() == san):
        subprocess.run(["openssl", "req", "-x509", "-newkey", "rsa:2048", "-nodes", "-days", "300", "-keyout", key,
                        "-out", crt, "-subj", "/CN=scanner-ipad-test", "-addext", f"subjectAltName={san}",
                        "-addext", "extendedKeyUsage=serverAuth"], check=True, capture_output=True)
        key.chmod(0o600)
        tag.write_text(san)
    return crt, key


class Handler(BaseHTTPRequestHandler):
    FILES = {"/": (HERE / "index.html", "text/html; charset=utf-8"),
             "/bundle.json": (OUT / "bundle.json", "application/json"),
             "/bundle.bin": (OUT / "bundle.bin", "application/octet-stream")}

    def log_message(self, *a):
        pass

    def send(self, code, body, kind="text/plain"):
        self.send_response(code)
        self.send_header("Content-Type", kind)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        p, k = self.FILES.get(self.path.split("?")[0], (None, None))
        if p is None:
            return self.send(404, b"not found")
        if self.path.startswith("/?") or self.path == "/":
            print("page opened by", self.client_address[0], flush=True)
        self.send(200, p.read_bytes(), k)

    def do_POST(self):
        n = int(self.headers.get("Content-Length", 0))
        if self.path != "/report" or n > 1_000_000:
            return self.send(400, b"no")
        try:
            r = json.loads(self.rfile.read(n))
            name = "speed" if r["test"] == "speed" else "cameras"
        except (ValueError, KeyError, TypeError):
            return self.send(400, b"bad json")
        fn = OUT / f"{name}_{time.strftime('%Y%m%d_%H%M%S')}.json"
        fn.write_text(json.dumps(r, indent=1))
        print(f"\n{name} result -> {fn}\n  " + "\n  ".join(map(str, r.get("lines", []))), flush=True)
        self.send(200, b"saved")


class Server(ThreadingHTTPServer):
    daemon_threads = True
    request_queue_size = 64
    ctx = None

    def finish_request(self, request, client_address):      # handshake in the worker thread, not the accept loop
        if not self.ctx:
            return super().finish_request(request, client_address)
        ip = client_address[0]
        request.settimeout(30)
        try:
            first = request.recv(1, socket.MSG_PEEK)
        except OSError as e:
            return print(f"{ip}: connected but sent nothing ({e})", flush=True)
        if not first:
            return
        if first != b"\x16":                                # not TLS: opened as http:// -> send it to https://
            print(f"{ip}: opened as http://, redirecting to https://", flush=True)
            host = request.getsockname()
            request.recv(65536)
            request.sendall(f"HTTP/1.1 302 Found\r\nLocation: https://{host[0]}:{host[1]}/\r\n"
                            "Content-Length: 0\r\nConnection: close\r\n\r\n".encode())
            return
        try:
            tls = self.ctx.wrap_socket(request, server_side=True)
        except OSError as e:
            return print(f"{ip}: secure connection not completed ({e}) - normal once, while Safari shows its "
                         "certificate warning", flush=True)
        try:
            super().finish_request(tls, client_address)
        finally:                                            # wrap_socket took the socket over: close it cleanly here
            try:
                tls.settimeout(2)
                tls.unwrap()
            except (OSError, ValueError):
                pass
            tls.close()

    def handle_error(self, request, client_address):
        if not isinstance(sys.exc_info()[1], OSError):
            super().handle_error(request, client_address)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", type=int, default=8766)
    ap.add_argument("--scan", type=Path, default=SCAN, help="raw folder of an interleaved recording")
    ap.add_argument("--first", type=int, default=1000)
    ap.add_argument("--n", type=int, default=200, help="frame pairs in the speed test")
    ap.add_argument("--rebuild", action="store_true")
    ap.add_argument("--http", action="store_true", help="plain http on localhost only (for testing the page itself)")
    a = ap.parse_args()
    OUT.mkdir(parents=True, exist_ok=True)
    if a.rebuild or not (OUT / "bundle.json").exists() or \
            json.loads((OUT / "bundle.json").read_text()).get("version") != VERSION:
        print("preparing the frames (once, ~15 s) ...", flush=True)
        build(a.scan, a.first, a.n)
    if a.http:
        srv, ips = Server(("127.0.0.1", a.port), Handler), ["localhost"]
    else:
        out = subprocess.run(["hostname", "-I"], capture_output=True, text=True).stdout.split()
        ips = [i for i in out if i.startswith(("192.168.", "10.", "100."))]
        srv = Server(("0.0.0.0", a.port), Handler)
        srv.ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
        srv.ctx.load_cert_chain(*cert(ips))
    for i in ips:
        print(f"open on the iPad:  {'http' if a.http else 'https'}://{i}:{a.port}/", flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
