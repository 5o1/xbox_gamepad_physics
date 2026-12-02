"""Fetch primary sources via an existing SSH profile; no local proxy is used.

Run: python fetch_primary.py SSH_PROFILE URL OUTPUT [URL OUTPUT ...]
The node first resolves a real IPv4 address with AliDNS DoH, then tries direct
HTTPS. Only transport/server failure permits its localhost:17891 fallback.
Source responses stay in memory on the node, so no remote temp files are made.
"""
import json
from pathlib import Path
import subprocess
import sys

profile, *pairs = sys.argv[1:]
jobs = list(zip(pairs[::2], pairs[1::2]))
remote = r'''
import concurrent.futures, json, os, subprocess, urllib.parse
for k in list(os.environ):
    if k.lower().endswith("proxy"): os.environ.pop(k)
jobs = JOBS
def fetch(job):
    url, output = job
    host = urllib.parse.urlparse(url).hostname
    dns = subprocess.run(["curl", "--noproxy", "*", "-fsS", "--connect-timeout", "5", "--max-time", "10", "https://223.5.5.5/resolve?name="+host+"&type=A"], capture_output=True)
    answers = json.loads(dns.stdout).get("Answer", []) if dns.returncode == 0 else []
    ip = next((a["data"] for a in answers if a["type"] == 1), None)
    base = ["curl", "-sSL", "--connect-timeout", "5", "--max-time", "20", "-w", "\n%{http_code}"]
    direct = ["--noproxy", "*"] + (["--resolve", host+":443:"+ip] if ip else [])
    r = subprocess.run(base+direct+[url], capture_output=True)
    body, _, status = r.stdout.rpartition(b"\n")
    log = {"url":url, "real_ip":ip, "direct_code":status.decode(), "direct_exit":r.returncode, "direct_error":r.stderr.decode()}
    if r.returncode or status not in [b"200", b"404"]:
        r = subprocess.run(base+["--proxy", "http://127.0.0.1:17891", url], capture_output=True)
        body, _, status = r.stdout.rpartition(b"\n")
        log.update(proxy_code=status.decode(), proxy_exit=r.returncode, proxy_error=r.stderr.decode())
    return {"output":output, "body":body.decode() if status == b"200" else None, "log":log}
print(json.dumps(list(concurrent.futures.ThreadPoolExecutor(3).map(fetch, jobs))))
'''.replace("JOBS", repr(jobs))
r = subprocess.run([profile, "--tailscale", "--wohint", "python3 -"], input=remote,
                   text=True, capture_output=True, timeout=180)
if r.returncode:
    raise RuntimeError(r.stderr)
records = json.loads(r.stdout)
logs = []
for record in records:
    output = Path(record["output"])
    if record["body"] is not None:
        output.parent.mkdir(parents=True, exist_ok=True)
        output.write_text(record["body"])
    logs.append(record["log"])
    print(output, record["log"], flush=True)
logpath = Path(__file__).parent/"evidence/network.jsonl"
with logpath.open("a") as f:
    for log in logs: f.write(json.dumps(log)+"\n")
