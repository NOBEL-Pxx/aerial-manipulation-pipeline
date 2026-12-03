import re, sys, urllib.request

tag = sys.argv[1] if len(sys.argv) > 1 else "v1.18.0"
url = f"https://github.com/PX4/PX4-Autopilot/releases/expanded_assets/{tag}"
req = urllib.request.Request(url, headers={"User-Agent": "Mozilla/5.0"})
try:
    html = urllib.request.urlopen(req, timeout=30).read().decode("utf-8", "replace")
except Exception as e:
    html = getattr(e, "partial", b"").decode("utf-8", "replace")
    print("ERR", type(e).__name__, len(html))
print("len", len(html))
for m in sorted(set(re.findall(r"px4[-_][^\"'<> ]+?\.deb", html))):
    print(m)
for m in sorted(set(re.findall(r"/PX4/PX4-Autopilot/releases/download/[^\"'<> ]+", html))):
    if ".deb" in m:
        print(m)
