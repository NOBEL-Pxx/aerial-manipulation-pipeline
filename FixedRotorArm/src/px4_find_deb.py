import json, glob, urllib.request

for page in range(1, 6):
    url = f"https://api.github.com/repos/PX4/PX4-Autopilot/releases/456209945/assets?per_page=100&page={page}"
    req = urllib.request.Request(url, headers={"User-Agent": "px4-find"})
    try:
        data = json.load(urllib.request.urlopen(req, timeout=20))
    except Exception as e:
        print("ERR", page, e)
        continue
    print("page", page, len(data))
    for x in data:
        name = x["name"]
        if name.endswith(".deb") or "sitl" in name.lower() or "gazebo" in name.lower():
            print(name, x["size"], x["browser_download_url"])
