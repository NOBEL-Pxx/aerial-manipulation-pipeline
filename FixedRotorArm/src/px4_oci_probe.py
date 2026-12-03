import json, urllib.request

repo = "px4io/px4-sitl"
tag = "v1.18.0"
token_url = f"https://auth.docker.io/token?service=registry.docker.io&scope=repository:{repo}:pull"
tok = json.load(urllib.request.urlopen(token_url, timeout=20))["token"]
headers = {"Authorization": f"Bearer {tok}", "Accept": "application/vnd.docker.distribution.manifest.v2+json,application/vnd.oci.image.manifest.v1+json,application/vnd.docker.distribution.manifest.list.v2+json,application/vnd.oci.image.index.v1+json"}
url = f"https://registry-1.docker.io/v2/{repo}/manifests/{tag}"
req = urllib.request.Request(url, headers=headers)
data = json.load(urllib.request.urlopen(req, timeout=30))
print("mediaType", data.get("mediaType"))
if "manifests" in data:
    for m in data["manifests"]:
        print(m["platform"], m["digest"])
else:
    print("config", data["config"])
    total = 0
    for l in data["layers"]:
        total += l["size"]
        print(l["size"], l["digest"], l["mediaType"])
    print("total", total)
