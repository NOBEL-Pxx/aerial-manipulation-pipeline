import zipfile, sys
z = zipfile.ZipFile(sys.argv[1])
names = z.namelist()
print(len(names))
print("\n".join(n for n in names if n.startswith("code/")))
print("---top---")
print("\n".join(sorted({"/".join(n.split("/")[:2]) for n in names})))
