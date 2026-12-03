import pathlib

base = pathlib.Path(r"C:\Users\Administrator\Documents\ChatGPT\青苗计划\r3_collision_inject_20261115")
edits = {
 "main.tex": [
  ("a 231-frame offset that shifted every alarm row in an earlier draft",
   "a 231-frame offset that shifts every alarm row when the index is taken from storage"),
  ("the earlier ``stop without contact'' was a property of the log",
   "``stop without contact'' is a property of the log"),
  ("The journal replay, which an earlier account blamed for the first two, is not the cause:",
   "The journal replay is not the cause:"),
  ("the displacement the earlier pair had booked to the corridor",
   "the displacement the paired runs had booked to the corridor"),
  ("An earlier draft of this witness flew 0.70\\,m parallel to a wall at 0.50\\,m clearance and subtracted the 0.645\\,m of braking from the normal clearance, which proves",
   "Flying parallel to a wall at 0.50\\,m clearance and subtracting the full braking distance from the normal clearance proves"),
 ],
 "add_contract.tex": [
  ("the short window was the earlier grid's, adopted before these runs",
   "the short window belongs to the coarse grid, adopted before these runs"),
 ],
}
for name, pairs in edits.items():
    p = base / name
    t = p.read_text(encoding="utf-8")
    for old, new in pairs:
        n = t.count(old)
        print(name, n, old[:55])
        assert n == 1, old[:55]
        t = t.replace(old, new)
    p.write_text(t, encoding="utf-8")
print("done")
