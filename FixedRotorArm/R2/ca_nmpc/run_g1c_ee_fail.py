import json
import shutil
import stage3_nmpc as n
import stage3_closed_loop as s

m = n.NMPC(use_ee=True)
logs, summ = s.run_case("G1-C", 4.0, m)
shutil.copy("/root/r2/ca/runs/stage3/G1-C.pkl", "/root/r2/ca/runs/stage3/G1-C_EE_FAIL.pkl")
shutil.copy("/root/r2/ca/runs/stage3/G1-C_pass_noee.pkl", "/root/r2/ca/runs/stage3/G1-C.pkl")
print(json.dumps(summ, indent=2))
