import json
import stage3_nmpc as n
import stage3_closed_loop as s

m = n.NMPC(use_ee=False)
logs, summ = s.run_case("G1-C", 4.0, m)
print(json.dumps(summ, indent=2))
