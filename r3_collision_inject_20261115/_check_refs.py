import re
from pypdf import PdfReader

D = r"C:\Users\Administrator\Doubao\chats\2026-10-30\new-chat\RSS_papers"

CASES = [
    ("MPCC++", D + r"\RSS2024_109_MPCC_time_optimal_flight_safety.pdf",
     [r"80\s*km/h", r"\b80\b", r"gate", r"100\s*%"]),
    ("ViSafe", D + r"\RSS2025_02_ViSafe_vision_safety_detect_and_avoid.pdf",
     [r"\b144\b", r"closing", r"km/h"]),
]

for name, path, pats in CASES:
    print("=" * 78)
    print("FILE:", name)
    reader = PdfReader(path)
    print("pages:", len(reader.pages))
    rx = re.compile("|".join(pats), re.I)
    seen = set()
    for i, page in enumerate(reader.pages):
        try:
            txt = page.extract_text() or ""
        except Exception:
            continue
        t = re.sub(r"\s+", " ", txt.replace("\n", " "))
        for m in rx.finditer(t):
            s = max(0, m.start() - 120)
            e = min(len(t), m.end() + 120)
            frag = t[s:e]
            key = frag[:70]
            if key in seen:
                continue
            seen.add(key)
            print(f"[p{i+1}] ...{frag}...")
