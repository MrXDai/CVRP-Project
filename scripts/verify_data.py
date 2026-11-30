# scripts/verify_data.py
from pathlib import Path

for folder in ["data/small", "data/medium", "data/large"]:
    print(f"=== {folder} ===")
    for vrp in sorted(Path(folder).glob("*.vrp")):
        text = vrp.read_text(encoding="utf-8")
        has_euc = "EUC_2D" in text
        sol = vrp.with_suffix(".sol")
        bks = "N/A"
        if sol.exists():
            for line in sol.read_text(encoding="utf-8").splitlines():
                if line.strip().startswith("Cost"):
                    bks = line.split()[1]
        print(f"  {vrp.name:<15} | EUC_2D: {has_euc} | .sol: {sol.exists()} | BKS: {bks}")