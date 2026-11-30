# scripts/prepare_small.py
from pathlib import Path

def find_section(lines: list[str], section_name: str) -> int:
    for idx, line in enumerate(lines):
        if line.strip() == section_name:
            return idx
    raise ValueError(
        f"Không tìm thấy thẻ '{section_name}'. "
        f"10 dòng đầu của file:\n" + "\n".join(lines[:10])
    )

def create_small_instances(src_file="data/medium/A-n32-k5.vrp", sizes=(10, 12, 14, 16)):
    raw_lines = Path(src_file).read_text(encoding="utf-8", errors="ignore").splitlines()
    lines = [line.strip() for line in raw_lines if line.strip()]

    # Lấy đúng CAPACITY từ file gốc
    capacity = 100
    for line in lines:
        if line.startswith("CAPACITY"):
            capacity = int(line.split(":")[1].strip())
            break

    coord_idx = find_section(lines, "NODE_COORD_SECTION")
    demand_idx = find_section(lines, "DEMAND_SECTION")
    depot_idx = find_section(lines, "DEPOT_SECTION")

    coords = lines[coord_idx + 1 : demand_idx]
    demands = lines[demand_idx + 1 : depot_idx]

    Path("data/small").mkdir(parents=True, exist_ok=True)
    for n in sizes:
        out = [
            f"NAME : Small-n{n}",
            f"COMMENT : Sub-instance extracted from {Path(src_file).name}",
            "TYPE : CVRP",
            f"DIMENSION : {n}",
            "EDGE_WEIGHT_TYPE : EUC_2D",
            f"CAPACITY : {capacity}",
            "NODE_COORD_SECTION",
            *coords[:n],
            "DEMAND_SECTION",
            *demands[:n],
            "DEPOT_SECTION",
            "1",
            "-1",
            "EOF",
        ]
        dest = Path(f"data/small/Small-n{n}.vrp")
        dest.write_text("\n".join(out) + "\n", encoding="utf-8")
        print(f"[OK] Created {dest}")

if __name__ == "__main__":
    create_small_instances()