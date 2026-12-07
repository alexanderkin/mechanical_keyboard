"""One-click JLCPCB fabrication & SMT export tool for kb60_revA (KiCad 10).

Exports and verifies all 3 files needed for JLCPCB 4-layer PCB + single-sided
Bottom SMT ordering into `hardware/kb60_revA/fab/`:
  1. kb60_revA_gerber.zip  — 10 Protel-extension Gerbers + PTH/NPTH Excellon drills
  2. CPL_RevA_JLCPCB.csv   — JLCPCB Bottom-side pick-and-place (242 parts matching BOM,
                             excluding hand-soldered U1 by default; K1..K61 centered on SMD pads)
  3. BOM_RevA_JLCPCB.csv   — Copied from `hardware/bom/BOM_RevA_JLCPCB.csv` for convenience

Also runs a pre-export KiCad 10 DRC gate (0 electrical errors, 0 unconnected,
0 isolated_copper) and post-export Gerber/Drill/CPL sanity checks.

Usage:
    python tools/export_fab.py
    python tools/export_fab.py --skip-drc
    python tools/export_fab.py --kicad-cli "D:\\Program Files\\KiCad\\10.0\\bin\\kicad-cli.exe"
"""
import argparse
import csv
import json
import re
import shutil
import subprocess
import sys
import zipfile
from collections import Counter
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))
import beautify_pcb as bp

DEFAULT_PCB = ROOT / "hardware" / "kb60_revA" / "kb60_revA.kicad_pcb"
DEFAULT_BOM = ROOT / "hardware" / "bom" / "BOM_RevA_JLCPCB.csv"
DEFAULT_OUT = ROOT / "hardware" / "kb60_revA" / "fab"

GERBER_LAYERS = (
    "F.Cu,In1.Cu,In2.Cu,B.Cu,"
    "F.Silkscreen,B.Silkscreen,"
    "F.Mask,B.Mask,B.Paste,Edge.Cuts"
)
VALID_ZIP_EXTS = {
    ".gtl", ".g1", ".g2", ".gbl", ".gbp",
    ".gto", ".gbo", ".gts", ".gbs", ".gm1", ".drl",
}
NON_ELECTRICAL_DRC_ALLOW = {
    "npth_inside_courtyard",
    "pth_inside_courtyard",
    "silk_over_copper",
    "lib_footprint_issues",
    "lib_footprint_mismatch",
}


def find_kicad_cli(user_path: str | None) -> Path:
    if user_path:
        p = Path(user_path)
        if p.exists():
            return p
        raise FileNotFoundError(f"Specified kicad-cli not found: {p}")
    candidates = [
        Path(r"D:\Program Files\KiCad\10.0\bin\kicad-cli.exe"),
        Path(r"C:\Program Files\KiCad\10.0\bin\kicad-cli.exe"),
        Path(r"D:\Program Files\KiCad\9.0\bin\kicad-cli.exe"),
        Path(r"C:\Program Files\KiCad\9.0\bin\kicad-cli.exe"),
    ]
    which = shutil.which("kicad-cli")
    if which:
        candidates.insert(0, Path(which))
    for c in candidates:
        if c.exists():
            return c
    raise FileNotFoundError(
        "Could not locate kicad-cli.exe. Pass --kicad-cli PATH explicitly."
    )


def run_cli(cmd: list[str], step_name: str) -> None:
    print(f"[STEP] {step_name}...", flush=True)
    res = subprocess.run(cmd, capture_output=True, text=True, encoding="utf-8", errors="replace")
    if res.returncode != 0:
        print(res.stdout)
        print(res.stderr, file=sys.stderr)
        raise RuntimeError(f"{step_name} failed (exit code {res.returncode})")


def check_drc(kicad: Path, pcb: Path, out_dir: Path) -> None:
    drc_json = out_dir / "_drc_pre_export.json"
    run_cli(
        [
            str(kicad), "pcb", "drc",
            "--refill-zones",
            "--format", "json",
            "--severity-all",
            "--output", str(drc_json),
            str(pcb),
        ],
        "KiCad 10 official DRC pre-export gate (read-only refill)",
    )
    data = json.loads(drc_json.read_text(encoding="utf-8"))
    unconn = data.get("unconnected_items", [])
    violations = data.get("violations", [])
    blocking = [v for v in violations if v["type"] not in NON_ELECTRICAL_DRC_ALLOW]
    counts = Counter(v["type"] for v in violations)
    print(f"  DRC summary: unconnected={len(unconn)}, total={len(violations)}, by_type={dict(counts)}")
    drc_json.unlink(missing_ok=True)
    if unconn or blocking:
        details = [(v["severity"], v["type"], v["description"]) for v in blocking[:10]]
        raise RuntimeError(
            f"DRC GATE FAILED! unconnected={len(unconn)}, blocking_violations={len(blocking)}: {details}"
        )
    print("  [OK] DRC gate passed (0 electrical errors, 0 unconnected, 0 isolated_copper).")


def export_gerbers_and_drills(kicad: Path, pcb: Path, out_dir: Path) -> Path:
    gerb_dir = out_dir / "gerber"
    if gerb_dir.exists():
        shutil.rmtree(gerb_dir)
    gerb_dir.mkdir(parents=True, exist_ok=True)

    run_cli(
        [
            str(kicad), "pcb", "export", "gerbers",
            "--output", str(gerb_dir) + "\\",
            "--layers", GERBER_LAYERS,
            "--exclude-value",
            "--no-x2",
            "--no-netlist",
            "--subtract-soldermask",
            "--precision", "6",
            "--check-zones",
            str(pcb),
        ],
        "Export 10-layer Protel Gerbers",
    )

    run_cli(
        [
            str(kicad), "pcb", "export", "drill",
            "--output", str(gerb_dir) + "\\",
            "--format", "excellon",
            "--drill-origin", "absolute",
            "--excellon-units", "mm",
            "--excellon-zeros-format", "decimal",
            "--excellon-oval-format", "route",
            "--excellon-separate-th",
            str(pcb),
        ],
        "Export separate PTH/NPTH Excellon drills",
    )

    zip_path = out_dir / f"{pcb.stem}_gerber.zip"
    files = sorted(p for p in gerb_dir.iterdir() if p.suffix.lower() in VALID_ZIP_EXTS)
    if len(files) != 12:
        raise RuntimeError(f"Expected 12 Gerber+Drill files, found {len(files)}: {[f.name for f in files]}")
    with zipfile.ZipFile(zip_path, "w", zipfile.ZIP_DEFLATED) as zf:
        for f in files:
            zf.write(f, f.name)
    print(f"  [OK] Packed {len(files)} files -> {zip_path} ({zip_path.stat().st_size:,} bytes)")
    return zip_path


def export_cpl_and_copy_bom(
    kicad: Path, pcb: Path, bom_path: Path, out_dir: Path, include_extra_refs: set[str]
) -> Path:
    raw_cpl = out_dir / f"{pcb.stem}_CPL_raw.csv"
    run_cli(
        [
            str(kicad), "pcb", "export", "pos",
            "--output", str(raw_cpl),
            "--side", "both",
            "--format", "csv",
            "--units", "mm",
            str(pcb),
        ],
        "Export full-board KiCad position CSV (--side both)",
    )

    # Read BOM designators
    bom_refs: set[str] = set()
    with bom_path.open(encoding="utf-8-sig") as fp:
        for row in csv.DictReader(fp):
            for ref in row["Designator"].split(","):
                ref = ref.strip()
                if ref:
                    bom_refs.add(ref)
    target_refs = bom_refs | include_extra_refs

    # Parse actual SMD pad coordinates from PCB to compute exact hot-swap socket centers (K1..K61)
    _, pads, _, _, _, _ = bp.parse_pcb(pcb)
    smd_by_ref: dict[str, list[dict]] = {}
    for p in pads:
        if p["ptype"] == "smd":
            smd_by_ref.setdefault(p["ref"], []).append(p)

    raw_rows = {r["Ref"]: r for r in csv.DictReader(raw_cpl.open(encoding="utf-8-sig"))}
    missing = sorted(target_refs - set(raw_rows.keys()))
    if missing:
        raise RuntimeError(f"Designators missing from KiCad POS export: {missing}")

    def ref_sort_key(ref: str):
        m = re.match(r"([A-Za-z]+)(\d*)", ref)
        return (m[1], int(m[2]) if m[2] else 0) if m else (ref, 0)

    cpl_out = out_dir / "CPL_RevA_JLCPCB.csv"
    with cpl_out.open("w", newline="", encoding="utf-8") as fp:
        w = csv.writer(fp)
        w.writerow(["Designator", "Mid X", "Mid Y", "Layer", "Rotation"])
        for ref in sorted(target_refs, key=ref_sort_key):
            r = raw_rows[ref]
            # Kailh MX hot-swap footprints (K1..K61) have their KiCad origin on the top switch
            # stem hole (~3.86 mm away from the actual bottom SMD socket). Center on SMD pads!
            if ref.startswith("K") and ref in smd_by_ref:
                smds = smd_by_ref[ref]
                px = sum(p["x"] for p in smds) / len(smds)
                py = -sum(p["y"] for p in smds) / len(smds)
            else:
                px = float(r["PosX"])
                py = float(r["PosY"])
            w.writerow([ref, f"{px:.4f}mm", f"{py:.4f}mm", "Bottom", f"{float(r['Rot']):.2f}"])

    # Copy BOM next to ZIP & CPL so all 3 JLCPCB upload files live in one folder
    bom_copy = out_dir / bom_path.name
    shutil.copy2(bom_path, bom_copy)
    print(f"  [OK] Generated {cpl_out} ({len(target_refs)} SMT parts, all Bottom)")
    print(f"  [OK] Copied BOM -> {bom_copy}")
    return cpl_out


def verify_outputs(zip_path: Path, cpl_path: Path, bom_path: Path, extra_refs: set[str]) -> None:
    print("[STEP] Running post-export artifact verification...", flush=True)
    with zipfile.ZipFile(zip_path) as zf:
        names = sorted(zf.namelist())
        assert len(names) == 12, f"ZIP file count != 12: {names}"

        # 1. Edge_Cuts bounding box
        gm1_name = next(n for n in names if n.endswith(".gm1"))
        gm1 = zf.read(gm1_name).decode("utf-8", errors="ignore")
        m_fs = re.search(r"%FSLAX(\d)(\d)Y(\d)(\d)\*%", gm1)
        scale = 10 ** int(m_fs[2]) if m_fs else 1_000_000
        xs, ys = [], []
        for m in re.finditer(r"X(-?\d+)Y(-?\d+)D0[12]\*", gm1):
            xs.append(int(m[1]) / scale)
            ys.append(int(m[2]) / scale)
        w_mm = max(xs) - min(xs)
        h_mm = max(ys) - min(ys)

        # 2. Drills
        pth = zf.read(next(n for n in names if n.endswith("-PTH.drl"))).decode("utf-8", errors="ignore")
        npth = zf.read(next(n for n in names if n.endswith("-NPTH.drl"))).decode("utf-8", errors="ignore")
        pth_hits = len(re.findall(r"^X[-\d.]+Y[-\d.]+", pth, re.M))
        pth_slots = len(re.findall(r"^M15\s*$", pth, re.M))
        npth_hits = len(re.findall(r"^X[-\d.]+Y[-\d.]+", npth, re.M))

        # 3. B_Paste flashes
        gbp = zf.read(next(n for n in names if n.endswith(".gbp"))).decode("utf-8", errors="ignore")
        paste_flashes = len(re.findall(r"D03\*", gbp))

    # 4. BOM <-> CPL parity & bounds check
    bom_refs = {
        r.strip()
        for row in csv.DictReader(bom_path.open(encoding="utf-8-sig"))
        for r in row["Designator"].split(",")
        if r.strip()
    }
    cpl_rows = list(csv.DictReader(cpl_path.open(encoding="utf-8-sig")))
    cpl_refs = {r["Designator"] for r in cpl_rows}
    expected_refs = bom_refs | extra_refs
    assert cpl_refs == expected_refs, (
        f"CPL/BOM mismatch! missing={expected_refs - cpl_refs}, extra={cpl_refs - expected_refs}"
    )
    out_of_box = [
        r["Designator"]
        for r in cpl_rows
        if not (
            min(xs) <= float(r["Mid X"].replace("mm", "")) <= max(xs)
            and min(ys) <= float(r["Mid Y"].replace("mm", "")) <= max(ys)
        )
    ]
    assert not out_of_box, f"CPL parts outside board outline: {out_of_box}"

    print(f"  Board outline : {w_mm:.3f} x {h_mm:.3f} mm (X=[{min(xs):.3f}, {max(xs):.3f}], Y=[{min(ys):.3f}, {max(ys):.3f}])")
    print(f"  Drills        : PTH={pth_hits} round + {pth_slots} oval slots | NPTH={npth_hits}")
    print(f"  B.Paste pads  : {paste_flashes}")
    print(f"  BOM <-> CPL   : {len(cpl_rows)} SMT parts (100% matched, 0 out-of-board, all Bottom)")
    print("[DONE] All JLCPCB fabrication & SMT files are verified and ready to upload!")


def main() -> None:
    ap = argparse.ArgumentParser(description="One-click JLCPCB Gerber/Drill/CPL/BOM exporter for kb60_revA")
    ap.add_argument("--pcb", type=Path, default=DEFAULT_PCB, help="Input .kicad_pcb path")
    ap.add_argument("--bom", type=Path, default=DEFAULT_BOM, help="JLCPCB BOM CSV path")
    ap.add_argument("--out", type=Path, default=DEFAULT_OUT, help="Output directory (default: hardware/kb60_revA/fab)")
    ap.add_argument("--kicad-cli", type=str, default=None, help="Path to kicad-cli.exe")
    ap.add_argument("--skip-drc", action="store_true", help="Skip KiCad 10 official DRC pre-export gate")
    ap.add_argument("--include-u1", action="store_true", help="Include MCU U1 in CPL (only for JLCPCB consigned SMT)")
    args = ap.parse_args()

    kicad = find_kicad_cli(args.kicad_cli)
    args.out.mkdir(parents=True, exist_ok=True)
    extra_refs = {"U1"} if args.include_u1 else set()

    print(f"Using kicad-cli: {kicad}")
    print(f"Input PCB      : {args.pcb}")
    print(f"Output folder  : {args.out}")

    if not args.skip_drc:
        check_drc(kicad, args.pcb, args.out)
    zip_path = export_gerbers_and_drills(kicad, args.pcb, args.out)
    cpl_path = export_cpl_and_copy_bom(kicad, args.pcb, args.bom, args.out, extra_refs)
    verify_outputs(zip_path, cpl_path, args.bom, extra_refs)


if __name__ == "__main__":
    main()
