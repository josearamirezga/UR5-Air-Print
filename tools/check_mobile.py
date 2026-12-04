"""Run exactly the action backend headlessly and retain per-run evidence."""
import argparse
import json
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"src/airprint"))
from airprint.model import assets
from airprint.toolpath import slice_job
from airprint.mobile import mobile_run, spawn


def main():
    p=argparse.ArgumentParser()
    p.add_argument("case", choices=["square","full"])
    p.add_argument("seeds",type=int,nargs="+")
    p.add_argument("--output",type=Path,required=True)
    args=p.parse_args()
    benchmark = assets() / "printer_test.stl"
    if args.case == "full" and not benchmark.is_file():
        p.error("The full benchmark requires a local printer_test.stl in src/airprint/assets. "
                "Use square for the built-in mobile check.")
    plan=slice_job("square" if args.case=="square" else benchmark)
    args.output.mkdir(parents=True,exist_ok=True)
    passed=True
    for seed in args.seeds:
        m=dict(seed=seed,case=args.case,layers=len(plan.heights_mm),contours=plan.contours,length_m=plan.length_m)
        try:
            mobile_run(plan,spawn(seed),lambda *args:None,lambda:None,m);m['passed']=True
        except Exception as e:
            m.update(passed=False,reason=str(e))
            passed=False
        (args.output/f"mobile-{args.case}-{seed}.json").write_text(json.dumps(m,indent=2))
        print(seed,m['passed'],m.get('reason',''),flush=True)
    if not passed:raise SystemExit(1)

if __name__=="__main__": main()
