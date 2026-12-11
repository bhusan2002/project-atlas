import argparse,json,sys
from weldcell import CellFault,WeldCell,WeldRecipe
DEFAULT_RECIPE=WeldRecipe(112,"PULSE",190.0,0.0)
def parser():
    p=argparse.ArgumentParser(prog="atlas-weld",description="Integrated welding-cell simulator"); s=p.add_subparsers(dest="command",required=True)
    d=s.add_parser("demo"); d.add_argument("--robot-adapter",choices=["uop","karel"],default="uop"); d.add_argument("--fault",choices=["gas"]); d.add_argument("--trace",default="out/weld-cycle.jsonl"); s.add_parser("capabilities"); return p
def main(argv=None):
    a=parser().parse_args(argv)
    if a.command=="capabilities":
        print(json.dumps({"movej":{"device":"FANUC","adapters":["UOP/PNS+TP","KAREL/socket"]},"movel":{"device":"FANUC","units":"mm/s"},"move_track":{"device":"PLC","ownership":"PLC"},"weld":{"device":"Migatronic Anybus","feedback":"arc/process/actuals/error/ready"},"safety":"hardwired safety chain is authoritative"},indent=2)); return 0
    cell=WeldCell(a.robot_adapter)
    try: cell.run_cycle(DEFAULT_RECIPE,a.fault)
    except CellFault as error:
        cell.trace.print_human(); cell.trace.write_jsonl(a.trace); print(f"SAFE FAULT: {error}",file=sys.stderr); return 2
    cell.trace.print_human(); cell.trace.write_jsonl(a.trace); print(f"PASS: complete cycle; trace={a.trace}"); return 0
if __name__=="__main__": raise SystemExit(main())
