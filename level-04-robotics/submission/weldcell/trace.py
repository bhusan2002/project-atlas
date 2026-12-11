from __future__ import annotations
import json
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any

@dataclass(frozen=True)
class Event:
    seq:int; time_ms:int; source:str; action:str; phase:str; ok:bool; payload:dict[str,Any]

class Trace:
    def __init__(self): self.events=[]; self.clock_ms=0
    def emit(self,source,action,phase,ok=True,duration_ms=0,**payload):
        self.clock_ms += duration_ms
        event=Event(len(self.events)+1,self.clock_ms,source,action,phase,ok,payload); self.events.append(event); return event
    def write_jsonl(self,path):
        target=Path(path); target.parent.mkdir(parents=True,exist_ok=True)
        target.write_text("".join(json.dumps(asdict(e),sort_keys=True)+"\n" for e in self.events),encoding="utf-8")
    def print_human(self):
        for e in self.events:
            print(f"[{e.time_ms:05d} ms] {e.source:<8} {e.action:<18} {e.phase:<8} {'OK' if e.ok else 'FAIL':<4} {json.dumps(e.payload,sort_keys=True)}")
