from __future__ import annotations
from dataclasses import asdict, dataclass
from enum import Enum

class CellFault(RuntimeError):
    """Raised after the cell has transitioned to a safe fault state."""

class CellState(str, Enum):
    OFFLINE="OFFLINE"; READY="READY"; TRACK_MOVING="TRACK_MOVING"; ROBOT_MOVING="ROBOT_MOVING"; WELDING="WELDING"; COMPLETE="COMPLETE"; FAULT="FAULT"

@dataclass(frozen=True)
class Pose:
    x_mm: float; y_mm: float; z_mm: float
    w_deg: float=0.0; p_deg: float=0.0; r_deg: float=0.0; frame: str="WORLD"
    def to_dict(self) -> dict: return asdict(self)

@dataclass(frozen=True)
class WeldRecipe:
    program: int; process: str; current_a: float; voltage_trim_v: float
    wire_feeder: int=1; gas_flow_min_lpm: float=8.0
    def validate(self) -> None:
        if not 5 <= self.program <= 999: raise ValueError("program must be in documented range 5..999")
        if self.process not in {"DC","PULSE","POWERARC","IAC","POWERARC_PULSE","ISC"}: raise ValueError(f"unsupported process: {self.process}")
        if not 0 < self.current_a <= 500: raise ValueError("simulation current must be 0..500 A; real limit is program-dependent")
        if not -9.9 <= self.voltage_trim_v <= 9.9: raise ValueError("voltage trim must be -9.9..+9.9 V")
        if self.wire_feeder not in {1,2,3,4}: raise ValueError("wire feeder must be 1..4")
