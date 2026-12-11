from __future__ import annotations
from dataclasses import asdict
from .models import CellFault,Pose,WeldRecipe
from .trace import Trace

class MockFanucRobot:
    def __init__(self,trace:Trace,adapter="uop"):
        if adapter not in {"uop","karel"}: raise ValueError("robot adapter must be uop or karel")
        self.trace=trace; self.adapter=adapter; self.ready=False; self.busy=False; self.fault=None; self.pose=Pose(0,0,800); self.at_home=True
    def initialize(self):
        self.trace.emit("ROBOT","remote_checks","COMMAND",adapter=self.adapter,requirements=["TP disabled","SI[2] REMOTE","UI[8] ENBL","UO[1] CMDENBL"])
        self.ready=True; self.trace.emit("ROBOT","remote_ready","FEEDBACK",duration_ms=80,uo={"CMDENBL":1,"SYSRDY":1,"FAULT":0})
    def _translate(self,op,pose,speed):
        if self.adapter=="uop":
            return {"method":"UOP/PNS","write":{"PR[1]":pose.to_dict(),"R[1]":speed},"select":"PNS0101" if op=="movej" else "PNS0102","handshake":["PNSTROBE","SNACK","PROD_START","PROGRUN"]}
        return {"method":"KAREL/socket","message":{"cmd":op,"pose":pose.to_dict(),"speed":speed},"reply":["accepted","complete","position"]}
    def movej(self,pose,speed_pct): self._move("movej",pose,speed_pct,450)
    def movel(self,pose,speed_mm_s): self._move("movel",pose,speed_mm_s,650)
    def _move(self,op,pose,speed,duration):
        if not self.ready or self.fault: raise CellFault("robot not ready")
        self.busy=True; self.trace.emit("ROBOT",op,"COMMAND",translation=self._translate(op,pose,speed))
        self.pose=pose; self.at_home=pose==Pose(0,0,800); self.busy=False
        self.trace.emit("ROBOT",op,"FEEDBACK",duration_ms=duration,complete=True,pose=pose.to_dict())
    def hold(self,reason): self.busy=False; self.trace.emit("ROBOT","UI[2]_HOLD","COMMAND",reason=reason)

class MockTrackPLC:
    STATIONS={"A":0.0,"B":2500.0}
    def __init__(self,trace): self.trace=trace; self.ready=False; self.moving=False; self.position_mm=0.0; self.sto_ok=True
    def initialize(self): self.ready=True; self.trace.emit("PLC","track_ready","FEEDBACK",sto_ok=True,encoder_mm=self.position_mm)
    def move_to(self,target,robot_home,arc_active):
        destination=self.STATIONS[target.upper()] if isinstance(target,str) and target.upper() in self.STATIONS else float(target)
        if not self.ready or not self.sto_ok or not robot_home or arc_active: raise CellFault("track interlock denied: require PLC ready, STO healthy, robot home, and arc off")
        self.moving=True; self.trace.emit("PLC","move_track","COMMAND",target_mm=destination,ownership="PLC motion controller")
        self.position_mm=destination; self.moving=False; self.trace.emit("PLC","in_position","FEEDBACK",duration_ms=900,encoder_mm=self.position_mm,tolerance_mm=1.0)

class MockMigatronicAnybus:
    PROCESS_BITS={"DC":0,"PULSE":1,"POWERARC":2,"IAC":3,"POWERARC_PULSE":4,"ISC":5}
    def __init__(self,trace):
        self.trace=trace; self.ready=False; self.arc_detect=False; self.process_active=False; self.error_code=0; self.gas_fault=False; self.recipe=None; self.input_bytes=bytearray(16); self.output_bytes=bytearray(19)
    @staticmethod
    def _put_u16(buffer,byte_number,value):
        index=byte_number-1; buffer[index:index+2]=int(value).to_bytes(2,"little")
    def initialize(self):
        self.ready=True; self.output_bytes[18]|=1; self.trace.emit("WELDER","machine_ready","FEEDBACK",status_bit=145,value=1)
    def configure(self,recipe:WeldRecipe):
        recipe.validate()
        if not self.ready: raise CellFault("welder not ready")
        self.input_bytes=bytearray(16)
        self._put_u16(self.input_bytes,4,round(recipe.voltage_trim_v*50+500)); self._put_u16(self.input_bytes,6,round(recipe.current_a*10)); self._put_u16(self.input_bytes,11,recipe.program)
        self.input_bytes[12]=1<<self.PROCESS_BITS[recipe.process]; self.input_bytes[14]=1<<(recipe.wire_feeder-1); self.recipe=recipe
        self.trace.emit("WELDER","configure_recipe","COMMAND",recipe=asdict(recipe),anybus_input_hex=self.input_bytes.hex(),mapping="10010208 pages 1-3")
        self.trace.emit("WELDER","recipe_echo","FEEDBACK",duration_ms=60,program=recipe.program,process=recipe.process,machine_ready=True); return bytes(self.input_bytes)
    def start_arc(self):
        if not self.ready or self.recipe is None or self.error_code: raise CellFault("welder cannot start: not ready/configured or faulted")
        self.input_bytes[0]|=1<<2
        if self.gas_fault:
            self.error_code=0x0401; self.ready=False; self.output_bytes[0]|=1<<6; self.output_bytes[10:12]=self.error_code.to_bytes(2,"little"); self.output_bytes[18]&=~1
            self.trace.emit("WELDER","arc_start","FEEDBACK",ok=False,error="E01-04 gas pressure too low",gas_fault=True); raise CellFault("welder gas fault E01-04")
        self.arc_detect=self.process_active=True; self.output_bytes[0]|=0b11
        self.trace.emit("WELDER","arc_start_bit_3","COMMAND",anybus_input_hex=self.input_bytes.hex())
        self.trace.emit("WELDER","arc_confirmed","FEEDBACK",duration_ms=150,arc_detect=True,process_active=True,current_a=self.recipe.current_a)
    def stop_arc(self):
        self.input_bytes[0]&=~(1<<2); self.arc_detect=self.process_active=False; self.output_bytes[0]&=~0b11
        self.trace.emit("WELDER","arc_start_bit_3","COMMAND",value=0); self.trace.emit("WELDER","process_complete","FEEDBACK",duration_ms=180,arc_detect=False,process_active=False)
    def quick_stop(self,reason):
        self.input_bytes[0]|=1; self.arc_detect=self.process_active=False; self.output_bytes[0]&=~0b11
        self.trace.emit("WELDER","quick_stop_bit_1","COMMAND",ok=False,reason=reason,anybus_input_hex=self.input_bytes.hex())
