from .devices import MockFanucRobot,MockMigatronicAnybus,MockTrackPLC
from .models import CellFault,CellState,Pose,WeldRecipe
from .trace import Trace
HOME=Pose(0,0,800); APPROACH=Pose(500,100,250,180,0,0,"USER1"); SEAM_END=Pose(900,100,250,180,0,0,"USER1"); RETRACT=Pose(900,100,450,180,0,0,"USER1")

class WeldCell:
    def __init__(self,robot_adapter="uop"):
        self.trace=Trace(); self.robot=MockFanucRobot(self.trace,robot_adapter); self.track=MockTrackPLC(self.trace); self.welder=MockMigatronicAnybus(self.trace); self.state=CellState.OFFLINE; self.fence_closed=True; self.estop_ok=True
    def initialize(self):
        self.trace.emit("CELL","safety_inputs","FEEDBACK",estop_ok=self.estop_ok,fence_closed=self.fence_closed)
        if not self.estop_ok or not self.fence_closed: raise CellFault("safety chain not healthy")
        self.track.initialize(); self.robot.initialize(); self.welder.initialize(); self.state=CellState.READY; self.trace.emit("CELL","initialized","FEEDBACK",state=self.state.value)
    def _assert_motion_safe(self):
        if not self.estop_ok or not self.fence_closed or self.track.moving: raise CellFault("robot motion interlock denied")
    def move_track(self,target): self.state=CellState.TRACK_MOVING; self.track.move_to(target,self.robot.at_home,self.welder.arc_detect); self.state=CellState.READY
    def movej(self,pose,speed_pct=40): self._assert_motion_safe(); self.state=CellState.ROBOT_MOVING; self.robot.movej(pose,speed_pct); self.state=CellState.READY
    def movel(self,pose,speed_mm_s=120): self._assert_motion_safe(); self.state=CellState.ROBOT_MOVING; self.robot.movel(pose,speed_mm_s); self.state=CellState.WELDING if self.welder.arc_detect else CellState.READY
    def weld(self,recipe,seam_end):
        if self.track.moving or not self.track.ready or not self.robot.ready: raise CellFault("weld interlock denied")
        self.welder.configure(recipe); self.welder.start_arc(); self.state=CellState.WELDING; self.movel(seam_end,90); self.welder.stop_arc(); self.state=CellState.READY
    def safe_fault(self,error):
        self.robot.hold(str(error)); self.welder.quick_stop(str(error)); self.state=CellState.FAULT; self.trace.emit("CELL","fault_latched","FEEDBACK",ok=False,error=str(error),manual_reset_required=True)
    def run_cycle(self,recipe,fault=None):
        try:
            self.initialize(); self.move_track("A"); self.movej(APPROACH,35)
            if fault=="gas": self.welder.gas_fault=True
            self.weld(recipe,SEAM_END); self.movel(RETRACT,150); self.movej(HOME,45); self.move_track("B"); self.state=CellState.COMPLETE; self.trace.emit("CELL","cycle_complete","FEEDBACK",state=self.state.value,station="B")
        except Exception as error: self.safe_fault(error); raise
