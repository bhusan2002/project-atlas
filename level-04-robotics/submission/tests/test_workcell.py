import sys,unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from weldcell import CellFault,Pose,WeldCell,WeldRecipe
from weldcell.devices import MockMigatronicAnybus
from weldcell.trace import Trace
RECIPE=WeldRecipe(112,"PULSE",190.0,0.0)
class WorkcellTests(unittest.TestCase):
    def test_complete_cycle_uop(self):
        c=WeldCell("uop"); c.run_cycle(RECIPE); self.assertEqual(c.state.value,"COMPLETE"); self.assertEqual(c.track.position_mm,2500.0); self.assertFalse(c.welder.arc_detect)
    def test_same_application_with_karel_adapter(self):
        c=WeldCell("karel"); c.run_cycle(RECIPE); self.assertIn("KAREL/socket",[e.payload.get("translation",{}).get("method") for e in c.trace.events])
    def test_track_interlock(self):
        c=WeldCell(); c.initialize(); c.movej(Pose(100,0,700)); self.assertRaises(CellFault,c.move_track,"B")
    def test_gas_fault_safe_stop(self):
        c=WeldCell(); self.assertRaises(CellFault,c.run_cycle,RECIPE,"gas"); self.assertEqual(c.state.value,"FAULT"); self.assertIn("quick_stop_bit_1",[e.action for e in c.trace.events]); self.assertFalse(c.welder.arc_detect)
    def test_anybus_mapping(self):
        w=MockMigatronicAnybus(Trace()); w.initialize(); image=w.configure(RECIPE)
        self.assertEqual(int.from_bytes(image[3:5],"little"),500); self.assertEqual(int.from_bytes(image[5:7],"little"),1900); self.assertEqual(int.from_bytes(image[10:12],"little"),112); self.assertEqual(image[12],2); self.assertEqual(image[14],1)
if __name__=="__main__": unittest.main()
