"""摆完以后的微调：环境变量 NUDGE="位号:dx,dy;位号:dx,dy"（毫米）。"""
import pcbnew,os
H=os.path.dirname(os.path.dirname(os.path.abspath(__file__)));b=pcbnew.LoadBoard(f"{H}/rover_drive.kicad_pcb")
for s in filter(None,os.environ.get("NUDGE","").split(";")):
    r,q=s.split(":");dx,dy=map(float,q.split(","));f=b.FindFootprintByReference(r);f.Move(pcbnew.VECTOR2I(pcbnew.FromMM(dx),pcbnew.FromMM(dy)));print("挪",r,dx,dy)
pcbnew.SaveBoard(f"{H}/rover_drive.kicad_pcb",b,True)
