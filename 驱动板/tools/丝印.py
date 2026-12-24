"""接线焊盘标上用途，藏掉小元件的位号（贴片按坐标文件，不靠印字）。stitch.py 之后运行。"""
import pcbnew,os
fn=os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),'rover_drive.kicad_pcb');b=pcbnew.LoadBoard(fn)
N={'W1':'M1A','W2':'M1B','W3':'VM+','W4':'GND','W5':'M2A','W6':'M2B'}
for t in list(b.GetDrawings()):
    if isinstance(t,pcbnew.PCB_TEXT) and t.GetText() in N.values(): b.Remove(t)
for f in b.GetFootprints():
    r=f.GetReference();f.Reference().SetVisible(r in('D1','D2','U1','U2','U3','JP1','JP2','J2'))
    if r in N:
        for L in(pcbnew.F_SilkS,pcbnew.B_SilkS):
            t=pcbnew.PCB_TEXT(b);t.SetText(N[r]);t.SetLayer(L);t.SetTextSize(pcbnew.VECTOR2I(1000000,1000000));t.SetTextThickness(150000);t.SetMirrored(L==pcbnew.B_SilkS)
            p=f.Pads()[0].GetPosition() if len(list(f.Pads())) else f.GetPosition();t.SetPosition(pcbnew.VECTOR2I(p.x,p.y-3100000));b.Add(t)
pcbnew.SaveBoard(fn,b,True)
