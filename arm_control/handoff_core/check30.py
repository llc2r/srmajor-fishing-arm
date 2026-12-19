"""Offline only. Check each joint independently from the recorded pose."""
from clearance import geometry,gap,p,np
from arm import ROOT
from pathlib import Path
import json,csv
from scipy.spatial import ConvexHull

def main():
    src=sorted(ROOT.glob('motor_check_*.jsonl'))[-1]
    motors=json.loads(src.read_text().splitlines()[-1])['motors']
    assert [x['id'] for x in motors]==list(range(1,8))
    home=np.array([x['pos'] for x in motors[:6]])
    m,g,names,d,gd=geometry()
    hulls=[]
    for obj in g.geometryObjects:
        raw=Path(obj.meshPath).read_bytes()
        n=int.from_bytes(raw[80:84],'little')
        assert len(raw)==84+n*50
        v=np.ndarray((n,3,3),dtype='<f4',buffer=raw,offset=96,strides=(50,12,4)).reshape(-1,3)*obj.meshScale
        hulls.append(v[ConvexHull(v).vertices])
    print(src.name)
    with (ROOT/'关节30度离线检查.csv').open('w',encoding='utf-8-sig',newline='') as out:
        writer=csv.writer(out)
        writer.writerow(['关节','相对角度(度)','该轴绝对角度(度)','所查连杆最小间隙(mm)','连杆A','连杆B','运动部分最低点相对基座原点(mm)','最低部件','夹爪中心高度(mm)'])
        for j in range(6):
            rows=[]
            for deg in range(31):
                q=home.copy()
                q[j]+=np.deg2rad(deg)
                distance,a,b=gap(q)
                p.updateFramePlacements(m,d)
                z,name=min((1000*(np.min(hulls[k]@t.rotation[2])+t.translation[2]),names[k]) for k,t in enumerate(gd.oMg) if g.geometryObjects[k].parentJoint>j)
                tip=d.oMf[m.getFrameId('gripper_center_link')].translation[2]*1000
                rows.append([f'J{j+1}',deg,round(np.rad2deg(q[j]),3),round(distance,3),a,b,round(z,2),name,round(tip,2)])
            writer.writerows(rows+rows[-2::-1])
            print(rows[-1],min((r[6],r[7]) for r in rows),'contact samples',sum(r[3]<=0 for r in rows))
if __name__=='__main__':main()
