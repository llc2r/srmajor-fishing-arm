from pathlib import Path
import tempfile,subprocess,os
root=Path(__file__).resolve().parent
env=os.environ.copy()
with tempfile.TemporaryDirectory() as tmp:
    env['LEAN_PATH']=tmp+os.pathsep+env.get('LEAN_PATH','')
    def lean(*args):
        subprocess.run(['lean','-DautoImplicit=false',*args],env=env,cwd=tmp,check=True)
    for group,prefix,file in [('statements','OMAStatements/S_','oeis-a308394'),('reductions','OMAReductions/R_','oeis-a308394.R1')]:
        name=prefix+file.replace('-','_').replace('.','_')
        path=Path(tmp,name+'.lean')
        path.parent.mkdir(exist_ok=True)
        path.write_bytes((root/group/(file+'.lean')).read_bytes())
        lean('-o',name+'.olean',name+'.lean')
    data=(root/'proofs/oeis-a308394.R1.H1.lean').read_bytes()
    Path(tmp,'Main.lean').write_bytes(data+b'\n#print axioms OMA.solution\n'+(root/'branch_test.lean').read_bytes())
    lean('Main.lean')
