"""Use a pre-built OMA mathlib checkout for an offline rerun of verify.py."""
import os, sys, subprocess, json, shutil
from pathlib import Path
root=Path(__file__).resolve().parent
fc=Path(sys.argv[1] if len(sys.argv)>1 else 'D:/math/open-math-agents/.oma/formal-conjectures').resolve()
def main():
    expected=(root/'lean-toolchain').read_text().strip()
    if not (fc/'lake-manifest.json').is_file():
        sys.exit('No local OMA cache. See README.md for Lake instructions.')
    pin=next(pkg['rev'] for pkg in json.loads((fc/'lake-manifest.json').read_text(encoding='utf8'))['packages'] if pkg['name']=='mathlib')
    if pin not in (root/'lakefile.toml').read_text() or (fc/'lean-toolchain').read_text().strip()!=expected:
        sys.exit('Cached pins differ from declared toolchain / Mathlib.')
    tools=Path.home()/'.elan/toolchains'/expected.replace('/','--').replace(':','---')/'bin'
    libs=[p/'.lake/build/lib/lean' for p in (fc/'.lake/packages').iterdir() if p.is_dir()]
    if not any((p/'Mathlib.olean').is_file() for p in libs):
        sys.exit('Mathlib.olean not found in cache.')
    env=dict(os.environ, LEAN_PATH=os.pathsep.join(str(p) for p in libs if p.is_dir()),PATH=str(tools)+os.pathsep+os.environ['PATH'])
    lean=shutil.which('lean',path=env['PATH'])
    if not lean:
        sys.exit('Lean toolchain not available.')
    version=subprocess.check_output([lean,'--version'],cwd=root,env=env,text=True)
    if expected.split(':v')[-1] not in version:
        sys.exit('Lean version mismatch.')
    print(version.strip(),'\nMathlib',pin,flush=True)
    res=subprocess.run([sys.executable,'-X','utf8','verify.py'],cwd=root,env=env,stdout=subprocess.PIPE,stderr=subprocess.STDOUT)
    sys.stdout.buffer.write(res.stdout)
    if res.returncode: sys.exit(res.returncode)
    for theorem in ['OMA.solution','audited_base_two']:
        needle="'"+theorem+"' depends on axioms: [propext, Classical.choice, Quot.sound]"
        if needle not in res.stdout.decode('utf8',errors='replace'): sys.exit('Review axiom output for '+theorem)
if __name__=='__main__': main()
