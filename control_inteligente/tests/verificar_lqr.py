"""Verifica ley LQR sin excitacion y calibracion; no compila para ESP32."""
from pathlib import Path
import subprocess
import tempfile
root = Path(__file__).resolve().parents[1]
base = (root.parent / 'balancin/proyecto/firmware/balance_LQR.ino').read_text()
capture = (root / 'firmware/captura_lqr/captura_lqr.ino').read_text()
for constant in ('GYRO_BIAS_FIJO   = 0.268195f', 'ANGULO_CERO_FIJO = 4.977598f', 'SETPOINT_FIJO    = 0.0f'):
    assert constant in capture
for marker in ('float Kang_p=',):
    line = next(line for line in base.splitlines() if line.startswith(marker))
    assert line in capture
assert 'HGAIN' not in capture and 'ebuf' not in capture
assert 'float inv=-1.0,gyroSign=-1.0;' in capture
assert '# CAPTURA_LQR_V3_AUTO' in capture
for name, end in [('void setMot(', 'void parar('), ('void leer(', 'void setMot(')]:
    assert base[base.index(name):base.index(end)].strip() == capture[capture.index(name):capture.index(end)].strip()
old = base[base.index('float u_ang='):base.index('pwm=(int)constrain')]
new = capture[capture.index('float u_ang='):capture.index('int cmd=')]
code = '''#include <cmath>
#include <cassert>
#include <iostream>
float Kang_p=59.50,Kang_d=1.70,Kpos_p=30.36,Kpos_d=61.09;
float inv=1;bool usePos=false;
float baseline(float theta_deg,float theta_dot,float x,float x_dot){
'''+old+'''return u;}
float instrumented(float theta,float gy,float x,float xd){
'''+new+'''return uc;}
int main(){
 for(int pos=0;pos<2;pos++) for(int sign=-1;sign<=1;sign+=2){
  usePos=pos;inv=sign;
  for(int k=0;k<2000;k++){
   float t=9*sin(k*.017),v=50*cos(k*.013),x=.1*sin(k*.03),xd=.2*cos(k*.03);
   assert(baseline(t,v,x,xd)==instrumented(t,v,x,xd));
  }
 }
 std::cout<<"PASS: 8000 casos LQR equivalentes; calibracion, sensor y actuador comprobados.\\n";
}
'''
with tempfile.TemporaryDirectory() as tmp:
    src=Path(tmp)/'lqr.cpp';exe=Path(tmp)/'lqr'
    src.write_text(code)
    subprocess.run(['g++','-std=c++17','-O0',str(src),'-o',str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
