"""Comprueba la recurrencia extraida de ambos fuentes; no compila para ESP32."""
from pathlib import Path
import subprocess
import tempfile
root = Path(__file__).resolve().parents[1]
original = (root / 'referencias/balance_HINF_usuario.ino').read_text()
capture = (root / 'firmware/captura_hinf/captura_hinf.ino').read_text()
header = original[original.index('#define NB'):original.index('volatile long')]
assert header in capture
for constant in ['GYRO_BIAS_FIJO   = 0.268195f', 'ANGULO_CERO_FIJO = 4.977598f']:
    assert constant in capture
assert "if(c=='h')" not in capture
assert "if(c=='~')" in capture
assert 'control_on,0,abs(ua)==255' in capture
old_body = original[original.index('float e=-theta_deg/R2D;'):original.index('   setMot', original.index('float e=-theta_deg/R2D;'))]
new_body = capture[capture.index('float e=-theta/R2D;'):capture.index('   if(!isfinite(uc))')]
code = '#include <cmath>\n#include <algorithm>\n#include <cassert>\n#include <iostream>\nusing namespace std;\nconst float R2D=57.29578; const int PWM_MAX=255;\nfloat constrain(float u,int lo,int hi){return min(max(u,(float)lo),(float)hi);}\n'
code += 'namespace baseline {\n' + header + '\nfloat step(float theta_deg){int pwm=0;' + old_body + 'return u;}\n}\n'
code += 'namespace instrumented {\n' + header + '\nfloat step(float theta){float uc=0;' + new_body + 'return uc;}\n}\n'
code += '''int main(){
 for(int k=0;k<2000;k++){
  float theta=0.1f*sin(k*.031f)+.01f*cos(k*.23f);
  float a=baseline::step(theta), b=instrumented::step(theta);
  assert(isfinite(a) && isfinite(b)); assert(a==b);
 }
 cout << "PASS: 2000 pasos IIR equivalentes; coeficientes, calibracion y protocolo comprobados.\\n";
}'''
with tempfile.TemporaryDirectory() as tmp:
    src=Path(tmp)/'recurrence.cpp';exe=Path(tmp)/'recurrence'
    src.write_text(code)
    subprocess.run(['g++','-std=c++17','-O0',str(src),'-o',str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
