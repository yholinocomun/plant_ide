"""Prueba de escritorio del procesador de comandos extraido del firmware autonomo V3."""
from pathlib import Path
import subprocess
import tempfile
root=Path(__file__).resolve().parents[1]
s=(root/'firmware/captura_lqr/captura_lqr.ino').read_text()
handler=s[s.index('void informarConfiguracion()'):s.index('void loop(){')]
code=r'''
#include <cmath>
#include <cassert>
#include <iostream>
struct MockSerial {
 template<class T> void print(T){}
 template<class T> void println(T){}
 template<class... T> void printf(const char*,T...){}
} Serial;
unsigned long clockMs=500;
unsigned long millis(){return clockMs;}
float inv=-1,gyroSign=-1,Kang_p=59.5,Kang_d=1.7;
float ANGULO_CERO_FIJO=4.977598,SETPOINT_FIJO=0,ang=4.977598,d=0;
bool control_on=false,usePos=false,excite=false,autoPendiente=true;
float ANG_CAIDA=35;
using std::isfinite;
int dwell=0,stops=0;
void parar(){stops++;}
'''+handler+r'''
int main(){
 actualizarActivacion(0); assert(!control_on); // inicializacion
 clockMs=1001;actualizarActivacion(4);assert(!control_on); // esperar vertical
 actualizarActivacion(2);assert(control_on && inv==-1 && !autoPendiente);
 clockMs=50000;actualizarActivacion(1);assert(control_on); // sin host
 procesarComando('i');assert(inv==-1); // no invertir en marcha
 procesarComando('s');assert(!control_on);
 actualizarActivacion(0);assert(!control_on); // no rearme tras parada
 procesarComando('I');assert(inv==1);
 procesarComando(' ');assert(control_on); // espacio sin heartbeat
 procesarComando('e');assert(excite);
 actualizarActivacion(36);assert(!control_on && !excite);
 actualizarActivacion(0);assert(!control_on); // no rearme tras caida
 ang=ANGULO_CERO_FIJO+4;procesarComando('a');assert(!control_on);
 ang=ANGULO_CERO_FIJO;procesarComando('a');assert(control_on);
 actualizarActivacion(NAN);assert(!control_on);
 std::cout<<"PASS: arranque autonomo, independencia USB, signo, parada enclavada y caida.\n";
}
'''
with tempfile.TemporaryDirectory() as tmp:
 p=Path(tmp)/'commands.cpp'; p.write_text(code)
 exe=Path(tmp)/'commands'
 subprocess.run(['g++','-std=c++17',str(p),'-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
