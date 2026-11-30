/* COPIA EXPERIMENTAL: no validada en hardware. Ley base del archivo balance_LQR.ino.
   PWM registrado tras compensacion. No activar sin verificar signos y equilibrio. */
#include <Arduino.h>
#include <Wire.h>
#include <math.h>
// Calibracion indicada por el usuario (2026-11-29), tomada de su codigo H-infinito.
// Solo se trasladan estos valores; la ley y las ganancias siguen siendo LQR.
const float GYRO_BIAS_FIJO   = 0.268195f;   // bias fijo del gyro Y [deg/s]
const float ANGULO_CERO_FIJO = 4.977598f;   // lectura del accel en el cero fisico [deg]
const float SETPOINT_FIJO    = 0.0f;        // trim de equilibrio relativo al cero [deg]
const int enableAPin=13,motorAPin1=12,motorAPin2=14, enableBPin=9,motorBPin1=10,motorBPin2=11;
const int encIzqA=4,encIzqB=5,encDerA=6,encDerB=7; const float PPR=1945.0,R_RUEDA=0.037;
const int SDA_PIN=21,SCL_PIN=47,MPU_ADDR=0x68,freq=30000,resolution=8;
const float dt=0.010,R2D=57.29578,ANG_CAIDA=35.0; const unsigned long DT_US=10000;
const int U_DEAD=30,PWM_MIN=3,PWM_MAX=255;
// --- GANANCIAS (HW) ---
float Kang_p=59.50,Kang_d=1.70,Kpos_p=30.36,Kpos_d=61.09;
// Equivale al ajuste i una vez descrito por el usuario.
float inv=-1.0,gyroSign=-1.0; bool usePos=false,control_on=false;
volatile long encIzq=0,encDer=0; float ang=0,x_prev=0;
void IRAM_ATTR isrIzq(){ if(digitalRead(encIzqB))encIzq++; else encIzq--; }
void IRAM_ATTR isrDer(){ if(digitalRead(encDerB))encDer++; else encDer--; }
void initMPU(){Wire.beginTransmission(MPU_ADDR);Wire.write(0x6B);Wire.write(0);Wire.endTransmission(true);}
void leer(float&a,float&g){Wire.beginTransmission(MPU_ADDR);Wire.write(0x3B);Wire.endTransmission(false);
 Wire.requestFrom(MPU_ADDR,14,true);int16_t ax=Wire.read()<<8|Wire.read(),ay=Wire.read()<<8|Wire.read(),az=Wire.read()<<8|Wire.read();
 Wire.read();Wire.read();Wire.read();Wire.read();int16_t gy=Wire.read()<<8|Wire.read();Wire.read();Wire.read();
 a=atan2f((float)ax,(float)az)*R2D;g=(float)gy/131.0f;}

void setMot(int en,int i1,int i2,int pwm){int m=abs(pwm);if(m<PWM_MIN){ledcWrite(en,0);return;}bool f=pwm>=0;m+=U_DEAD;if(m>PWM_MAX)m=PWM_MAX;digitalWrite(i1,f?HIGH:LOW);digitalWrite(i2,f?LOW:HIGH);ledcWrite(en,m);}
void parar(){ledcWrite(enableAPin,0);ledcWrite(enableBPin,0);}
void setup(){Serial.begin(230400);delay(400);
 pinMode(motorAPin1,OUTPUT);pinMode(motorAPin2,OUTPUT);pinMode(motorBPin1,OUTPUT);pinMode(motorBPin2,OUTPUT);
 ledcAttach(enableAPin,freq,resolution);ledcAttach(enableBPin,freq,resolution);
 pinMode(encIzqA,INPUT_PULLUP);pinMode(encIzqB,INPUT_PULLUP);pinMode(encDerA,INPUT_PULLUP);pinMode(encDerB,INPUT_PULLUP);
 attachInterrupt(digitalPinToInterrupt(encIzqA),isrIzq,RISING);attachInterrupt(digitalPinToInterrupt(encDerA),isrDer,RISING);
 Wire.begin(SDA_PIN,SCL_PIN);Wire.setClock(400000);initMPU();delay(100);{float a0,g0;leer(a0,g0);ang=a0;}
 Serial.println("CAPTURA_LQR_V3_AUTO: espacio=ON/OFF a=armar s=parar i=invertir f=estado e=excitar AUTONOMO sin heartbeat.");}

// Sin cambios de ganancias durante una corrida. Excitacion inicialmente desactivada.
unsigned long t_ant=0;
bool autoPendiente=true; // Un solo arranque automatico; no rearma tras parar/caer.
uint32_t seq=0, rng=123456789; bool excite=false;
float d=0; int dwell=0;
const float D_AMPL=2.0f; // candidato inicial, NO amplitud validada
int aplicado(int p){if(abs(p)<PWM_MIN)return 0;return (p<0?-1:1)*min(abs(p)+U_DEAD,PWM_MAX);}
// Los cambios de signo se permiten solamente con motores apagados.
void informarConfiguracion(){
 Serial.printf("# CONFIG inv=%.0f gyroSign=%.0f control=%d pos=%d Kp=%.2f Kd=%.2f\n",
  inv,gyroSign,control_on,usePos,Kang_p,Kang_d);
}
void detenerControl(const char* motivo){
 control_on=false;autoPendiente=false;excite=false;d=0;parar();
 Serial.print("# PARADA ");Serial.println(motivo);
}
void procesarComando(char c){
 if(c=='~')return; // Compatibilidad: no condiciona el control.
 if(c=='?'){Serial.println("# CAPTURA_LQR_V3_AUTO");return;}
 if(c=='f'){informarConfiguracion();return;}
 if(c=='i' || c=='I'){
  if(control_on) Serial.println("# RECHAZADO: parar antes de invertir");
  else {autoPendiente=false;inv=-inv;informarConfiguracion();}
  return;
 }
 if(c=='s' || (c==' ' && control_on)){
  detenerControl("orden del usuario");return;
 }
 if(c=='a' || c==' '){
  if(control_on){informarConfiguracion();return;}
  if(!(fabs(ang-ANGULO_CERO_FIJO-SETPOINT_FIJO)<3)){
   Serial.println("# RECHAZADO: angulo fuera de +/-3 grados");return;
  }
  control_on=true;autoPendiente=false;excite=false;d=0;dwell=0;
  informarConfiguracion();return;
 }
 if(c=='e' && control_on){excite=!excite;d=0;dwell=0;}
}
// Arranca una vez tras inicializar el sensor, cuando se coloca vertical.
// No espera conexion serie, MATLAB ni una tecla.
void actualizarActivacion(float theta){
 if(!isfinite(theta)){
  if(control_on) detenerControl("lectura angular invalida");
  return;
 }
 if(autoPendiente && millis()>=1000 && fabs(theta)<3){
  autoPendiente=false;control_on=true;informarConfiguracion();
 }
 if(control_on && fabs(theta)>ANG_CAIDA)
  detenerControl("caida: angulo mayor a 35 grados");
}
void loop(){
 while(Serial.available()) procesarComando(Serial.read());
 unsigned long now=micros(); if(now-t_ant<DT_US)return;
 unsigned long elapsed=now-t_ant;t_ant=now;
 float aa,gr;leer(aa,gr);float gy=gyroSign*(gr-GYRO_BIAS_FIJO);
 // Mantiene el filtro del controlador de referencia. dt real se registra para QA.
 ang=0.98f*(ang+gy*dt)+0.02f*aa;
 float theta=(ang-ANGULO_CERO_FIJO)-SETPOINT_FIJO;
 long enc=(encIzq+encDer)/2;
 float x=(enc/PPR)*2*M_PI*R_RUEDA, xd=(x-x_prev)/dt;x_prev=x;
 actualizarActivacion(theta);
 if(!control_on || !excite){d=0;dwell=0;}
 else if(dwell--<=0){rng^=rng<<13;rng^=rng>>17;rng^=rng<<5;
  d=(rng&1)?D_AMPL:-D_AMPL;dwell=4+(rng%16);}
 float u_ang=Kang_p*theta+Kang_d*gy;
 float u_pos=usePos?-(Kpos_p*x+Kpos_d*xd):0.0f;
 float uc=inv*(u_ang+u_pos);
 int cmd=control_on?(int)constrain(uc+d,-255,255):0;
 int ua=control_on?aplicado(cmd):0;
 if(control_on){setMot(enableAPin,motorAPin1,motorAPin2,cmd);setMot(enableBPin,motorBPin1,motorBPin2,cmd);}else parar();
 // y[k] medido ANTES de aplicar u[k]. seq cuenta incluso tramas descartadas.
 char line[240];
 int n=snprintf(line,sizeof(line),"%lu,%lu,%lu,%.4f,%.3f,%.5f,%.4f,%.3f,%.1f,%d,%d,%.3f,%d,%d,%d\n",
  (unsigned long)seq++,(unsigned long)now,(unsigned long)elapsed,theta+SETPOINT_FIJO,gy,x,xd,uc,d,cmd,ua,SETPOINT_FIJO,control_on,usePos,abs(ua)==255);
 // No esperar al host para ejecutar el control. Las perdidas se detectan por seq.
 if(n>0 && n<(int)sizeof(line) && Serial.availableForWrite()>=n) Serial.write((uint8_t*)line,n);
}
