/* COPIA EXPERIMENTAL: no validada en hardware. Ley base del archivo balance_HINF_usuario.ino.
   PWM registrado tras compensacion. No activar sin verificar signos y equilibrio. */
#include <Arduino.h>
#include <Wire.h>
#include <math.h>
// ====== CALIBRACION FIJA (robot ya calibrado en su cero; SIN espera de 2s) ======
const float GYRO_BIAS_FIJO   = 0.268195f;   // bias fijo del gyro Y [deg/s]
const float ANGULO_CERO_FIJO = 4.977598f;   // lectura del accel en el cero fisico [deg]
const float SETPOINT_FIJO    = 0.0f;        // trim de equilibrio relativo al cero [deg]
const int enableAPin=13,motorAPin1=12,motorAPin2=14, enableBPin=9,motorBPin1=10,motorBPin2=11;
const int encIzqA=4,encIzqB=5,encDerA=6,encDerB=7; const float PPR=1945.0,R_RUEDA=0.037;
const int SDA_PIN=21,SCL_PIN=47,MPU_ADDR=0x68,freq=30000,resolution=8;
const float dt=0.010,R2D=57.29578,ANG_CAIDA=35.0; const unsigned long DT_US=10000;
const int U_DEAD=30,PWM_MIN=3,PWM_MAX=255;
#define NB 5
const float num[NB]={ -9644.251425,14377.850121,4271.651618,-14402.416908,5348.033021 };
const float den[NB]={ 1.0,-1.024125,-0.727214,1.035496,-0.261415 };
float ebuf[NB]={0},ubuf[NB]={0}; float HGAIN=0.10;
float inv=1.0,gyroSign=-1.0; bool control_on=false;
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
 Serial.println("CAPTURA_HINF_V1: a=armar s=parar e=excitar ~=heartbeat. Configuracion fija.");}

// Sin cambios de ganancias durante una corrida. Excitacion inicialmente desactivada.
unsigned long t_ant=0, lastHost=0;
uint32_t seq=0, rng=123456789; bool excite=false;
float d=0; int dwell=0;
const float D_AMPL=2.0f; // candidato inicial, NO amplitud validada
int aplicado(int p){if(abs(p)<PWM_MIN)return 0;return (p<0?-1:1)*min(abs(p)+U_DEAD,PWM_MAX);}
void resetControl(){for(int i=0;i<NB;i++){ebuf[i]=0;ubuf[i]=0;}}
void loop(){
 while(Serial.available()){
  char c=Serial.read();
  if(c=='~') lastHost=millis();
  if(c=='?') Serial.println("# CAPTURA_HINF_V1");
  if(c=='s'){control_on=false;excite=false;d=0;parar();resetControl();}
  if(c=='a' && !control_on && fabs(ang-ANGULO_CERO_FIJO-SETPOINT_FIJO)<3 && millis()-lastHost<800){resetControl();control_on=true;excite=false;}
  if(c=='e' && control_on){excite=!excite;d=0;dwell=0;}
 }
 unsigned long now=micros(); if(now-t_ant<DT_US)return;
 unsigned long elapsed=now-t_ant;t_ant=now;
 float aa,gr;leer(aa,gr);float gy=gyroSign*(gr-GYRO_BIAS_FIJO);
 // Mantiene el filtro del controlador de referencia. dt real se registra para QA.
 ang=0.98f*(ang+gy*dt)+0.02f*aa;
 float theta=(ang-ANGULO_CERO_FIJO)-SETPOINT_FIJO;
 long enc=(encIzq+encDer)/2;
 float x=(enc/PPR)*2*M_PI*R_RUEDA, xd=(x-x_prev)/dt;x_prev=x;
 if(fabs(theta)>10 || millis()-lastHost>800 || elapsed>20000){control_on=false;excite=false;}
 if(!control_on || !excite){d=0;dwell=0;}
 else if(dwell--<=0){rng^=rng<<13;rng^=rng>>17;rng^=rng<<5;
  d=(rng&1)?D_AMPL:-D_AMPL;dwell=4+(rng%16);}
 float uc=0;
 if(control_on){
   float e=-theta/R2D;
   for(int i=NB-1;i>0;i--){ebuf[i]=ebuf[i-1];ubuf[i]=ubuf[i-1];} ebuf[0]=e;
   float u=0; for(int i=0;i<NB;i++)u+=num[i]*ebuf[i]; for(int j=1;j<NB;j++)u-=den[j]*ubuf[j]; u/=den[0];
   ubuf[0]=u; uc=u*inv*HGAIN; // Estado IIR sin excitacion, sin saturacion: igual al original.
   if(!isfinite(uc)){control_on=false;excite=false;d=0;uc=0;resetControl();}
 } else resetControl();
 int cmd=control_on?(int)constrain(uc+d,-255,255):0;
 int ua=control_on?aplicado(cmd):0;
 if(control_on){setMot(enableAPin,motorAPin1,motorAPin2,cmd);setMot(enableBPin,motorBPin1,motorBPin2,cmd);}else parar();
 // y[k] medido ANTES de aplicar u[k]. seq cuenta incluso tramas descartadas.
 char line[240];
 int n=snprintf(line,sizeof(line),"%lu,%lu,%lu,%.4f,%.3f,%.5f,%.4f,%.3f,%.1f,%d,%d,%.3f,%d,%d,%d\n",
  (unsigned long)seq++,(unsigned long)now,(unsigned long)elapsed,theta+SETPOINT_FIJO,gy,x,xd,uc,d,cmd,ua,SETPOINT_FIJO,control_on,0,abs(ua)==255);
 // No esperar al host para ejecutar el control. Las perdidas se detectan por seq.
 if(n>0 && n<(int)sizeof(line) && Serial.availableForWrite()>=n) Serial.write((uint8_t*)line,n);
}
