// Adaptador ESP32-S3 para la ley calculada en MATLAB. Arduino-ESP32 3.x.
#include <Arduino.h>
#include <Wire.h>
#include "leyes.h"

const int ENA=13, A1M=12, A2M=14, ENB=9, B1M=10, B2M=11;
const int encLA=4, encLB=5, encRA=6, encRB=7, MPU=0x68;
const float cero=4.977598f, bias=0.268195f, referencia=0.0f;
const uint32_t periodo=10000;
volatile long izquierda=0, derecha=0;
uint32_t ultimo=0, secuencia=0, contacto=0;
float angulo=0, xPrevio=0;
bool filtroListo=false, activo=false, armadoSolicitado=false;
int tecnica=0; // Sin selección al encender.
void IRAM_ATTR pulsoIzq(){ izquierda+=digitalRead(encLB)?1:-1; }
void IRAM_ATTR pulsoDer(){ derecha+=digitalRead(encRB)?1:-1; }

void motores(int pwm){
  digitalWrite(A1M,pwm>=0); digitalWrite(A2M,pwm<0);
  digitalWrite(B1M,pwm>=0); digitalWrite(B2M,pwm<0);
  ledcWrite(ENA,abs(pwm)); ledcWrite(ENB,abs(pwm));
}
void detener(){ activo=false; armadoSolicitado=false; motores(0); }
float mando(float e,float de){
  float i=constrain((e+6.0f)/0.15f,0.0f,80.0f);
  float j=constrain((de+80.0f)/2.0f,0.0f,80.0f);
  int a=min(79,(int)i), b=min(79,(int)j);
  float f=i-a, g=j-b;
  const auto &v=ley[tecnica-1];
  return ((1-g)*((1-f)*v[b][a]+f*v[b][a+1])
            +g*((1-f)*v[b+1][a]+f*v[b+1][a+1]))/16.0f;
}
void comandos(){
  while(Serial.available()){
    char c=Serial.read();
    if(c=='?') Serial.printf("# BALANCE_FINAL_V1 %08lx\n",(unsigned long)FIRMA);
    if(c=='s') detener();
    if(c=='~') contacto=millis();
    if(c>='1' && c<='5' && !activo){
      tecnica=c-'0'; Serial.printf("# MODO %d\n",tecnica);
    }
    if(c=='a' && tecnica && !activo) armadoSolicitado=true;
  }
}
bool imu(float &acel,float &vel){
  Wire.beginTransmission(MPU); Wire.write(0x3B);
  if(Wire.endTransmission(false)!=0 || Wire.requestFrom(MPU,14,true)!=14) return false;
  uint8_t d[14]; for(int i=0;i<14;i++) d[i]=Wire.read();
  int16_t ax=(d[0]<<8)|d[1], az=(d[4]<<8)|d[5], gy=(d[10]<<8)|d[11];
  if(ax==0 && az==0) return false;
  acel=atan2f(ax,az)*RAD_TO_DEG; vel=-(gy/131.0f-bias);
  return isfinite(acel) && isfinite(vel);
}
void setup(){
  Serial.begin(230400);
  for(int pin:{A1M,A2M,B1M,B2M}) pinMode(pin,OUTPUT);
  ledcAttach(ENA,30000,8); ledcAttach(ENB,30000,8); motores(0);
  for(int pin:{encLA,encLB,encRA,encRB}) pinMode(pin,INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(encLA),pulsoIzq,RISING);
  attachInterrupt(digitalPinToInterrupt(encRA),pulsoDer,RISING);
  Wire.begin(21,47); Wire.setClock(400000); Wire.setTimeOut(5);
  Wire.beginTransmission(MPU); Wire.write(0x6B); Wire.write(0); Wire.endTransmission();
  ultimo=micros();
}
void loop(){
  comandos();
  uint32_t ahora=micros(), dt=ahora-ultimo;
  if(dt<periodo) return;
  ultimo=ahora;
  float acel,omega;
  if(!imu(acel,omega)){ detener(); filtroListo=false; ++secuencia; return; }
  if(!filtroListo){ angulo=acel; filtroListo=true; }
  angulo=0.98f*(angulo+0.01f*omega)+0.02f*acel;
  float theta=angulo-cero;
  if(armadoSolicitado){
    activo=fabsf(theta-referencia)<3 && millis()-contacto<600 && dt<20000;
    armadoSolicitado=false;
    Serial.println(activo?"# ARMADO":"# ARMADO RECHAZADO");
  }
  if(activo && (fabsf(theta-referencia)>35 || dt>20000 || millis()-contacto>600)) detener();
  float x=(izquierda+derecha)*0.5f/1945.0f*2*PI*0.037f;
  float dx=(x-xPrevio)*1e6f/dt; xPrevio=x;
  uint32_t inicio=micros();
  float uc=activo?mando(referencia-theta,-omega):0;
  uint32_t inferencia=micros()-inicio;
  int cmd=(int)constrain(uc,-255.0f,255.0f);
  int pwm=abs(cmd)<3?0:(cmd<0?-1:1)*min(255,abs(cmd)+30);
  motores(pwm);
  char linea[200];
  int n=snprintf(linea,sizeof(linea),"%lu,%lu,%lu,%.4f,%.3f,%.5f,%.4f,%.3f,0,%d,%d,0,%d,0,%d,%d,%lu\n",
    (unsigned long)secuencia++,(unsigned long)ahora,(unsigned long)dt,theta,omega,
    x,dx,uc,cmd,pwm,(int)activo,(int)(abs(pwm)==255),tecnica,(unsigned long)inferencia);
  if(n>0 && n<(int)sizeof(linea) && Serial.availableForWrite()>=n) Serial.write((uint8_t*)linea,n);
}
