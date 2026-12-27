#pragma once
#include <Arduino.h>
struct W{ uint8_t regs[128]={}; uint8_t ptr=0; int n=0; bool ok=true, frozen=false; uint8_t id=0x68; float roll=0,pitch=0,bias[3]={2,-1.5,3},rate[3]={0,0,0},noise=0.1; unsigned s=1;
 int rot=0; void tourner(float*v){float x=v[0],y=v[1],c=cosf(rot/57.29578f),s=sinf(rot/57.29578f);v[0]=c*x+s*y;v[1]=c*y-s*x;} // carte tournee : fleche X a rot degres vers la gauche
 bool libre=false; float f[3]={0,0,1}; // en vol : force specifique (g) au lieu de la gravite

 float rnd(){s=s*1103515245+12345;return ((s>>16)&0x7fff)/32767.f-0.5f;}
 // VL53L1X : registres 16 bits, une mesure toutes les 55 ms apres le demarrage.
 bool tof=false,tofFige=false,tofInvalide=false; float tofZ=0.03f,tofMin=0.02f; double aberrant=0; uint8_t t[512]={}; int adr=0x68; uint16_t tp=0; uint64_t tofPret=0; uint16_t tofMm=0;
 void begin(int,int,int){} void setTimeOut(int){} void beginTransmission(uint8_t a){n=0;adr=a;}
 void write(uint8_t v){ if(adr==0x29){ if(n==0)tp=v<<8; else if(n==1)tp|=v; else {int r=tp+n-2; if(r<512){t[r]=v; if(r==0x87&&v==0x40)tofPret=NOW+55000; if(r==0x86&&v==1&&t[0x87]==0x40)tofPret+=55000;}} n++; return; }
  if(n++==0)ptr=v; else regs[ptr]=v; }
 uint8_t endTransmission(bool=true){return adr==0x29&&!tof?2:ok?0:2;}
 void put(int r,float v){int16_t x=(int16_t)v;regs[r]=(uint16_t)x>>8;regs[r+1]=x&255;}
 size_t requestFrom(uint8_t a,size_t c){ if(!ok)return 0;
  if(a==0x29){ if(!tof)return 0; t[0x10F&511]=0xEA;t[0x110&511]=0xCC;t[0xE5]=3;t[0xDE]=1;t[0xDF]=0x90; bool pret=t[0x87]==0x40&&NOW>=tofPret; t[0x31]=pret?3:2;
   if(tp==0x89){ if(!tofFige){double z=max(tofZ,tofMin); if((rnd()+.5)<aberrant)z=(rnd()+.5)*3.4; tofMm=(uint16_t)max(0.,(z+rnd()*.02)*1000);} bool ko=tofInvalide||tofZ>3.8; t[0x89]=ko?0x04:0x09; t[0x96]=tofMm>>8;t[0x97]=tofMm&255; } return c; } regs[0x75]=id;
  if(ptr==0x3B&&!frozen){float r=roll/57.2958f,p=pitch/57.2958f; float a[3]={-sinf(p),sinf(r)*cosf(p),cosf(r)*cosf(p)}; if(libre)for(int i=0;i<3;i++)a[i]=f[i]; float g[3]={rate[0],rate[1],rate[2]}; tourner(a); tourner(g);
   for(int i=0;i<3;i++){put(0x3B+2*i,(a[i]+rnd()*0.01f)*4096);put(0x43+2*i,(bias[i]+g[i]+rnd()*noise)*65.5f);}}
  return c;}
 uint8_t read(){return adr==0x29?t[tp++&511]:regs[ptr++];} };
extern W Wire;
