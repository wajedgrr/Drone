#pragma once
#include <Arduino.h>
struct W{ uint8_t regs[128]={}; uint8_t ptr=0; int n=0; bool ok=true, frozen=false; uint8_t id=0x68; float roll=0,pitch=0,bias[3]={2,-1.5,3},rate[3]={0,0,0},noise=0.1; unsigned s=1;
 bool libre=false; float f[3]={0,0,1}; // en vol : force specifique (g) au lieu de la gravite

 float rnd(){s=s*1103515245+12345;return ((s>>16)&0x7fff)/32767.f-0.5f;}
 void begin(int,int,int){} void setTimeOut(int){} void beginTransmission(uint8_t){n=0;}
 void write(uint8_t v){ if(n++==0)ptr=v; else regs[ptr]=v; }
 uint8_t endTransmission(bool=true){return ok?0:2;}
 void put(int r,float v){int16_t x=(int16_t)v;regs[r]=(uint16_t)x>>8;regs[r+1]=x&255;}
 size_t requestFrom(uint8_t,size_t c){ if(!ok)return 0; regs[0x75]=id;
  if(ptr==0x3B&&!frozen){float r=roll/57.2958f,p=pitch/57.2958f; float a[3]={-sinf(p),sinf(r)*cosf(p),cosf(r)*cosf(p)}; if(libre)for(int i=0;i<3;i++)a[i]=f[i];
   for(int i=0;i<3;i++){put(0x3B+2*i,(a[i]+rnd()*0.01f)*4096);put(0x43+2*i,(bias[i]+rate[i]+rnd()*noise)*65.5f);}}
  return c;}
 uint8_t read(){return regs[ptr++];} };
extern W Wire;
