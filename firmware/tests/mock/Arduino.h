#pragma once
#include <cstdint>
#include <cstdio>
#include <cstdarg>
#include <cstring>
#include <cmath>
#include <cctype>
#include <string>
#include <deque>
#include <algorithm>
using std::min; using std::max;
#define RAD_TO_DEG 57.29577951f
#define constrain(x,a,b) ((x)<(a)?(a):((x)>(b)?(b):(x)))
#define DEG_TO_RAD 0.01745329252f
#define LOW 0
#define HIGH 1
#define OUTPUT 1
#define ARDUINO_USB_CDC_ON_BOOT 1
extern uint64_t NOW; extern int DUTY[32]; extern int MV;
inline uint32_t micros(){return (uint32_t)NOW;} inline uint32_t millis(){return (uint32_t)(NOW/1000);}
void delay(uint32_t ms);
inline void pinMode(int,int){} inline void digitalWrite(int,int){}
inline bool ledcAttach(int,uint32_t,uint8_t){return true;} inline void ledcWrite(int p,int d){DUTY[p]=d;}
inline uint32_t analogReadMilliVolts(int){return MV;}
inline uint32_t esp_random(){static uint32_t x=12345;x=x*1103515245u+12345u;return x>>8;}
struct String{std::string s;String(const char*c=""):s(c){}size_t length()const{return s.size();}const char*c_str()const{return s.c_str();}};
struct S{ std::deque<char> in; std::string out; void begin(int){} void setTxTimeoutMs(int){}
 int available(){return in.size();} int read(){char c=in.front();in.pop_front();return c;}
 void println(const char*s){out+=s;out+="\n";}
 void printf(const char*f,...){char b[512];va_list a;va_start(a,f);vsnprintf(b,512,f,a);va_end(a);out+=b;} };
extern S Serial;
