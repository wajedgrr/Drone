#pragma once
#include <Arduino.h>
#define WIFI_AP 2
struct IPAddress { uint32_t v=0; };
struct WiFiMock { void mode(int){} bool softAP(const char*,const char*p,int,int,int){return strlen(p)>=8;} };
inline WiFiMock WiFi;
