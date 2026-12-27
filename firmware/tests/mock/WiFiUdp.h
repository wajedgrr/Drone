#pragma once
#include <WiFi.h>
#include <vector>
#ifdef UDP_REEL  // simulateur : vraie prise reseau, voir udp_reel.cpp
bool udpOuvrir(uint16_t port);
int udpRecevoir(char* buf, int max, uint32_t* ip, uint16_t* port);
void udpEnvoyer(const char* buf, int n, uint32_t ip, uint16_t port);
#endif
struct WiFiUDP { std::deque<std::string> rx; std::vector<std::string> tx; std::string cur, out; IPAddress ip; uint16_t port=0;
#ifdef UDP_REEL
 bool begin(uint16_t p){return udpOuvrir(p);}
 int parsePacket(){char b[256];int n=udpRecevoir(b,256,&ip.v,&port);if(n<=0)return 0;cur.assign(b,n);return n;}
 int endPacket(){udpEnvoyer(out.data(),(int)out.size(),ip.v,port);return 1;}
#else
 bool begin(uint16_t){return true;}
 int parsePacket(){if(rx.empty())return 0;cur=rx.front();rx.pop_front();return (int)cur.size();}
 int endPacket(){tx.push_back(out);return 1;}
#endif
 int read(char*b,size_t n){size_t k=min(n,cur.size());memcpy(b,cur.data(),k);return (int)k;}
 IPAddress remoteIP(){return ip;} uint16_t remotePort(){return port;}
 int beginPacket(IPAddress,uint16_t){out.clear();return 1;} size_t write(const uint8_t*b,size_t n){out.append((const char*)b,n);return n;} };
