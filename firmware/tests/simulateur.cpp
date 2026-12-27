// Firmware V0.8 execute en temps reel sur PC, avec un faux MPU6050 et une vraie prise UDP.
// Permet d'essayer l'application sans carte. Voir lancer_simulateur.py.
#include <Arduino.h>
#include <Wire.h>
#include <esp_task_wdt.h>
#include <chrono>
#include <thread>
uint64_t NOW=0,LASTFEED=0,MAXGAP=0; bool WDT=false; int DUTY[32]; int MV=1950; S Serial; W Wire;
static uint64_t horloge(){static auto t0=std::chrono::steady_clock::now();return std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now()-t0).count();}
// Attente active : sous Windows, une pause de 4 ms en dure environ 15.
void delay(uint32_t ms){uint64_t fin=horloge()+ms*1000ull;while(horloge()<fin)std::this_thread::yield();NOW=horloge();}
#include INO
int main(){
 Wire.tof=true; setup();
 for(;;){
  NOW=horloge(); double t=NOW/1e6;
  // Le drone oscille doucement, comme tenu a la main.
  Wire.roll=6*sin(t*.8); Wire.pitch=4*sin(t*.5);
  Wire.rate[0]=6*.8*cos(t*.8)*1; Wire.rate[1]=4*.5*cos(t*.5);
  Wire.tofZ=.6+.05*sin(t*.7); // tenu a la main, a 60 cm du sol
  loop();
  if(!Serial.out.empty()){fputs(Serial.out.c_str(),stdout);fflush(stdout);Serial.out.clear();}
  std::this_thread::sleep_for(std::chrono::milliseconds(1));
 }
}
