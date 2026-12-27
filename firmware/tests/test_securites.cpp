// Securites, commandes et sens de reaction du firmware V0.3, avec un faux MPU6050.
#include <Arduino.h>
#include <Wire.h>
#include <esp_task_wdt.h>
uint64_t NOW=0,LASTFEED=0,MAXGAP=0; bool WDT=false; int DUTY[32]; int MV=2000; S Serial; W Wire;
void delay(uint32_t ms){NOW+=ms*1000ull;}
#include INO
int fails=0;
void ck(const char*n,bool b){printf("%s %s\n",b?"OK  ":"FAIL",n);fails+=!b;}
void run(int ms){uint64_t e=NOW+ms*1000ull;while(NOW<e){loop();NOW+=500;}}
void snd(const char*s){for(;*s;s++)Serial.in.push_back(*s);}
void cmd(const char*s){Serial.out.clear();snd(s);snd("\n");run(10);}
bool has(const char*s){return Serial.out.find(s)!=std::string::npos;}
int sum(){return DUTY[1]+DUTY[3]+DUTY[4]+DUTY[7];}
void clean(){Wire.ok=true;Wire.frozen=false;Wire.roll=Wire.pitch=0;Wire.noise=.1;for(float&r:Wire.rate)r=0;cmd("desarm");cmd("reset");cmd("cal");}
int main(){
 setup(); ck("demarrage : calibre, desarme, moteurs 0",calibre&&etat==DESARME&&sum()==0);
 ck("biais mesure",fabsf(biais[0]-2)<.05&&fabsf(biais[1]+1.5)<.05&&fabsf(biais[2]-3)<.05);
 cmd("m1 10"); ck("moteur refuse si desarme",sum()==0&&has("Refuse"));
 cmd("arm"); ck("armement",etat==ARME&&sum()==0);
 cmd("m2 10"); ck("m2 seul a 10 %",DUTY[3]==102&&sum()==102);
 cmd("m4 5"); ck("m4 remplace m2",DUTY[7]==51&&sum()==51);
 cmd("m1 21"); ck("21 % refuse",has("Refuse")&&DUTY[1]==0);
 cmd("m1 -5"); ck("negatif refuse",has("Refuse"));
 cmd("m5 10"); ck("m5 inconnu",has("inconnue")); cmd("m1 10z"); ck("suffixe refuse",has("inconnue"));
 cmd("m1 20"); run(1800); ck("tourne encore a 1,8 s",DUTY[1]==204); run(400); ck("coupe apres 2 s",sum()==0&&etat==ARME);
 run(8500); ck("desarme apres 10 s",etat==DESARME);
 cmd("arm");cmd("m3 20"); snd("x"); loop(); ck("x sans Entree coupe en une boucle",etat==URGENCE&&sum()==0);
 cmd("arm"); ck("rearmement refuse en urgence",etat==URGENCE); cmd("m1 10"); ck("moteur refuse en urgence",sum()==0);
 cmd("reset"); ck("reset -> desarme",etat==DESARME);
 Wire.roll=20; run(3000); ck("angle suit 20 deg",fabsf(roulis-20)<.5); cmd("arm"); ck("armement refuse incline",etat==DESARME);
 Wire.roll=0;Wire.pitch=-15; run(3000); ck("tangage suit -15",fabsf(tangage+15)<.5&&fabsf(roulis)<.5);
 clean();cmd("arm");cmd("m1 20"); Wire.roll=60; run(1500); ck("renversement -> urgence",etat==URGENCE&&sum()==0);
 clean();cmd("arm");cmd("m1 20"); Wire.ok=false; run(30); ck("I2C debranche -> urgence < 30 ms",etat==URGENCE&&sum()==0);
 clean();cmd("arm");cmd("m1 20"); Wire.frozen=true; run(120); ck("capteur fige -> urgence < 120 ms",etat==URGENCE&&sum()==0);
 clean(); ck("reprise apres panne",calibre&&etat==DESARME);
 Wire.noise=8; cmd("cal"); ck("calibration refusee si mouvement",!calibre); cmd("arm"); ck("armement refuse non calibre",etat==DESARME);
 Wire.noise=.1; Wire.ok=false; cmd("cal"); ck("cal sans capteur",!imuOk); cmd("arm"); ck("armement refuse sans IMU",etat==DESARME);
 clean(); cmd("arm"); cmd("cal"); ck("cal refusee si arme",has("Desarmez")&&etat==ARME);
 cmd("aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa"); ck("ligne trop longue ignoree",has("trop longue")); cmd("etat"); ck("puis commande normale",has("Etat ARME"));
 cmd("desarm"); printf("avant saut : intervalle max %.0f ms\n",MAXGAP/1000.); NOW=0xFFFFFFFFull-3000000; LASTFEED=NOW; dernierPasUs=micros(); derniereCommandeMs=millis(); Wire.rate[2]=10; float l0=lacet; run(6000); ck("passage par zero de micros(), lacet 10 deg/s",fabsf(lacet-l0-60)<1);
 LASTFEED=NOW; clean();
 cmd("stab 15"); ck("stab refuse si desarme",sum()==0&&has("Refuse"));
 cmd("arm"); cmd("stab 26"); ck("26 % de gaz refuse",has("Refuse")&&sum()==0);
 cmd("stab 15"); run(100); ck("a plat : 4 moteurs proches de 15 %",DUTY[1]>130&&DUTY[1]<175&&DUTY[3]>130&&DUTY[4]>130&&DUTY[7]>130&&DUTY[7]<175);
 Wire.roll=20; run(2500); ck("cote droit bas -> M2 M3 (droite) poussent plus",DUTY[3]>DUTY[1]+50&&DUTY[4]>DUTY[7]+50);
 int mx=max(max(DUTY[1],DUTY[3]),max(DUTY[4],DUTY[7])); ck("limite 35 % respectee",mx<=358);
 cmd("stab 15"); Wire.roll=0; Wire.pitch=20; run(2500); ck("nez bas -> M1 M2 (avant) poussent plus",DUTY[1]>DUTY[4]+50&&DUTY[3]>DUTY[7]+50);
 Wire.pitch=0; run(2500); cmd("stab 15"); Wire.rate[2]=20; run(200); ck("rotation gauche -> M2 M4 poussent plus",DUTY[3]>DUTY[1]&&DUTY[7]>DUTY[4]); Wire.rate[2]=0;
 cmd("stab 15"); cmd("m1 10"); ck("m1 quitte la stabilisation",DUTY[1]==102&&sum()==102);
 cmd("stab 15"); run(7900); ck("stab encore active a 7,9 s",sum()>0); run(300); ck("stab coupee apres 8 s",sum()==0&&etat==ARME);
 cmd("stab 20"); snd("x"); loop(); ck("x coupe la stabilisation",sum()==0&&etat==URGENCE);
 clean(); cmd("arm"); cmd("stab 20"); Wire.ok=false; run(30); ck("panne IMU coupe la stabilisation",sum()==0&&etat==URGENCE);
 clean(); cmd("arm"); cmd("stab 20"); Wire.roll=60; run(1500); ck("renversement coupe la stabilisation",sum()==0&&etat==URGENCE);
 clean(); cmd("arm"); cmd("stab 20"); cmd("desarm"); run(50); cmd("arm"); run(50); ck("rearmer ne relance pas les moteurs",sum()==0&&etat==ARME);
 printf("chien de garde : intervalle max %.0f ms\n",MAXGAP/1000.); ck("chien de garde nourri < 1000 ms",MAXGAP<1000000);
 printf(fails?"%d ECHEC(S)\n":"TOUT PASSE\n",fails); return fails;}
