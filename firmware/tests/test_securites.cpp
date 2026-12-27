// Securites, commandes et sens de reaction du firmware V0.8, avec un faux MPU6050.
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
// Incline en 0,5 s, avec la vitesse correspondante au gyroscope.
void pencher(float a,bool enRoulis){float&x=enRoulis?Wire.roll:Wire.pitch;float&v=Wire.rate[enRoulis?0:1];float x0=x;v=(a-x0)*2;for(int i=1;i<=50;i++){run(10);x=x0+(a-x0)*i/50;}v=0;}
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
 cmd("stab 15"); Wire.roll=0; pencher(20,0); run(2500); ck("nez bas -> M1 M2 (avant) poussent plus",DUTY[1]>DUTY[4]+50&&DUTY[3]>DUTY[7]+50);
 Wire.pitch=0; run(2500); cmd("stab 15"); Wire.rate[2]=20; run(200); ck("rotation gauche -> M2 M4 poussent plus",DUTY[3]>DUTY[1]&&DUTY[7]>DUTY[4]); Wire.rate[2]=0;
 cmd("stab 15"); cmd("m1 10"); ck("m1 quitte la stabilisation",DUTY[1]==102&&sum()==102);
 cmd("stab 15"); run(7900); ck("stab encore active a 7,9 s",sum()>0); run(300); ck("stab coupee apres 8 s",sum()==0&&etat==ARME);
 cmd("stab 20"); snd("x"); loop(); ck("x coupe la stabilisation",sum()==0&&etat==URGENCE);
 clean(); cmd("arm"); cmd("stab 20"); Wire.ok=false; run(30); ck("panne IMU coupe la stabilisation",sum()==0&&etat==URGENCE);
 clean(); cmd("arm"); cmd("stab 20"); pencher(60,1); run(1500); ck("renversement coupe la stabilisation",sum()==0&&etat==URGENCE);
 clean(); cmd("arm"); cmd("stab 20"); cmd("desarm"); run(50); cmd("arm"); run(50); ck("rearmer ne relance pas les moteurs",sum()==0&&etat==ARME);
 // ---- liaison Wi-Fi
 auto pq=[&](const char*x){udp.rx.push_back(x);}; auto recu=[&](const char*x){for(auto&m:udp.tx)if(m.find(x)!=std::string::npos)return true;return false;};
 auto vie=[&](int ms){for(int i=0;i<ms;i+=100){pq("H");run(100);}};
 clean(); udp.tx.clear(); ck("mot de passe aleatoire de 10 caracteres",wifiOk&&strlen(motDePasse)==10);
 run(300); ck("rien d'emis sans application",udp.tx.empty());
 pq("bonjour"); run(300); ck("paquet inconnu ignore",udp.tx.empty()&&!clientConnu);
 vie(1000); int nt=0; for(auto&m:udp.tx)nt+=m.rfind("T DESARME 1 1",0)==0; ck("telemetrie a 10 Hz",nt>=9&&nt<=11);
 pq("C 1 arm"); run(10); ck("armement par Wi-Fi + accuse",etat==ARME&&armeParRadio&&recu("A 1")&&recu("L ARME"));
 pq("C 2 m1 10"); run(10); ck("moteur par Wi-Fi",DUTY[1]==102); vie(400); ck("reste arme avec presence",etat==ARME);
 run(380); ck("encore arme avant 0,5 s de silence",etat==ARME); run(130); ck("silence > 0,5 s -> desarme",etat==DESARME&&sum()==0);
 pq("C 3 arm"); run(10); pq("C 4 m1 10"); run(10); pq("C 5 desarm"); run(10); pq("C 5 desarm"); udp.tx.clear(); pq("C 5 desarm"); run(10); ck("doublon : accuse mais non execute",recu("A 5")&&etat==DESARME);
 pq("C 6 arm"); run(10); pq("C 7 desarm"); run(5); pq("C 7 arm"); run(5); ck("meme numero jamais rejoue",etat==DESARME);
 pq("C 8 arm"); run(10); pq("C 9 stab 20"); run(50); pq("X"); loop(); ck("X coupe en une boucle",etat==URGENCE&&sum()==0);
 pq("C 10 arm"); run(10); ck("armement refuse en urgence (Wi-Fi)",etat==URGENCE); pq("C 11 reset"); run(10); ck("reset par Wi-Fi",etat==DESARME);
 pq("C 12"); pq("C"); pq("C x arm"); pq("C 13 "); pq(std::string(200,'A').c_str()); pq(("C 14 "+std::string(200,'m')).c_str()); run(20); ck("paquets mal formes sans effet",etat==DESARME&&sum()==0);
 cmd("arm"); ck("armement USB",etat==ARME&&!armeParRadio); run(2000); ck("USB : pas de coupure sans Wi-Fi",etat==ARME);
 pq("C 15 m2 10"); run(10); ck("commande Wi-Fi apres armement USB",DUTY[3]==102&&armeParRadio); run(600); ck("puis perte Wi-Fi -> desarme",etat==DESARME);
 udp.tx.clear(); pq("C 16 wifi"); run(10); ck("mot de passe jamais envoye par radio",!recu(motDePasse));
 pq("C 17 cal"); udp.tx.clear(); loop(); int tc=0; for(auto&m:udp.tx)tc+=m[0]=='T'; ck("telemetrie pendant la calibration",tc>=18&&calibre);
 // ---- pilotage
 long np=0; auto man=[&](int g,int r,int t,int l){char b[60];snprintf(b,60,"P %ld %d %d %d %d",++np,g,r,t,l);pq(b);}; int nc=1000;
 auto piloter=[&](int dur,int g,int r,int t,int l){for(int i=0;i<dur;i+=50){man(g,r,t,l);run(50);}};
 auto ordre=[&](const char*x){char b[60];snprintf(b,60,"C %d %s",++nc,x);pq(b);run(10);};
 clean(); ordre("pilote"); ck("pilotage refuse si desarme",!modePilote); man(100,0,0,0); run(50); ck("manettes sans effet si desarme",sum()==0);
 ordre("arm"); piloter(500,100,0,0,0); ck("manettes sans effet hors pilotage",sum()==0&&etat==ARME);
 ordre("pilote"); piloter(1000,80,0,0,0); ck("gaz bloques tant qu'ils n'ont pas ete a zero",modePilote&&sum()==0&&etat==ARME);
 piloter(100,0,0,0,0); piloter(500,100,0,0,0); ck("montee progressive",gaz>4&&gaz<9);
 piloter(3000,100,0,0,0); ck("gaz brides a 25 %",fabsf(gaz-25)<.01&&DUTY[1]<=358);
 piloter(500,50,100,0,0); ck("manette a droite -> M1 M4 (gauche) poussent plus",fabsf(cibleRoulis-10)<.2&&DUTY[1]>DUTY[3]+50&&DUTY[7]>DUTY[4]+50);
 piloter(500,50,0,100,0); ck("manette en avant -> M3 M4 (arriere) poussent plus",fabsf(cibleTangage-10)<.2&&DUTY[4]>DUTY[1]+50&&DUTY[7]>DUTY[3]+50);
 piloter(500,50,0,0,100); ck("rotation a gauche -> M1 M3 poussent plus",DUTY[1]>DUTY[3]&&DUTY[4]>DUTY[7]);
 piloter(800,50,0,0,0); ck("manettes lachees -> retour a plat",fabsf(cibleRoulis)<.1&&fabsf(cibleTangage)<.1&&sum()>0);
 man(0,0,0,0); run(10); ck("gaz a zero : coupure immediate",sum()==0&&etat==ARME); 
 piloter(1000,50,0,0,0); long vieux=np-5; char bv[60]; snprintf(bv,60,"P %ld 0 100 100 100",vieux); pq(bv); run(20); ck("paquet en retard ignore",gazDemande>10&&roulisDemande==0);
 for(const char*x:{"P 99999 101 0 0 0","P 99999 -1 0 0 0","P 99999 50 200 0 0","P 99999 50 0 0","P 99999 50 0 0 0 7","P a b c d e"})pq(x); run(20); ck("manettes invalides ignorees",dernierNumeroManettes==np&&fabsf(gazDemande-12.5)<.01);
 piloter(12000,40,0,0,0); ck("pilotage continu au-dela de 10 s",etat==ARME&&sum()>0);
 man(40,100,100,0); run(20); for(int i=0;i<3;i++){pq("H");run(100);} ck("silence 0,3 s -> a plat, moteurs actifs",etat==ARME&&roulisDemande==0&&sum()>0);
 for(int i=0;i<3;i++){pq("H");run(100);} ck("manettes muettes 0,5 s -> desarme malgre la presence",etat==DESARME&&sum()==0);
 ordre("arm"); piloter(100,0,0,0,0); ck("rearmer ne reprend pas le pilotage",!modePilote&&sum()==0);
 ordre("pilote"); piloter(100,0,0,0,0); piloter(1000,60,0,0,0); pq("X"); loop(); ck("arret d'urgence en pilotage",etat==URGENCE&&sum()==0); piloter(500,60,0,0,0); ck("manettes sans effet apres l'arret",sum()==0);
 ordre("reset"); ordre("arm"); ordre("pilote"); for(int i=0;i<11000&&etat==ARME;i+=50){man(0,0,0,0);run(50);} ck("gaz a zero pendant 10 s -> desarme",etat==DESARME);
 ordre("arm"); ordre("pilote"); piloter(100,0,0,0,0); piloter(1000,60,0,0,0); ordre("m1 10"); piloter(200,60,0,0,0); ck("essai moteur quitte le pilotage",!modePilote&&sum()==102);
 ordre("reset"); ordre("arm"); ordre("pilote"); piloter(100,0,0,0,0); piloter(1000,60,0,0,0); ck("banc : pas d'atterrissage automatique",!MODE_VOL&&sum()>0); ordre("atterrir"); ck("banc : atterrir coupe aussitot",etat==DESARME&&sum()==0&&!atterrissage);
 // ---- batterie
 auto bat=[&](double v){MV=(int)(v*500);}; auto neuf=[&](double v){bat(0);cmd("desarm");cmd("reset");run(200);bat(v);run(200);};
 clean(); neuf(0); ck("USB seul : batterie non mesuree",batterie==BATT_ABSENTE); cmd("arm"); ck("USB seul : armement permis avec avertissement",etat==ARME&&has("non mesuree"));
 neuf(4.0); ck("branchement sans fausse alerte",batterie==BATT_OK&&fabsf(tension-4)<.01);
 cmd("arm"); ck("4,0 V : armement",etat==ARME);
 neuf(3.55); cmd("arm"); ck("3,55 V : armement refuse",etat==DESARME&&has("trop faible"));
 neuf(3.4); ck("3,4 V : faible",batterie==BATT_FAIBLE); cmd("arm"); ck("faible : armement refuse",etat==DESARME);
 neuf(4.0); cmd("arm"); cmd("stab 15"); Serial.out.clear(); bat(3.4); run(2500); ck("faible en marche : alerte sans coupure",batterie==BATT_FAIBLE&&etat==ARME&&sum()>0&&has("Batterie faible"));
 Serial.out.clear(); for(int i=0;i<10;i++){bat(i%2?3.47:3.53);run(200);} ck("pas d'alertes repetees autour du seuil",!has("Batterie faible"));
 neuf(3.9); cmd("arm"); cmd("stab 15"); for(int i=0;i<6;i++){bat(3.0);run(200);bat(3.8);run(600);} ck("creux de 0,2 s : pas de coupure",etat==ARME&&sum()>0&&batterie!=BATT_VIDE);
 neuf(3.9); cmd("arm"); cmd("stab 15"); bat(3.0); int ms=0; while(etat==ARME&&ms<6000){run(50);ms+=50;} printf("coupure batterie vide en %d ms\n",ms); ck("3,0 V durable : moteurs coupes en moins de 3 s",batterie==BATT_VIDE&&etat==DESARME&&sum()==0&&ms<3000);
 bat(3.65); run(3000); cmd("arm"); ck("la remontee au repos ne suffit pas",batterie==BATT_VIDE&&etat==DESARME&&has("vide"));
 bat(4.1); run(3000); cmd("arm"); ck("batterie rechargee : armement",batterie==BATT_OK&&etat==ARME);
 cmd("stab 15"); bat(0); run(3000); ck("fil de mesure coupe en marche : arret",etat==DESARME&&sum()==0);
 neuf(4.0); cmd("arm"); cmd("m1 10"); snd("x"); loop(); bat(3.0); run(3000); ck("batterie vide ne leve pas l'arret d'urgence",etat==URGENCE);
 neuf(3.4); vie(100); udp.tx.clear(); vie(200); ck("etat de la batterie transmis",recu(" 3.40 2"));
 neuf(4.0);
 // ---- derive du gyroscope, drone desarme (Wire.rate sans changement d'angle = derive)
 clean(); float b0=biais[0],b2=biais[2]; Wire.rate[0]=.5; Wire.rate[2]=-.4; run(8000); ck("derive au sol corrigee",fabs(biais[0]-b0-.5)<.05&&fabs(biais[2]-b2+.4)<.05);
 clean(); b0=biais[0]; Wire.rate[0]=.6; for(int i=0;i<200;i++){Wire.roll+=.03;run(50);} ck("inclinaison lente a la main : pas prise pour une derive",fabs(biais[0]-b0)<.05&&fabs(roulis-Wire.roll)<1);
 clean(); b2=biais[2]; Wire.rate[2]=5; run(4000); ck("rotation franche : pas prise pour une derive",fabs(biais[2]-b2)<.05);
 clean(); cmd("arm"); cmd("stab 15"); b0=biais[0]; Wire.rate[0]=.5; run(4000); ck("moteurs en marche : biais inchange",etat==ARME&&biais[0]==b0); clean();
 printf("chien de garde : intervalle max %.0f ms\n",MAXGAP/1000.); ck("chien de garde nourri < 1000 ms",MAXGAP<1000000);
 printf(fails?"%d ECHEC(S)\n":"TOUT PASSE\n",fails); return fails;}
