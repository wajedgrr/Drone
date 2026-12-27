// Stabilisation du firmware V0.8 contre un modele du drone (copie debridee, PC uniquement).
#include <Arduino.h>
#include <Wire.h>
#include <esp_task_wdt.h>
uint64_t NOW=0,LASTFEED=0,MAXGAP=0; bool WDT=false; int DUTY[32]; int MV=2000; S Serial; W Wire;
void delay(uint32_t ms){NOW+=ms*1000ull;}
#include INO
double EXPO=2;  // poussee des moteurs du modele = commande ^ EXPO (1er argument)
double T[4],w[3],an[3]; const int P[4]={1,3,4,7};
void snd(const char*s){for(;*s;s++)Serial.in.push_back(*s);}
void phys(double dt,const double*sc,double tau,double in,int flip){
 static const int X[4]={1,1,-1,-1},Y[4]={1,-1,-1,1},Z[4]={1,-1,1,-1}; double t[3]={0,0,0};
 for(int i=0;i<4;i++){double u=DUTY[P[i]]/1023.;T[i]+=(pow(u,EXPO)*.35-T[i])*dt/tau;double f=T[i]*sc[i];t[0]+=Y[i]*.0389*f;t[1]-=X[i]*.0389*f;t[2]+=Z[i]*.012*f;}
 double I[3]={.00012*in,.00012*in,.0002*in}; for(int i=0;i<3;i++){w[i]+=(i==flip?-1:1)*t[i]/I[i]*dt;an[i]+=w[i]*57.29578*dt;Wire.rate[i]=w[i]*57.29578;}
 Wire.roll=an[0];Wire.pitch=an[1];}
int fails=0;
void test(const char*n,double r,double p,double y,const double*sc,double tau,double in,int flip,bool expect){
 for(int i=0;i<3;i++){w[i]=0;an[i]=0;Wire.rate[i]=0;} for(double&t:T)t=.147; Wire.roll=Wire.pitch=0;
 snd("desarm\nreset\ncal\narm\nstab 65\n"); for(int i=0;i<5;i++)loop();
 roulis=an[0]=r; tangage=an[1]=p; an[2]=lacet-0+0; lacetVoulu=lacet+y; double y0=an[2]; Wire.roll=r;Wire.pitch=p;
 double worst=0,mxt=0; bool cut=false; uint64_t t0=NOW;
 while(NOW-t0<7500000){loop();NOW+=500;phys(.0005,sc,tau,in,flip); if(etat!=ARME){cut=true;break;}
  double m=max(fabs(an[0]),fabs(an[1])); mxt=max(mxt,m); if(NOW-t0>5000000) worst=max(worst,max(m,fabs(an[2]-y0-y)));}
 bool ok=!cut&&worst<3; printf("%s %-36s ecart final %.2f deg, angle max %.1f, %s\n",ok==expect?"OK  ":"FAIL",n,worst,mxt,cut?"COUPURE":"stable"); fails+=ok!=expect;}
int main(int argc,char**argv){ if(argc>1)EXPO=atof(argv[1]); if(argc>2)Wire.rot=atoi(argv[2]);  setup(); double e[4]={1,1,1,1},m5[4]={1.05,.95,.95,1.05},m10[4]={1,1,.9,1},c[4]={.95,.86,.86,.95};
 test("roulis 20 deg",20,0,0,e,.045,1,-1,true); test("tangage -20 deg",0,-20,0,e,.045,1,-1,true); test("lacet +30 deg",0,0,30,e,.045,1,-1,true);
 test("roulis+tangage+lacet",15,-15,20,e,.045,1,-1,true); test("moteurs G/D +-5 %",0,0,0,m5,.045,1,-1,true); test("moteur 3 a -10 %",0,0,0,m10,.045,1,-1,true);
 test("inertie x0,7",20,10,0,e,.045,.7,-1,true); test("inertie x1,5",20,10,0,e,.045,1.5,-1,true); test("moteurs lents 70 ms",20,10,0,e,.07,1,-1,true); test("cumul",10,-10,0,c,.055,.8,-1,true);
 test("signe roulis inverse (doit echouer)",5,0,0,e,.045,1,0,false); test("signe tangage inverse (doit echouer)",0,5,0,e,.045,1,1,false); test("signe lacet inverse (doit echouer)",0,0,5,e,.045,1,2,false);
 // ---- pilotage par les manettes, contre le modele du drone
 {
  const double s[4]={1.03,.98,.99,1.02}; long n=0; for(int i=0;i<3;i++){w[i]=an[i]=0;Wire.rate[i]=0;} for(double&t:T)t=0; Wire.roll=Wire.pitch=0;
  snd("desarm\nreset\ncal\n"); loop(); udp.rx.push_back("C 1 arm"); udp.rx.push_back("C 2 pilote"); loop(); loop();
  auto vol=[&](int ms,int g,int r,int t,int l){ double mx=0; for(int i=0;i<ms*2;i++){ if(i%100==0){char b[60];snprintf(b,60,"P %ld %d %d %d %d",++n,g,r,t,l);udp.rx.push_back(b);} loop();NOW+=500;phys(.0005,s,.045,1,-1);mx=max(mx,max(fabs(an[0]),fabs(an[1])));} return mx; };
  auto v=[&](const char*nom,bool b){printf("%s %-36s roulis %.1f tangage %.1f\n",b&&etat==ARME?"OK  ":"FAIL",nom,an[0],an[1]);fails+=!(b&&etat==ARME);};
  vol(100,0,0,0,0); double mx=vol(4000,93,0,0,0); v("pilotage : montee des gaz a plat",mx<8&&fabs(an[0])<1&&fabs(an[1])<1);
  mx=vol(2000,93,100,0,0); v("pilotage : 10 deg a droite",fabs(an[0]-10)<1&&fabs(an[1])<1&&mx<14);
  mx=vol(2000,93,0,0,0); v("pilotage : manette lachee",fabs(an[0])<1&&fabs(an[1])<1);
  vol(2000,93,-50,100,0); v("pilotage : gauche et avant",fabs(an[0]+5)<1&&fabs(an[1]-10)<1);
  vol(1500,93,0,0,0); double y0=an[2]; vol(2000,93,0,0,50); double dy=an[2]-y0; printf("     rotation de %.0f deg en 2 s (demande : 60)\n",dy); v("pilotage : rotation a gauche 30 deg/s",dy>48&&dy<66&&fabs(an[0])<2);
  // Le cap vise avance encore pendant le freinage : 30^2 / (2 x 120) = 3,75 deg.
  double depart=lacetVoulu,haut=an[2]; for(int q=0;q<30;q++){vol(100,93,0,0,0);haut=max(haut,an[2]);} double cap=lacetVoulu; printf("     apres rotation : freinage %.1f deg, depassement %.1f deg, erreur finale %.1f deg\n",cap-depart,haut-cap,an[2]-cap); v("pilotage : cap tenu apres rotation",fabs(cap-depart-3.75)<1&&haut-cap<3&&fabs(an[2]-cap)<1);
 }
 printf(fails?"%d ECHEC(S)\n":"TOUT PASSE\n",fails); return fails;}
