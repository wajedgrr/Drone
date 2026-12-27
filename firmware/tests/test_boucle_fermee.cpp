// Stabilisation du firmware V0.5 contre un modele du drone (copie debridee, PC uniquement).
#include <Arduino.h>
#include <Wire.h>
#include <esp_task_wdt.h>
uint64_t NOW=0,LASTFEED=0,MAXGAP=0; bool WDT=false; int DUTY[32]; int MV=2000; S Serial; W Wire;
void delay(uint32_t ms){NOW+=ms*1000ull;}
#include INO
double T[4],w[3],an[3]; const int P[4]={1,3,4,7};
void snd(const char*s){for(;*s;s++)Serial.in.push_back(*s);}
void phys(double dt,const double*sc,double tau,double in,int flip){
 static const int X[4]={1,1,-1,-1},Y[4]={1,-1,-1,1},Z[4]={1,-1,1,-1}; double t[3]={0,0,0};
 for(int i=0;i<4;i++){double u=DUTY[P[i]]/1023.;T[i]+=(u*u*.35-T[i])*dt/tau;double f=T[i]*sc[i];t[0]+=Y[i]*.0389*f;t[1]-=X[i]*.0389*f;t[2]+=Z[i]*.012*f;}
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
int main(){ setup(); double e[4]={1,1,1,1},m5[4]={1.05,.95,.95,1.05},m10[4]={1,1,.9,1},c[4]={.95,.86,.86,.95};
 test("roulis 20 deg",20,0,0,e,.045,1,-1,true); test("tangage -20 deg",0,-20,0,e,.045,1,-1,true); test("lacet +30 deg",0,0,30,e,.045,1,-1,true);
 test("roulis+tangage+lacet",15,-15,20,e,.045,1,-1,true); test("moteurs G/D +-5 %",0,0,0,m5,.045,1,-1,true); test("moteur 3 a -10 %",0,0,0,m10,.045,1,-1,true);
 test("inertie x0,7",20,10,0,e,.045,.7,-1,true); test("inertie x1,5",20,10,0,e,.045,1.5,-1,true); test("moteurs lents 70 ms",20,10,0,e,.07,1,-1,true); test("cumul",10,-10,0,c,.055,.8,-1,true);
 test("signe roulis inverse (doit echouer)",5,0,0,e,.045,1,0,false); test("signe tangage inverse (doit echouer)",0,5,0,e,.045,1,1,false); test("signe lacet inverse (doit echouer)",0,0,5,e,.045,1,2,false);
 printf(fails?"%d ECHEC(S)\n":"TOUT PASSE\n",fails); return fails;}
