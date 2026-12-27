// Vol et atterrissage automatique du firmware V0.7 (copie debridee, PC uniquement).
// Modele avec altitude, sol et trainee : en l'air, l'accelerometre ne mesure pas la gravite.
#include <Arduino.h>
#include <Wire.h>
#include <esp_task_wdt.h>
uint64_t NOW=0,LASTFEED=0,MAXGAP=0; bool WDT=false; int DUTY[32]; int MV=2000; S Serial; W Wire;
void delay(uint32_t ms){NOW+=ms*1000ull;}
#include INO
const int P[4]={1,3,4,7}; const double D=57.29578,G=9.81;
struct Cas{ double masse=.060,force=1,kz=.1,kxy=.25,biaisAz=0,derive=0; double chute=0; }; // chute : perte de poussee par seconde
Cas c; double T[4],w[3],an[3],vx,vy,z,vz,choc,perte; int fails=0; long np=0,nc=0; double tiltMax;
void snd(const char*s){for(;*s;s++)Serial.in.push_back(*s);}
void ordre(const char*s){char b[60];snprintf(b,60,"C %ld %s",++nc,s);udp.rx.push_back(b);}
void phys(double dt){ static const int X[4]={1,1,-1,-1},Y[4]={1,-1,-1,1},Z[4]={1,-1,1,-1}; static const double sc[4]={1.03,.98,.99,1.02};
 double t[3]={0,0,0},F=0; if(atterrissage)perte+=c.chute*dt;
 for(int i=0;i<4;i++){double u=DUTY[P[i]]/1023.;T[i]+=(u*u*.35-T[i])*dt/.045;double f=T[i]*sc[i]*c.force*(1-perte);F+=f;t[0]+=Y[i]*.0389*f;t[1]-=X[i]*.0389*f;t[2]+=Z[i]*.012*f;}
 double r=an[0]/D,p=an[1]/D,ax=F/c.masse*sin(p)-c.kxy*vx,ay=-F/c.masse*sin(r)-c.kxy*vy,az=F/c.masse*cos(r)*cos(p)-G-c.kz*vz; bool sol=z<=0;
 if(sol&&az<0){az=0;} vz+=az*dt; z+=vz*dt; double appui=0;
 if(z<=0){ if(vz<-.05){choc=-vz;} appui=vz<0?-vz/dt:0; if(vz<0)vz=0; z=0; vx=vy=ax=ay=0; for(int i=0;i<3;i++)w[i]=0; an[0]*=1-dt*20; an[1]*=1-dt*20; }
 else { double I[3]={.00012,.00012,.0002}; for(int i=0;i<3;i++){w[i]+=t[i]/I[i]*dt;an[i]+=w[i]*D*dt;} }
 for(int i=0;i<3;i++)Wire.rate[i]=w[i]*D; tiltMax=max(tiltMax,max(fabs(an[0]),fabs(an[1])));
 // Force specifique : acceleration + g. Le choc, etale sur 4 ms, sature a 8 g comme le capteur.
 static double fz=1; fz+=((az+appui+G)/G-fz)*dt/.004; Wire.libre=true; Wire.f[0]=-c.kxy*vx/G; Wire.f[1]=-c.kxy*vy/G; Wire.f[2]=min(7.9,fz+c.biaisAz); }
void pas(){ loop(); NOW+=500; phys(.0005); }
// Un pilote ideal amene le drone a l'altitude et a la vitesse verticale voulues.
void piloter(double ms,double zc,double vc,int r=0){ for(int i=0;i<ms*2;i++){ if(i%100==0){ double a=z<zc?min(1.5,2*(zc-z)):max(-1.5,2*(zc-z)); if(vc!=0)a=vc; double f=1+.25*(a-vz); double u=sqrt(max(0.,f)*c.masse*G/(4*.35*c.force)); char b[60]; snprintf(b,60,"P %ld %d %d 0 0",++np,min(100,(int)lround(u*100/GAZ_MAX*100)),r); udp.rx.push_back(b);} pas(); } }
void decoller(const Cas&k,double h){ c=k; Wire.libre=false; Wire.roll=Wire.pitch=0; MV=2000; perte=0; for(int i=0;i<3;i++){w[i]=an[i]=0;Wire.rate[i]=0;} Wire.bias[0]=2; for(double&t:T)t=0; z=vz=vx=vy=choc=0; Wire.f[0]=Wire.f[1]=0;Wire.f[2]=1;
 snd("desarm\nreset\ncal\n"); loop(); Wire.bias[0]+=k.derive; for(int i=0;i<6000;i++)pas(); /* batterie rechargee */ ordre("arm"); ordre("pilote"); for(int i=0;i<20;i++)pas();
 char b[60]; snprintf(b,60,"P %ld 0 0 0 0",++np); udp.rx.push_back(b); pas(); piloter(3000+h*1000,h,0); }
void ck(const char*n,bool b){printf("%s %s\n",b?"OK  ":"FAIL",n);fails+=!b;}
enum{LIAISON,BATTERIE,COMMANDE};
// Renvoie la vitesse au sol. Verifie qu'aucun moteur ne s'arrete en l'air et que tout s'arrete au sol.
double poser(const char*nom,const Cas&k,double h,double vc,int cause,double chocMax=1.5,double dureeMax=40){
 decoller(k,h); if(etat!=ARME||fabs(z-h)>.3){printf("FAIL %s : decollage rate z %.2f\n",nom,z);fails++;return 99;}
 if(vc!=0)piloter(vc>0?1500:800,0,vc); double z0=z,v0=vz; choc=0; tiltMax=0; Serial.out.clear(); uint64_t t0=NOW,sol=0; double haut=0,zmax=z; bool coupe=false;
 if(cause==BATTERIE)MV=1500; if(cause==COMMANDE)ordre("atterrir");
 for(int i=0;NOW-t0<65000000&&etat==ARME;i++){ if(cause!=LIAISON&&!atterrissage&&i%100==0){piloter(50,z,v0);} if(cause!=LIAISON&&i%200==0)udp.rx.push_back("H"); pas(); zmax=max(zmax,z); if(z>0)sol=0; else if(!sol)sol=NOW; }
 haut=z; coupe=haut>.05; double duree=(NOW-t0)/1e6,arret=sol?(NOW-sol)/1e6:-1; for(int i=0;i<400;i++)pas(); bool m0=DUTY[1]+DUTY[3]+DUTY[4]+DUTY[7]==0;
 bool ok=!coupe&&etat==DESARME&&m0&&choc<chocMax&&tiltMax<20&&duree<dureeMax&&Serial.out.find("ATTERRISSAGE")!=std::string::npos;
 printf("%s %-42s de %.1f m (%+.1f m/s) : monte a %.1f m, %4.1f s, choc %.2f m/s, arret %.1f s apres, incl. %.0f%s\n",ok?"OK  ":"FAIL",nom,z0,v0,zmax,duree,choc,arret,tiltMax,coupe?" COUPE EN L'AIR":""); fails+=!ok; return choc; }
int main(){ setup(); Cas n;
 // ---- pilotage : l'angle reel, pas seulement l'angle estime
 for(double d:{0.,.5}){ Cas k; k.derive=d; decoller(k,3); double mx=0; tiltMax=0; piloter(2000,3,0,100); mx=an[0]; piloter(3000,3,0); printf("     derive %.1f deg/s : manette 10 deg -> %.1f deg reels, lachee -> %.1f\n",d,mx,an[0]); ck("vol : angle reel correct",fabs(mx-10)<5&&tiltMax<16&&fabs(an[0])<4); }
 // ---- atterrissage
 poser("liaison perdue",n,1,0,LIAISON); poser("liaison perdue",n,3,0,LIAISON); poser("liaison perdue, haut",n,6,0,LIAISON);
 poser("batterie vide",n,3,0,BATTERIE); poser("demande du pilote",n,2,0,COMMANDE);
 poser("en pleine montee",n,2,1,LIAISON); poser("en pleine descente",n,4,-.8,LIAISON);
 Cas k; k.chute=.01; poser("batterie qui faiblit",k,3,0,BATTERIE); k=n; k.masse=.075; poser("drone de 75 g",k,3,0,LIAISON); k=n; k.masse=.045; poser("drone de 45 g",k,3,0,LIAISON);
 k=n; k.force=.85; poser("moteurs a 85 %",k,3,0,LIAISON); k=n; k.kz=1.33; k.kxy=3.3; poser("trainee de la simulation",k,3,0,LIAISON);
 k=n; k.biaisAz=.02; poser("accelerometre +0,02 g",k,3,0,LIAISON); k.biaisAz=-.01; poser("accelerometre -0,01 g",k,3,0,LIAISON); k.biaisAz=-.02; poser("LIMITE : accelerometre -0,02 g",k,3,0,LIAISON,2.5,60); k=n; k.derive=.5; poser("derive du gyroscope 0,5 deg/s",k,3,0,LIAISON);
 k=n; k.kz=1.33; k.kxy=3.3; poser("trainee de la simulation, haut",k,6,0,BATTERIE); k=n; k.chute=.02; k.masse=.07; poser("lourd et batterie qui s'effondre",k,3,0,BATTERIE);
 // ---- pendant la descente
 decoller(n,4); ordre("atterrir"); auto suite=[&](int ms){for(int i=0;i<ms*2;i++){if(i%200==0)udp.rx.push_back("H");pas();}}; suite(500); ck("descente en cours",atterrissage&&!strcmp(nomEtat(),"ATTERRIT"));
 piloter(500,8,1); ck("manettes ignorees pendant la descente",atterrissage&&vz<.2); for(const char*o:{"pilote","m1 10","stab 15","arm","cal"}){ordre(o);suite(20);} ck("commandes refusees pendant la descente",atterrissage&&etat==ARME&&DUTY[1]>300);
 udp.rx.push_back("X"); suite(10); ck("arret d'urgence : coupure immediate",etat==URGENCE&&DUTY[1]+DUTY[3]+DUTY[4]+DUTY[7]==0);
 decoller(n,2); ordre("atterrir"); suite(300); ordre("desarm"); suite(10); ck("desarm : coupure immediate",etat==DESARME&&DUTY[1]==0);
 // ---- au sol, avant le decollage
 decoller(n,0); for(int i=0;i<4000;i++){if(i%100==0){char b[60];snprintf(b,60,"P %ld 42 0 0 0",++np);udp.rx.push_back(b);}pas();} bool ausol=z==0&&gaz>35; uint64_t t0=NOW; while(etat==ARME&&NOW-t0<9000000)pas(); printf("     defaut au sol, gaz a 40 %% : arret en %.1f s\n",(NOW-t0)/1e6); ck("defaut avant le decollage : reste au sol et s'arrete",ausol&&etat==DESARME&&z<.05&&NOW-t0<9000000);
 printf(fails?"%d ECHEC(S)\n":"TOUT PASSE\n",fails); return fails;}
