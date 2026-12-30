// Renders the frames of the README demo with the real sketch. Old header: finds a Wi-Fi ELM327 by itself, protocol fallback, shift beep, settings, every changed screen.
#include "sketch.cpp"
unsigned long g_ms=1000; int g_pin[64],g_ledc[64],g_tone,g_ldr=100; bool g_restart=false; std::function<void()> g_onDelay; std::string g_log; SerialStub Serial; EspClass ESP; SDClass SD;
std::map<std::string,std::vector<uint8_t>> g_prefs; std::map<std::string,std::string> g_fs; bool g_sd=true; uint16_t g_screen[320*240];
std::vector<Net> g_wifi; bool g_wifiDrop=false,g_wifiMute=false; WiFiClass WiFi; std::vector<int16_t> g_pcm; int g_beeps=0; bool g_beepRun=false;
static float eRpm=3150,eSpd=72,eThr=80; static char proto='0'; static bool eIgn=true;
std::string elmAnswer(std::string c){ char b[80];
  if(c=="ATI") return "ELM327 v1.5"; if(c.substr(0,5)=="ATSPA"){proto=c[5];return "OK";} if(c.substr(0,4)=="ATSP"){proto=c[4];return "OK";} if(c=="ATDPN") return std::string(1,proto); if(c=="ATDP") return "ISO 9141-2"; if(c=="ATRV") return "14.1V"; if(c[0]=='A') return "OK";
  if(proto!='3'||!eIgn) return "UNABLE TO CONNECT";                         // cheap clone: automatic search fails on the K-line
  if(c=="0100") return "BUS INIT: OK\r4100BE3EA813"; if(c=="0120") return "NO DATA"; if(c=="0101") return "410100000000";
  std::string p=c.substr(2,2),h="41"+p; if(p=="0C"){snprintf(b,80,"%s%04X",h.c_str(),(int)(eRpm*4));return b;} if(p=="0D"){snprintf(b,80,"%s%02X",h.c_str(),(int)eSpd);return b;} if(p=="11"){snprintf(b,80,"%s%02X",h.c_str(),(int)(eThr*2.55f));return b;}
  std::map<std::string,std::string> m={{"05","80"},{"0F","41"},{"04","E6"},{"0B","3C"}}; return m.count(p)?h+m[p]:"NO DATA"; }

// A short simulated drive (1st to 4th gear); writes gif/NNNN.ppm and gif/drive.csv.
int main(){
  prefs.putFloat("gsw",0); setup(); calStep=0; elmReady=true; g_wifi.clear();
  for(int i=0;i<5;i++) setShift[i]=5600; setShiftDef=5600; setRedZone=6000; sleepActive=millis();
  const int FPS=20; const int ORD[]={1,2,8,6,5,9}; const int ND=6; const float SEG=4.2f;
  float rpm=1900; int g=1; float hold=0; int n=(int)(ND*SEG*FPS); FILE*csv=fopen("gif/drive.csv","w"); pageIdx=0; dashStyle=1;
  const float acc[6]={0,2100,1350,820,430,250}; float cool=81, thr=70; double t=0; bool cruise=false; uint32_t ns=0; float dist=0;
  for(int f=-20;f<n;f++){
    for(int k=0;k<10;k++){ const float dt=1.0f/FPS/10; if(f>=0) t+=dt;
      if(f<0) rpm=1900;
      else if(hold>0){ hold-=dt; float to=(rpm); (void)to; rpm-=dt/0.28f*2350*(g==2?1.12f:g==3?0.86f:0.66f); thr=8; if(hold<=0) thr=78; }
else if(!cruise){ rpm+=acc[g]*dt*(1.15f-rpm/14000); thr+=(82-thr)*dt*6; if(rpm>5950&&g<3){ g++; hold=0.28f; } else if(g==3&&rpm>5450) cruise=true; }
      else { thr+=(0-thr)*dt*12; float v=rpm/1000*KMH_PER_1000[g-1]-24*dt; rpm=v/KMH_PER_1000[g-1]*1000; if(g==3&&v<74){ g=2; rpm=v/KMH_PER_1000[1]*1000; } if(v<46) cruise=false; }
      cool+=dt*0.28f;
      g_ms+=5; if(g_ms>=ns){ ns=g_ms+65; static float sp=0; float want=rpm/1000*KMH_PER_1000[g-1]; if(hold<=0) sp=want; 
        auto put=[&](int p,float v){ vals[p]=v; valTime[p]=g_ms; smoothSample(p,v,g_ms); };
        put(0x0C,rpm); put(0x0D,sp); put(0x05,cool); put(0x11,thr); put(0x04,thr); put(0x0F,24); vals[PSEUDO_VBAT]=14.1f+0.1f*sinf(t); valTime[PSEUDO_VBAT]=g_ms; dist+=sp/3600*0.07f; tripKm=12.4+dist; gearShown=g; updateShift(); } }
    int d=ORD[std::min(ND-1,std::max(0,(int)(f/(SEG*FPS))))];
    if(d!=dashStyle){ dashStyle=d; toastText=tr(DASH_NAMES[d]); toastUntil=millis()+900; }
    render(); if(f<0) continue;
    char nm[40]; snprintf(nm,40,"gif/%04d.ppm",f); FILE*o=fopen(nm,"wb"); fprintf(o,"P6 320 240 255\n"); for(int i=0;i<76800;i++){uint16_t c=g_screen[i]; unsigned char p[3]={(unsigned char)((c>>11)*255/31),(unsigned char)((c>>5&63)*255/63),(unsigned char)((c&31)*255/31)}; fwrite(p,1,3,o);} fclose(o);
    fprintf(csv,"%d,%.0f,%.1f,%d,%d,%d\n",f,rpm,(float)vals[0x0D],g,(int)shiftNow,dashStyle);
  } fclose(csv); printf("%d frames\n",n); return 0; }
