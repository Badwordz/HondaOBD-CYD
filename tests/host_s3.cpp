// The ESP32-S3 (Hosyond) build: finds a Wi-Fi ELM327 by itself, protocol fallback, shift beep, settings, every changed screen.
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
struct Stop{}; static unsigned long until;
static void obd(unsigned ms){ until=g_ms+ms; g_onDelay=[]{ if(g_ms>until) throw Stop(); }; try{ obdTask(nullptr);}catch(Stop&){} g_onDelay=nullptr; }
static int fails=0;
#define CHECK(x) do{ if(!(x)){ printf("FOUT r%d: %s\n",__LINE__,#x); fails++; } else printf("ok   %s\n",#x);}while(0)
static void shot(const char*n){ g_ms+=2000; render(); char f[80]; snprintf(f,80,"shots/s3_%s.ppm",n); FILE*o=fopen(f,"wb"); fprintf(o,"P6 320 240 255\n"); for(int i=0;i<76800;i++){uint16_t c=g_screen[i]; unsigned char p[3]={(unsigned char)((c>>11)*255/31),(unsigned char)((c>>5&63)*255/63),(unsigned char)((c&31)*255/31)}; fwrite(p,1,3,o);} fclose(o);}
static int beeps(){ if(beepReq){ beepReq=false; g_beeps++; } return g_beeps; }
static void tap(int x,int y){ evTap=true;evX=x;evY=y;handleEvents(); }
static int pg(PageType t){ for(size_t i=0;i<pages.size();i++) if(pages[i].type==t) return i; return -1; }
int main(){
  if(getenv("NL")) prefs.putFloat("lang",1); prefs.putFloat("gsw",0); setup(); calStep=0;
  CHECK(cfgMode==0); beepTaskH=(void*)1;   // the host has no codec CHECK(g_beeps==0);
  g_wifi={{"Wilhelmina",true},{"Ziggo123",false}}; obd(20000); CHECK(!linkUp()); pageIdx=pg(P_CONN); shot("conn_off");
  g_wifi={{"Ziggo123",false},{"OBD_dicht",false},{"WiFi-OBDII",true}}; g_wifiMute=true; obd(30000); CHECK(!elmReady);
  g_wifiMute=false; obd(90000); CHECK(elmReady); CHECK(activeLink==3); CHECK(!strcmp(linkName,"WiFi-OBDII")); CHECK(prefs.getUChar("proto",0)==3); CHECK(prefs.getUChar("lnk",0)==3); shot("conn_on");
  // schakelpiep: 1 keer per keer over de grens
  auto go=[&](float r){ eRpm=r; obd(1500); beeps(); };
  setShift[0]=setShift[1]=setShift[2]=setShift[3]=setShift[4]=setShiftDef=5500; pageIdx=0;
  go(3000); int b0=g_beeps; go(5600); CHECK(g_beeps==b0+1); go(5450); go(5600); go(5900); CHECK(g_beeps==b0+1); go(4000); go(5600); CHECK(g_beeps==b0+2);
  setBeep=0; go(4000); go(5600); CHECK(g_beeps==b0+2); setBeep=1; go(3000);
  { uint32_t t0=g_ms; g_beepRun=true; beepArmT=0; beepReq=true; g_pcm.clear(); try{ beepTask(nullptr);}catch(BeepStop&){} (void)t0; int q=0; while(q<(int)g_pcm.size()&&!g_pcm[q]) q++; CHECK(q/2>=24*AMP_WARM_MS); } int mx=0; for(auto v:g_pcm) mx=std::max(mx,abs((int)v)); printf("piep %zu frames, piek %d\n",g_pcm.size()/2,mx); CHECK(mx>15000&&mx<32767); CHECK(g_pin[PIN_AMP_EN]==HIGH); CHECK(g_pcm.back()==0);
  int ps=pg(P_SET); pageIdx=ps; setGroup=-1; navT=0; shot("set_menu"); for(int g=0;g<SET_NGROUPS;g++){ setGroup=g; navT=0; char n[20]; snprintf(n,20,"set%d",g); shot(n);} 
  setGroup=9; int b1=beeps(); tap(290,80); CHECK(setBeepVol==10); CHECK(beeps()==b1+1);
  pageIdx=pg(P_INFO); shot("info"); evLong=true; evX=evY=100; handleEvents(); CHECK(calStep==0);
  // layers: same picture with and without the cached static layer (also with the flashing shift rim)
  for(int d=2;d<=7;d++) for(int sh=0;sh<2;sh++){ pageIdx=0; dashStyle=d; go(sh?6200:3200); navT=0; toastUntil=0; 
    auto snap=[&](std::vector<uint16_t>&o){ g_ms=(g_ms/220+20)*220+5; lastFullPush=0; render(); g_ms+=220; lastFullPush=0; render(); g_ms+=220; lastFullPush=0; render(); o.assign(g_screen,g_screen+76800); };
    for(int i=0;i<300;i++){g_ms+=16;valTime[0x0C]=valTime[0x0D]=valTime[0x05]=valTime[0x11]=g_ms;render();}
    std::vector<uint16_t> A,B; snap(A); auto* p0=layBuf[0]; auto* p1=layBuf[1]; layBuf[0]=layBuf[1]=nullptr; snap(B); layBuf[0]=p0; layBuf[1]=p1;
    int diff=0; for(int i=0;i<76800;i++) if(A[i]!=B[i]) diff++; printf("dash %d shift %d: %d pixels differ\n",d,sh,diff); CHECK(diff<400); char n[20]; snprintf(n,20,"dash%d_%d",d,sh); shot(n); }
  pageIdx=pg(P_INFO); go(3000);
  // verbinding weg en terug, contact uit houdt het protocol vast
  g_wifiDrop=true; obd(8000); CHECK(!elmReady); eIgn=false; g_wifiDrop=false; obd(60000); CHECK(!elmReady); CHECK(prefs.getUChar("proto",0)==3); eIgn=true; obd(60000); CHECK(elmReady);
  pageIdx=pg(P_CONN); tap(50,180); CHECK(!restartReq&&!scanReq); pageIdx=pg(P_CONN); tap(160,215); CHECK(restartReq); restartReq=false; linkBegin(); CHECK(cfgMode==1); tap(50,215); CHECK(scanReq); scanReq=false;
  bool sl=false; try{goSleep(false);}catch(SleepEx&){sl=true;} CHECK(sl); CHECK(g_pin[PIN_AMP_EN]==HIGH&&g_pin[PIN_TFT_BL]==LOW&&g_pin[PIN_T_RST]==HIGH);
  printf("%d fouten\n",fails); return fails; }
