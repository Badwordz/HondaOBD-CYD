#include "sketch.cpp"
#include <set>
unsigned long g_ms=1000; int g_pin[64],g_ledc[64],g_tone,g_ldr=100; bool g_restart=false; std::function<void()> g_onDelay; std::string g_log; SerialStub Serial; EspClass ESP; SDClass SD;
std::map<std::string,std::vector<uint8_t>> g_prefs; std::map<std::string,std::string> g_fs; bool g_sd=true; uint16_t g_screen[320*240];
bool g_btUp=false; std::string g_btName="OBDII", g_btNeedPin="0000"; esp_bt_pin_code_t _pin_code; uint8_t _pin_code_len=0;
static float eRpm=3150, eSpd=72; static bool eInit=true;
std::string elmAnswer(std::string c){ char b[80];
  if(c=="ATI") return "ELM327 v1.5"; if(c=="ATDPN") return "A3"; if(c=="ATDP") return "AUTO, ISO 9141-2"; if(c=="ATRV") return eRpm>400?"14.1V":"12.5V"; if(c[0]=='A') return "OK";
  if(c=="0100") return "BUS INIT: OK\r4100BE3EA813"; if(c=="0120") return "NO DATA"; if(c=="0101") return "41018207E500"; if(c=="03") return eInit?"BUS INIT: OK\r4301710420ZZ00\r":"NO DATA"; if(c=="04") return "44";
  if(c=="020200") return "4202000171";
  std::string p=c.substr(2,2); std::string h=c.substr(0,2)=="02"?"42"+p+"00":"41"+p;
  int r=eRpm*4; if(p=="0C"){snprintf(b,80,"%s%04X",h.c_str(),r);return b;} if(p=="0D"){snprintf(b,80,"%s%02X",h.c_str(),(int)eSpd);return b;}
  std::map<std::string,std::string> m={{"05","80"},{"0F","41"},{"11","58"},{"04","66"},{"0B","3C"},{"0E","A0"},{"06","84"},{"07","88"},{"14","8C80"},{"13","03"},{"15","6080"},{"1C","01"}};
  return m.count(p)?h+m[p]:"NO DATA"; }
struct Stop{};
static unsigned long until;
static void obd(unsigned ms){ until=g_ms+ms; g_onDelay=[]{ if(g_ms>until) throw Stop(); }; try{ obdTask(nullptr);}catch(Stop&){} g_onDelay=nullptr; }
static int fails=0;
#define CHECK(x) do{ if(!(x)){ printf("FAIL line %d: %s\n",__LINE__,#x); fails++; } else printf("ok   %s\n",#x);}while(0)
static void shot(const char*n){ g_ms+=2000; render(); char f[80]; snprintf(f,80,"shots/%s.ppm",n); FILE*o=fopen(f,"wb"); fprintf(o,"P6 320 240 255\n"); for(int i=0;i<76800;i++){uint16_t c=g_screen[i]; unsigned char p[3]={(unsigned char)((c>>11)*255/31),(unsigned char)((c>>5&63)*255/63),(unsigned char)((c&31)*255/31)}; fwrite(p,1,3,o);} fclose(o);}
static void tap(int x,int y){ evTap=true;evX=x;evY=y;handleEvents(); }
static void lng(int x,int y){ evLong=true;evX=x;evY=y;handleEvents(); }
static int pg(PageType t){ for(size_t i=0;i<pages.size();i++) if(pages[i].type==t) return i; return -1; }
int main(){
  if(getenv("NL")){ float v=1; prefs.putFloat("lang",v);} setup(); calStep=0;
  obd(40000); CHECK(!elmReady);                              // naam OBDII, verkeerde PIN 1234
  pageIdx=pg(P_CONN); shot("conn_off");
  for(int i=0;i<4 && String(forcedPin.length()?forcedPin:cfgPin)!="0000";i++){ tap(50,180); CHECK(restartReq); restartReq=false; linkBegin(); }
  CHECK(forcedPin=="0000"); g_log.clear(); obd(30000); printf("%s\n",g_log.substr(0,1500).c_str()); CHECK(elmReady); CHECK(forcedPin==""); CHECK(slotHas[1]); CHECK(slotPin[1]=="0000"); CHECK(!slotHas[0]); CHECK(logOn);
  obd(60000);
  for(int i=0;i<N_DASH;i++){ pageIdx=0; dashStyle=i; toastUntil=0; obd(6000); for(int k=0;k<60;k++){g_ms+=16;render();} char n[20]; snprintf(n,20,"dash%d",i); navT=0; shot(n);}
  dashStyle=1;
  std::set<int> done;
  for(size_t i=0;i<pages.size();i++){ pageIdx=i; rr=0; if(pages[i].type==P_DTC)dtcNeedRead=true; if(pages[i].type==P_FREEZE)frzNeedRead=true; if(pages[i].type==P_REPLAY) replayRequest(0); obd(8000); char n[30]; snprintf(n,30,"page%02d_%d",(int)i,pages[i].type); if(pages[i].type) shot(n); }
  CHECK(dtcCount==2); printf("dtc %s %s\n",dtcs[0].c_str(),dtcs[1].c_str());
  // instellingen: onderbalk overal = groep, kop = pagina
  int ps=pg(P_SET); pageIdx=ps; setGroup=0;
tap(300,222); CHECK(pageIdx==ps&&setGroup==1); tap(160,222); CHECK(setGroup==2); tap(20,222); CHECK(pageIdx==ps&&setGroup==-1);
  // menu: every group can be opened with one tap, and arriving at the page always shows the menu
  { std::set<int> seen; navT=0; shot("set_menu"); for(int y=45;y<240;y+=34) for(int x : {80,240}){ setGroup=-1; navT=0; pageIdx=ps; int g=menuGroup(x,y); tap(x,y); if(g>=0){ CHECK(pageIdx==ps&&setGroup==g); seen.insert(g);} } CHECK((int)seen.size()==SET_NGROUPS); }
  setGroup=3; pageIdx=0; g_ms+=2000; tap(30,100); CHECK(pageIdx==ps&&setGroup==-1);
  for(int g : {0,3,4,7}){ int idx[6]; setGroup=g; int c=groupItems(idx); CHECK(c>=4); }   // shift points, gears, engine size, tyres
  pageIdx=ps; setGroup=0;
  tap(300,10); CHECK(pageIdx!=ps); render(); pageIdx=ps; tap(20,10); CHECK(pageIdx==ps-1);
  // from the dashboard back to Settings and on: the floating arrows overlap the first row (language!)
  { float w=setLang; for(int y : {8,25,33,38,42}) for(int side=0;side<2;side++){ pageIdx=0; navT=0; dashStyle=1; tap(30,100); CHECK(pageIdx==ps); setGroup=SET_NGROUPS-1; g_ms+=300; tap(side?290:30,y); CHECK(pageIdx==(side?0:ps-1)); CHECK(setLang==w&&!restartReq); } 
    pageIdx=ps; navT=0; setGroup=0; tap(60,120); CHECK(pageIdx==ps-1); pageIdx=ps; navT=0; setGroup=SET_NGROUPS-1; tap(290,150); CHECK(pageIdx!=ps); }   // zwevende pijlen, lege plek
  pageIdx=ps; for(int g=0;g<SET_NGROUPS;g++){ setGroup=g; navT=0; char n[20]; snprintf(n,20,"set%d",g); shot(n);} setGroup=0;
  navShow(1); g_ms+=100; render(); { char n[]="set_nav"; FILE*o=fopen("shots/set_nav.ppm","wb"); fprintf(o,"P6 320 240 255\n"); for(int i=0;i<76800;i++){uint16_t c=g_screen[i]; unsigned char p[3]={(unsigned char)((c>>11)*255/31),(unsigned char)((c>>5&63)*255/63),(unsigned char)((c&31)*255/31)}; fwrite(p,1,3,o);} fclose(o);(void)n;}
  float o=setShift[0]; tap(290,50); CHECK(setShift[0]==o+100); lng(160,222); CHECK(setShift[0]==o+100); g_ms+=1000; lng(160,222); CHECK(setShift[0]==o);
  // slapen: kilometers bewaren
  totKmUnsaved=0.3f; float t0=totKm; logStop=false; g_onDelay=[]{ if(logStop){logClose();logStop=false;} }; bool slept=false; try{ goSleep(false);}catch(SleepEx&){slept=true;} g_onDelay=nullptr;
  CHECK(slept); CHECK(fabsf(prefs.getFloat("totkm",0)-t0-0.3f)<0.01f); CHECK(!logOn);
  clearBonds(); CHECK(!slotHas[0]&&!slotHas[1]);
  { int k=0; for(int i=0;i<SET_N;i++) if(SETTINGS[i].v==&setLang) k=i; restartReq=false; float w=setLang; settingSet(k,0); CHECK(setLang!=w&&restartReq); settingSet(k,1); CHECK(setLang==w); setLang=1; settingsDefaults(); CHECK(setLang==1); setLang=w; }
  calStep=1; shot("cal"); calStep=0; dtcConfirm=true; pageIdx=pg(P_DTC); shot("dtc_confirm"); { eRpm=0; eSpd=0; dtcConfirm=false; obd(3000); pageIdx=pg(P_BATT); shot("batt_off"); pageIdx=0; dashStyle=1; shot("dash_idle"); toastText="Long press again = defaults"; toastUntil=millis()+9000; pageIdx=pg(P_SET); shot("toast"); toastUntil=0; } renderFrame(drawSplash,false);
  saverOn=true; renderFrame(drawSaver,false);
  printf("%d failures\n",fails); return fails; }
