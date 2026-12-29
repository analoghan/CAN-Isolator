#include <cstdio>
#include <cstring>
#include <cstdint>
#include <cstdarg>
#include <cctype>
#include <string>
#include <map>
#include <stdexcept>
#define RTC_NOINIT_ATTR
using std::string;
static const char *FW_VERSION="2.16.0"; static bool cfgPartOk=true; static const char*CFG_PART="isocfg";
static std::map<string,string> flash; static int writes=0; static bool flashFail=false;
struct Preferences{ bool ro; bool begin(const char*,bool r,const char* =nullptr){ro=r; return !flashFail&&(!r||!flash.empty());}
 bool isKey(const char*k){return flash.count(k);} size_t getBytesLength(const char*k){return flash[k].size();}
 size_t getBytes(const char*k,void*d,size_t n){memcpy(d,flash[k].data(),n);return n;}
 size_t putBytes(const char*k,const void*d,size_t n){writes++;flash[k]=string((const char*)d,n);return n;}
 bool clear(){flash.clear();return true;} void end(){} };
enum esp_reset_reason_t{R0,ESP_RST_POWERON,ESP_RST_EXT,ESP_RST_SW,ESP_RST_PANIC,ESP_RST_INT_WDT,ESP_RST_TASK_WDT,ESP_RST_WDT,ESP_RST_DS,ESP_RST_BROWNOUT};
static esp_reset_reason_t rr=ESP_RST_POWERON; static esp_reset_reason_t esp_reset_reason(){return rr;}
static const char*resetReasonName(esp_reset_reason_t r){return r==1?"power-on":r==3?"software restart":r==9?"brownout (supply dipped)":r==4?"crash (panic)":"other";}
struct Restart{}; [[noreturn]] static void esp_restart(){throw Restart();}
static uint32_t ms=0; static uint32_t millis(){return ms;}
static bool canOk[2]={true,true}; static uint8_t busState[2]={0,0};
static string o; static void lbStart(){o="";} static void lbSend(){} static void canBreath(){}
static void lbf(const char*f,...){char b[400];va_list a;va_start(a,f);vsnprintf(b,sizeof b,f,a);va_end(a);o+=b;}
static void replyOk(const char*){o="ok";} static void replyErr(const char*,const char*m){o=string("err ")+m;}
static char*skipSpaces(char*p){while(*p==' ')p++;return p;}
#include "RestartLog.h"
static int bad=0; static void ck(bool c,const char*n){printf("%s %s\n",c?"PASS":"FAIL",n);bad+=!c;}
static void boot(esp_reset_reason_t r,bool power){ if(power)memset(&rlRtc,0xA5,sizeof rlRtc); memset(rlLog,0,sizeof rlLog); rlCount=0; rr=r; ms=0; rlInit(); }
static string show(){char e[2]="";cmdRestarts(e);return o;}
static bool has(const char*s){return show().find(s)!=string::npos;}
int main(){
 boot(ESP_RST_POWERON,true); ck(rlCount==1&&has("[\"power-on\",0,0,0,0,0,\"\"]"),"first start: no notes");
 int w=writes; for(ms=0;ms<3725000;ms+=250) rlService(ms); ck(writes==w,"no flash writes while running");
 busState[1]=2; ms=3726000; rlService(ms); ms+=600;
 boot(ESP_RST_BROWNOUT,false); ck(has("\"e\":[[\"brownout (supply dipped)\",1,0,3726,0,2,\"2.16.0\"],[\"power-on\""),"brownout: ran 3726 s, bus B passive");
 busState[1]=0; canOk[0]=false; ms=5000; try{rlRestart(RLW_UPDATE);}catch(Restart){} canOk[0]=true;
 boot(ESP_RST_SW,false); ck(has("[\"software restart\",1,2,5,9,0,"),"update noted, bus A not running");
 ms=1500; boot(ESP_RST_PANIC,false); ck(has("[\"crash (panic)\",1,0,0,9,9,"),"crash in the first second");
 rlRtc.n.up^=4; boot(ESP_RST_BROWNOUT,false); ck(has("[\"brownout (supply dipped)\",0,"),"damaged notes ignored");
 for(int i=0;i<20;i++) boot(ESP_RST_POWERON,true); ck(rlCount==12,"keeps 12"); printf("reply %zu bytes, flash %zu bytes\n",show().size(),flash["log"].size());
 flash["log"].resize(17); boot(ESP_RST_POWERON,true); ck(rlCount==1,"damaged log dropped");
 char c[]="clear"; cmdRestarts(c); ck(o=="ok"&&show().find("\"e\":[]")!=string::npos,"clear"); boot(ESP_RST_SW,false); ck(rlCount==1,"starts again after clear");
 char x[]="foo"; cmdRestarts(x); ck(o.rfind("err",0)==0,"bad argument");
 flashFail=true; boot(ESP_RST_POWERON,true); ck(rlCount==1,"flash trouble: still starts, shows this start"); cmdRestarts(c); ck(o.rfind("err",0)==0,"clear reports it");
 puts(bad?"FAILED":"ALL PASS"); }
