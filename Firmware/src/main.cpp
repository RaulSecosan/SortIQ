#include <Arduino.h>
#include <esp_arduino_version.h>
#include <driver/mcpwm.h>
#include <hal/gpio_ll.h>
#include <soc/gpio_struct.h>
#include <driver/gpio.h>
#include <WiFi.h>
#include <ESPmDNS.h>
#if __has_include("wifi_secrets.h")
#include "wifi_secrets.h"
#else
constexpr char WIFI_SSID[]="";
constexpr char WIFI_PASSWORD[]="";
constexpr char AP_PASSWORD[]="";
#endif
#include <WebServer.h>
#include <Preferences.h>
#include "control.h"
#include "web_ui.h"
#include "camera_view.h"
using namespace SmartBin;
constexpr uint8_t DIR_PIN=14, TILT_PIN=3;
constexpr char HOST_NAME[]="smartbin";
bool staConnected=false;
bool mdnsActive=false;
uint32_t lastReconnect=0;
constexpr char AP_NAME[]="SmartBin-Calibrare";

WebServer server(80);
Preferences prefs;
Calibration cal{MAGIC,0,{0,0,0},{{0,0},{0,0}}};
Pose current{0,0}, target{0,0};
bool storageReady=false;
enum class Phase { Idle, CenterTilt, Rotate, Tip, Hold, ReturnTilt };
Phase phase=Phase::Idle;
Pose cyclePose{0,0};
uint32_t lastStep=0, phaseTime=0;
constexpr uint32_t SETTLE_MS=350, HOLD_MS=1000;
bool pwmReady=false;
esp_err_t pwmError=ESP_OK;
void pwm(){
 if(!pwmReady)return;
 esp_err_t a=mcpwm_set_duty_in_us(MCPWM_UNIT_0,MCPWM_TIMER_0,MCPWM_OPR_A,pulseUs(current.direction));
 esp_err_t b=mcpwm_set_duty_in_us(MCPWM_UNIT_0,MCPWM_TIMER_0,MCPWM_OPR_B,pulseUs(current.tilt));
 pwmError=a!=ESP_OK?a:b;
}
void setupPwm(){
 pwmError=mcpwm_gpio_init(MCPWM_UNIT_0,MCPWM0A,DIR_PIN);
 if(pwmError==ESP_OK)pwmError=mcpwm_gpio_init(MCPWM_UNIT_0,MCPWM0B,TILT_PIN);
 mcpwm_config_t cfg={};
 cfg.frequency=50;cfg.cmpr_a=7.5;cfg.cmpr_b=7.5;
 cfg.counter_mode=MCPWM_UP_COUNTER;cfg.duty_mode=MCPWM_DUTY_MODE_0;
 if(pwmError==ESP_OK)pwmError=mcpwm_init(MCPWM_UNIT_0,MCPWM_TIMER_0,&cfg);
 if(pwmError!=ESP_OK){Serial.printf("MCPWM config error: %s\n",esp_err_to_name(pwmError));return;}
 // Enable pad input buffers without changing the GPIO output matrix routing.
 gpio_ll_input_enable(&GPIO,static_cast<gpio_num_t>(DIR_PIN));
 gpio_ll_input_enable(&GPIO,static_cast<gpio_num_t>(TILT_PIN));
 pwmReady=true;pwm();
 Serial.printf("MCPWM GPIO %d/%d enabled, timer %lu Hz\n",DIR_PIN,TILT_PIN,(unsigned long)mcpwm_get_frequency(MCPWM_UNIT_0,MCPWM_TIMER_0));
}
uint32_t readPulse(uint8_t pin){
 const gpio_num_t gpio=static_cast<gpio_num_t>(pin);
 const uint32_t start=micros();
 while(gpio_get_level(gpio)){if(micros()-start>=50000)return 0;}
 while(!gpio_get_level(gpio)){if(micros()-start>=50000)return 0;}
 const uint32_t rise=micros();
 while(gpio_get_level(gpio)){if(micros()-start>=50000)return 0;}
 return micros()-rise;
}
void respond(int code,const String &body){server.sendHeader("Cache-Control","no-store"); server.send(code,"application/json; charset=utf-8",body);}
String poseJson(Pose p){return "{\"direction\":"+String(p.direction)+",\"tilt\":"+String(p.tilt)+"}";}
const char *phaseName(){switch(phase){case Phase::Idle:return "idle";case Phase::CenterTilt:return "center";case Phase::Rotate:return "rotate";case Phase::Tip:return "tip";case Phase::Hold:return "hold";case Phase::ReturnTilt:return "return";}return "idle";}
void state(){String s="{\"current\":"+poseJson(current)+",\"target\":"+poseJson(target)+",\"phase\":\""+phaseName()+"\",\"storage\":"+(storageReady?"true":"false")+",\"presets\":[";
 for(int i=0;i<2;i++){if(i)s+=",";s+=(cal.valid&(1<<i))?poseJson(cal.poses[i]):String("null");}s+="],\"camera\":{\"status\":\""+String(CameraView::statusName())+"\",\"model\":\""+String(CameraView::model)+"\",\"test_pattern\":"+(CameraView::testPattern?"true":"false")+",\"settings\":"+CameraView::settingsJson()+"}}";respond(200,s);}
void diagnostics(){
 const uint32_t f=mcpwm_get_frequency(MCPWM_UNIT_0,MCPWM_TIMER_0);
 // The input buffer remains enabled on both PWM output pads. Measure one complete high pulse.
 const unsigned long dirMeasured=readPulse(DIR_PIN);
 const unsigned long tiltMeasured=readPulse(TILT_PIN);
 String body=String("{\"driver\":\"MCPWM\",\"ready\":")+(pwmReady?"true":"false")+",\"error\":\""+esp_err_to_name(pwmError)+"\",\"frequency\":"+String(f)+",\"direction\":{\"gpio\":14,\"expected_us\":"+String(pulseUs(current.direction))+",\"measured_us\":"+String(dirMeasured)+"},\"tilt\":{\"gpio\":3,\"expected_us\":"+String(pulseUs(current.tilt))+",\"measured_us\":"+String(tiltMeasured)+"}}";
 respond(200,body);
}
void error(int code,const char *msg){respond(code,String("{\"error\":\"")+msg+"\"}");}
bool idle(){if(phase!=Phase::Idle){error(409,"Sortarea este in curs. Foloseste Mijloc pentru anulare.");return false;}return true;}
bool readInt(const char *key,int low,int high,int &out){if(!server.hasArg(key))return false; String val=server.arg(key);if(!val.length()||val.length()>4)return false;char *end=nullptr;long n=strtol(val.c_str(),&end,10);if(*end||n<low||n>high)return false;out=(int)n;return true;}
bool readPose(Pose &p){int a,b;if(!readInt("direction",MIN_ANGLE,MAX_ANGLE,a)||!readInt("tilt",MIN_ANGLE,MAX_ANGLE,b))return false;p={(int16_t)a,(int16_t)b};return true;}
void cameraControl(){int value;if(!readInt("value",-5,4095,value)||!server.hasArg("setting")){error(400,"Setare invalida.");return;}if(!CameraView::control(server.arg("setting"),value)){error(400,"Setare indisponibila.");return;}state();}
// Advanced camera commands are explicit POST requests. Decimal and hex accepted.
bool readCameraInt(const char *key,int low,int high,int &out){
 if(!server.hasArg(key))return false;
 String val=server.arg(key);if(!val.length()||val.length()>10)return false;
 char *end=nullptr;long n=strtol(val.c_str(),&end,0);
 if(*end||n<low||n>high)return false;out=(int)n;return true;
}
void cameraRegisters(){
 int reg,mask,value;
 if(!readCameraInt("reg",0,65535,reg)||!readCameraInt("mask",1,0xffffff,mask)){error(400,"Registru sau masca invalida.");return;}
 if(server.hasArg("value")){
  if(!readCameraInt("value",0,0xffffff,value)||!CameraView::writeAdvancedRegister(reg,mask,value)){error(400,"Scriere respinsa. Opreste imaginea si verifica valorile.");return;}
 }
 int actual=CameraView::readAdvancedRegister(reg,mask);
 if(actual<0){error(503,"Citire registru esuata.");return;}
 respond(200,"{\"value\":"+String(actual)+"}");
}
void cameraTiming(bool pll){
 const char *namesP[]={"bypass","mul","sys","root","pre","seld5","pclken","pclk"};
 const int loP[]={0,4,0,0,1,0,0,1},hiP[]={1,252,15,1,8,3,1,31};
 const char *namesW[]={"sx","sy","ex","ey","offx","offy","tx","ty","ox","oy","scale","binning"};
 const int loW[]={0,0,1,1,0,0,1,1,1,1,0,0},hiW[]={2623,1951,2623,1951,2623,1951,4095,4095,2592,1944,1,1};
 int vals[12]={};
 for(int i=0;i<(pll?8:12);++i){
  if(!readCameraInt(pll?namesP[i]:namesW[i],pll?loP[i]:loW[i],pll?hiP[i]:hiW[i],vals[i])){error(400,"Parametri invalidi.");return;}
 }
 if(!(pll?CameraView::setPll(vals):CameraView::setWindow(vals))){error(400,"Setare respinsa. Opreste imaginea si verifica valorile.");return;}
 respond(200,"{\"ok\":true}");
}
void cameraRegGroup(){
 if(!CameraView::advancedSensor()){error(503,"OV5640 indisponibil.");return;}
 String out="{",group=server.arg("group");
 auto add=[&](int reg,int mask){if(out.length()>1)out+=",";out+="\""+String(reg)+"\":"+String(CameraView::readAdvancedRegister(reg,mask));};
 if(group=="gamma"){for(int r=0x5480;r<=0x5490;r++)add(r,255);}
 else if(group=="sde"){for(int r=0x5580;r<=0x558a;r++)add(r,r==0x558a?0x1ff:255);}
 else if(group=="cmx"){for(int r=0x5380;r<=0x538b;r++)add(r,255);}
 else if(group=="awb"){for(int r=0x3400;r<=0x3404;r+=2)add(r,0xfff);add(0x3406,255);}
 else if(group=="aec"){add(0x3503,255);add(0x3500,0xffff0);add(0x350a,0x3ff);add(0x350c,0xffff);}
 else{error(400,"Grup invalid.");return;}out+="}";respond(200,out);
}
void cameraTest(){int enabled;if(!readInt("enabled",0,1,enabled)){error(400,"Valoare invalida.");return;}if(!CameraView::setTestPattern(enabled)){error(503,"Camera indisponibila.");return;}state();}
void setManual(){if(!idle())return;Pose p;if(!readPose(p)){error(400,"Unghi invalid. Interval -90..90.");return;}target=p;state();}
void center(){phase=Phase::Idle;target={0,0};state();}
void savePreset(){if(!idle())return;int i;if(!readInt("slot",0,1,i)){error(400,"Compartiment invalid.");return;}if(current.direction!=target.direction||current.tilt!=target.tilt){error(409,"Asteapta terminarea miscarii.");return;}if(!storageReady){error(503,"Memoria NVS nu este disponibila.");return;}Calibration next=cal;next.poses[i]=target;next.valid|=(1<<i);if(prefs.putBytes("positions",&next,sizeof(next))!=sizeof(next)){error(500,"Salvarea a esuat.");return;}cal=next;state();}
void testPreset(){if(!idle())return;int i;if(!readInt("slot",0,1,i)||!(cal.valid&(1<<i))){error(400,"Calibreaza si salveaza compartimentul intai.");return;}cyclePose=cal.poses[i];target={current.direction,0};phase=Phase::CenterTilt;phaseTime=millis();state();}
int16_t stepToward(int16_t from,int16_t to){constexpr int STEP=5;return from<to?min(int(from)+STEP,int(to)):from>to?max(int(from)-STEP,int(to)):from;}
void updateMotion(){uint32_t now=millis();if(now-lastStep>=15){lastStep=now;Pose before=current;current.direction=stepToward(current.direction,target.direction);current.tilt=stepToward(current.tilt,target.tilt);if(before.direction!=current.direction||before.tilt!=current.tilt){pwm();phaseTime=now;}}if(phase==Phase::Idle||current.direction!=target.direction||current.tilt!=target.tilt)return;uint32_t elapsed=now-phaseTime;
 switch(phase){case Phase::CenterTilt:if(elapsed>=SETTLE_MS){target={cyclePose.direction,0};phase=Phase::Rotate;phaseTime=now;}break;case Phase::Rotate:if(elapsed>=SETTLE_MS){target=cyclePose;phase=Phase::Tip;phaseTime=now;}break;case Phase::Tip:if(elapsed>=SETTLE_MS){phase=Phase::Hold;phaseTime=now;}break;case Phase::Hold:if(elapsed>=HOLD_MS){target={cyclePose.direction,0};phase=Phase::ReturnTilt;phaseTime=now;}break;case Phase::ReturnTilt:if(elapsed>=SETTLE_MS)phase=Phase::Idle;break;default:break;}}
void updateNetwork(){
 bool connected=WiFi.status()==WL_CONNECTED;
 if(connected&&!staConnected){
   Serial.printf("Wi-Fi LAN connected | http://%s\n",WiFi.localIP().toString().c_str());
   mdnsActive=MDNS.begin(HOST_NAME);
   if(mdnsActive){MDNS.addService("http","tcp",80);Serial.println("mDNS: http://smartbin.local");}
 }
 if(!connected&&staConnected){if(mdnsActive){MDNS.end();mdnsActive=false;}Serial.println("Wi-Fi LAN disconnected. Backup AP active.");}
 staConnected=connected;
 if(!connected&&WIFI_SSID[0]&&millis()-lastReconnect>=20000){lastReconnect=millis();WiFi.reconnect();}
}
void setup(){Serial.begin(115200);setCpuFrequencyMhz(160); storageReady=prefs.begin("smartbin",false);if(storageReady && prefs.getBytesLength("positions")==sizeof(cal)){Calibration loaded;if(prefs.getBytes("positions",&loaded,sizeof(loaded))==sizeof(loaded)){bool migrated=migrateCalibration(loaded);if(validCalibration(loaded)){cal=loaded;if(migrated)prefs.putBytes("positions",&cal,sizeof(cal));}}}

 setupPwm();
 WiFi.setHostname(HOST_NAME);
 WiFi.mode(WIFI_AP_STA);
 WiFi.setAutoReconnect(true);
 if(strlen(AP_PASSWORD)>=8){if(!WiFi.softAP(AP_NAME,AP_PASSWORD))Serial.println("Wi-Fi backup AP failed");}else{WiFi.mode(WIFI_STA);Serial.println("Backup AP disabled: configure AP_PASSWORD locally");}
 if(WIFI_SSID[0]){WiFi.begin(WIFI_SSID,WIFI_PASSWORD);lastReconnect=millis();Serial.println("Connecting to configured Wi-Fi (2.4 GHz)...");}
 server.on("/",HTTP_GET,[]{server.sendHeader("Cache-Control","no-store");server.send_P(200,"text/html; charset=utf-8",WEB_UI);});server.on("/api/state",HTTP_GET,state);server.on("/api/camera/test",HTTP_POST,cameraTest);server.on("/api/camera/control",HTTP_POST,cameraControl);server.on("/api/camera/register",HTTP_POST,cameraRegisters);server.on("/api/camera/registers",HTTP_GET,cameraRegGroup);server.on("/api/camera/pll",HTTP_POST,[]{cameraTiming(true);});server.on("/api/camera/window",HTTP_POST,[]{cameraTiming(false);});server.on("/api/camera/stop",HTTP_POST,[]{CameraView::stopRequested.store(true);respond(200,"{\"ok\":true}");});server.on("/api/diagnostic",HTTP_GET,diagnostics);server.on("/api/manual",HTTP_POST,setManual);server.on("/api/center",HTTP_POST,center);server.on("/api/save",HTTP_POST,savePreset);server.on("/api/test",HTTP_POST,testPreset);server.onNotFound([]{error(404,"Ruta inexistenta.");});server.begin();CameraView::begin();Serial.printf("\nSmartBin | %s | http://%s\n",AP_NAME,WiFi.softAPIP().toString().c_str());}
void loop(){server.handleClient();updateMotion();updateNetwork();delay(2);}
