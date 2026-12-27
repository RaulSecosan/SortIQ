#pragma once
#include <Arduino.h>
#include <esp_camera.h>
#include <esp_http_server.h>
#include <atomic>

// Camera wiring used by the ESP32-S3 N16R8 CAM / ESP32-S3-EYE pin layout.
// GPIO 4/5 are dedicated to SCCB, so they cannot drive the servos.
// Camera initialization values informed by Freenove, Sketch_07.1_CameraWebServer
// (https://github.com/Freenove/Freenove_ESP32_S3_WROOM_Board), with SmartBin's own UI/server.
// Runtime ranges follow the installed esp32-camera API; no tutorial UI/code copied.
namespace CameraView {
constexpr uint16_t PORT=81;
enum class Status : uint8_t { Starting, NotDetected, NoImage, Ready, ServerError };
static std::atomic<Status> status{Status::Starting};
static const char *model="Necunoscut";
static bool testPattern=false;
static std::atomic<bool> streaming{false},stopRequested{false};
constexpr int DEFAULT_XCLK=11;
static framesize_t maxResolution=FRAMESIZE_QVGA;
static int gainLimit=0,manualAwb=0,redGain=1024,greenGain=1024,blueGain=1024;
inline bool isOv5640(sensor_t *s){return s&&s->id.PID==OV5640_PID;}
inline int readReg(sensor_t *s,int reg,int mask,int fallback){
 int v=s->get_reg?s->get_reg(s,reg,mask):-1;return v<0?fallback:v;
}
inline void readAdvanced(sensor_t *s){
 if(!isOv5640(s))return;
 gainLimit=readReg(s,0x3a18,0x3ff,s->status.gainceiling);
 manualAwb=readReg(s,0x3406,1,0);
 redGain=readReg(s,0x3400,0xfff,1024);greenGain=readReg(s,0x3402,0xfff,1024);blueGain=readReg(s,0x3404,0xfff,1024);
}
inline String settingsJson(){
 sensor_t *s=status.load()==Status::Ready?esp_camera_sensor_get():nullptr;
 if(!s)return "null";
 const auto &v=s->status;
 return String("{\"resolution\":")+String(int(v.framesize))+
  ",\"max_resolution\":"+String(int(maxResolution))+",\"quality\":"+String(v.quality)+
  ",\"brightness\":"+String(v.brightness)+",\"contrast\":"+String(v.contrast)+
  ",\"saturation\":"+String(v.saturation)+",\"exposure\":"+String(v.ae_level)+
  ",\"mirror\":"+String(v.hmirror)+",\"flip\":"+String(v.vflip)+
  ",\"awb\":"+String(v.awb)+",\"aec\":"+String(v.aec)+
  ",\"agc\":"+String(v.agc)+",\"xclk\":"+String(s->xclk_freq_hz/1000000)+
  ",\"sharpness\":"+String(v.sharpness)+",\"denoise\":"+String(v.denoise)+
  ",\"gainceiling\":"+String(isOv5640(s)?gainLimit:int(v.gainceiling))+
  ",\"effect\":"+String(v.special_effect)+",\"wb_mode\":"+String(v.wb_mode)+
  ",\"awb_gain\":"+String(v.awb_gain)+",\"night\":"+String(v.aec2)+
  ",\"aec_value\":"+String(v.aec_value)+",\"agc_gain\":"+String(v.agc_gain)+
  ",\"gamma\":"+String(v.raw_gma)+",\"lens\":"+String(v.lenc)+
  ",\"bpc\":"+String(v.bpc)+",\"wpc\":"+String(v.wpc)+",\"dcw\":"+String(v.dcw)+
  ",\"manual_awb\":"+String(manualAwb)+",\"red_gain\":"+String(redGain)+
  ",\"green_gain\":"+String(greenGain)+",\"blue_gain\":"+String(blueGain)+"}";
}
inline bool control(const String &key,int value){
 if(status.load()!=Status::Ready)return false;
 sensor_t *s=esp_camera_sensor_get();if(!s)return false;
 if(key=="resolution"&&!streaming.load()&&value>=FRAMESIZE_96X96&&value<=maxResolution)
  return s->set_framesize(s,static_cast<framesize_t>(value))==0;
 const bool ov=isOv5640(s);
 if(key=="quality"&&value>=4&&value<=63)return s->set_quality(s,value)==0;
 if(key=="xclk"&&value>=10&&value<=20&&!streaming.load()&&s->set_xclk)return s->set_xclk(s,LEDC_TIMER_0,value)==0;
 if(key=="brightness"&&abs(value)<=(ov?3:2))return s->set_brightness(s,value)==0;
 if(key=="contrast"&&abs(value)<=(ov?3:2))return s->set_contrast(s,value)==0;
 if(key=="saturation"&&abs(value)<=(ov?4:2))return s->set_saturation(s,value)==0;
 if(key=="exposure"&&abs(value)<=(ov?5:2))return s->set_ae_level(s,value)==0;
 if(key=="sharpness"&&abs(value)<=(ov?3:2)&&s->set_sharpness)return s->set_sharpness(s,value)==0;
 if(key=="denoise"&&value>=0&&value<=8&&s->set_denoise)return s->set_denoise(s,value)==0;
 if(key=="effect"&&value>=0&&value<=6&&s->set_special_effect)return s->set_special_effect(s,value)==0;
 if(key=="wb_mode"&&value>=0&&value<=4&&s->set_wb_mode){bool ok=s->set_wb_mode(s,value)==0;if(ok)readAdvanced(s);return ok;}
 if(key=="aec_value"&&value>=0&&value<=(ov?1920:1200)&&s->set_aec_value)return s->set_aec_value(s,value)==0;
 if(key=="agc_gain"&&value>=0&&value<=(ov?64:30)&&s->set_agc_gain)return s->set_agc_gain(s,value)==0;
 if(key=="gainceiling"&&value>=0&&value<=(ov?511:6)&&s->set_gainceiling){
  bool ok=ov&&s->set_reg?s->set_reg(s,0x3a18,0x3ff,value)==0:s->set_gainceiling(s,static_cast<gainceiling_t>(value))==0;if(ok)gainLimit=value;return ok;
 }
 // Only narrowly scoped OV5640 color registers; no arbitrary register/PLL writes.
 if(ov&&s->set_reg){
  if(key=="manual_awb"&&(value==0||value==1)){bool ok=s->set_reg(s,0x3406,1,value)==0;if(ok)manualAwb=value;return ok;}
  if(value>=0&&value<=4095){
   int reg=0;int *cached=nullptr;
   if(key=="red_gain"){reg=0x3400;cached=&redGain;}
   if(key=="green_gain"){reg=0x3402;cached=&greenGain;}
   if(key=="blue_gain"){reg=0x3404;cached=&blueGain;}
   if(cached){bool ok=s->set_reg(s,reg,0xfff,value)==0;if(ok)*cached=value;return ok;}
  }
 }
 if(value==0||value==1){
  if(key=="mirror")return s->set_hmirror(s,value)==0;
  if(key=="flip")return s->set_vflip(s,value)==0;
  if(key=="awb")return s->set_whitebal(s,value)==0;
  if(key=="aec")return s->set_exposure_ctrl(s,value)==0;
  if(key=="agc")return s->set_gain_ctrl(s,value)==0;
  if(key=="awb_gain"&&s->set_awb_gain)return s->set_awb_gain(s,value)==0;
  if(key=="night"&&s->set_aec2)return s->set_aec2(s,value)==0;
  if(key=="gamma"&&s->set_raw_gma)return s->set_raw_gma(s,value)==0;
  if(key=="lens"&&s->set_lenc)return s->set_lenc(s,value)==0;
  if(key=="bpc"&&s->set_bpc)return s->set_bpc(s,value)==0;
  if(key=="wpc"&&s->set_wpc)return s->set_wpc(s,value)==0;
  if(key=="dcw"&&s->set_dcw)return s->set_dcw(s,value)==0;
 }
 return false;
}
// Advanced OV5640 functions. Timing/window changes require stopped video.
inline sensor_t *advancedSensor(){auto *s=status.load()==Status::Ready?esp_camera_sensor_get():nullptr;return isOv5640(s)?s:nullptr;}
inline int readAdvancedRegister(int reg,int mask){
 auto *s=advancedSensor();return s&&s->get_reg?s->get_reg(s,reg,mask):-1;
}
inline bool writeAdvancedRegister(int reg,int mask,int value){
 auto *s=advancedSensor();if(!s||!s->set_reg||streaming.load()||!mask||(value&~mask))return false;
 bool ok=s->set_reg(s,reg,mask,value)==0;if(ok)readAdvanced(s);return ok;
}
inline bool setPll(const int *v){
 auto *s=advancedSensor();return s&&s->set_pll&&!streaming.load()&&s->set_pll(s,v[0],v[1],v[2],v[3],v[4],v[5],v[6],v[7])==0;
}
inline bool setWindow(const int *v){
 auto *s=advancedSensor();
 if(!s||!s->set_res_raw||streaming.load()||v[0]>=v[2]||v[1]>=v[3]||v[8]<1||v[9]<1)return false;
 auto lim=resolution[maxResolution];
 if(v[8]>lim.width||v[9]>lim.height||v[6]<v[8]||v[7]<v[9])return false;
 return s->set_res_raw(s,v[0],v[1],v[2],v[3],v[4],v[5],v[6],v[7],v[8],v[9],v[10],v[11])==0;
}
inline bool setTestPattern(bool enable){
 if(status.load()!=Status::Ready)return false;
 sensor_t *sensor=esp_camera_sensor_get();
 if(!sensor||!sensor->set_colorbar||sensor->set_colorbar(sensor,enable?1:0)!=0)return false;
 testPattern=enable;return true;
}
static httpd_handle_t http=nullptr;
inline size_t jpegLength(const camera_fb_t *frame){
 if(!frame||frame->format!=PIXFORMAT_JPEG||frame->len<4||frame->buf[0]!=0xff||frame->buf[1]!=0xd8)return 0;
 // Some OV5640 frames contain padding after the JPEG end marker.
 for(size_t n=frame->len;n>=4;--n)if(frame->buf[n-2]==0xff&&frame->buf[n-1]==0xd9)return n;
 return 0;
}
inline bool validJpeg(const camera_fb_t *frame){return jpegLength(frame)!=0;}

inline const char *statusName(){
 switch(status.load()){
  case Status::Starting:return "starting";
  case Status::NotDetected:return "not_detected";
  case Status::NoImage:return "no_image";
  case Status::Ready:return "ready";
  case Status::ServerError:return "server_error";
 }
 return "unknown";
}
inline esp_err_t stream(httpd_req_t *req){
 if(status.load()!=Status::Ready){
  httpd_resp_set_status(req,"503 Service Unavailable");
  return httpd_resp_send(req,"Camera unavailable",HTTPD_RESP_USE_STRLEN);
 }
 esp_err_t result=httpd_resp_set_type(req,"multipart/x-mixed-replace; boundary=smartbinframe");
 if(result==ESP_OK)result=httpd_resp_set_hdr(req,"Cache-Control","no-store, no-cache");
 unsigned failures=0;
 stopRequested.store(false);streaming.store(true);
 while(result==ESP_OK&&!stopRequested.load()){
  camera_fb_t *frame=esp_camera_fb_get();
  const size_t bytes=jpegLength(frame);
  if(!bytes){
   if(frame)esp_camera_fb_return(frame);
   if(++failures>=3){Serial.println("Camera frame timeout; restart stream or try lower resolution");break;}
   vTaskDelay(pdMS_TO_TICKS(100));continue;
  }
  failures=0;
  char header[100];
  const int len=snprintf(header,sizeof(header),"\r\n--smartbinframe\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n",(unsigned)bytes);
  result=httpd_resp_send_chunk(req,header,len);
  if(result==ESP_OK)result=httpd_resp_send_chunk(req,(const char*)frame->buf,bytes);
  esp_camera_fb_return(frame);
  if(result==ESP_OK)vTaskDelay(pdMS_TO_TICKS(30));
 }
 streaming.store(false);
 if(result==ESP_OK)httpd_resp_send_chunk(req,nullptr,0);
 return result;
}
inline esp_err_t capture(httpd_req_t *req){
 if(status.load()!=Status::Ready){httpd_resp_set_status(req,"503 Service Unavailable");return httpd_resp_send(req,"Camera unavailable",HTTPD_RESP_USE_STRLEN);}
 camera_fb_t *frame=esp_camera_fb_get();
 const size_t bytes=jpegLength(frame);
 if(!bytes){if(frame)esp_camera_fb_return(frame);return httpd_resp_send_err(req,HTTPD_500_INTERNAL_SERVER_ERROR,"No JPEG");}
 httpd_resp_set_type(req,"image/jpeg");httpd_resp_set_hdr(req,"Cache-Control","no-store");
 char query[32]={};if(httpd_req_get_url_query_str(req,query,sizeof(query))==ESP_OK&&strstr(query,"download=1"))httpd_resp_set_hdr(req,"Content-Disposition","attachment; filename=smartbin.jpg");
 esp_err_t result=httpd_resp_send(req,(const char*)frame->buf,bytes);
 esp_camera_fb_return(frame);return result;
}
inline void begin(){
 camera_config_t cfg={};
 cfg.pin_pwdn=-1;cfg.pin_reset=-1;
 cfg.pin_xclk=15;cfg.pin_sccb_sda=4;cfg.pin_sccb_scl=5;
 cfg.pin_d0=11;cfg.pin_d1=9;cfg.pin_d2=8;cfg.pin_d3=10;
 cfg.pin_d4=12;cfg.pin_d5=18;cfg.pin_d6=17;cfg.pin_d7=16;
 cfg.pin_vsync=6;cfg.pin_href=7;cfg.pin_pclk=13;
 cfg.xclk_freq_hz=DEFAULT_XCLK*1000000;cfg.ledc_timer=LEDC_TIMER_0;cfg.ledc_channel=LEDC_CHANNEL_0;
 cfg.pixel_format=PIXFORMAT_JPEG;
 // Allocate for the largest supported OV5640 frame, start streaming in QVGA.
 const bool hasPsram=psramFound();
 cfg.frame_size=hasPsram?FRAMESIZE_QSXGA:FRAMESIZE_QVGA;
 cfg.jpeg_quality=10;cfg.fb_count=1;
 cfg.fb_location=hasPsram?CAMERA_FB_IN_PSRAM:CAMERA_FB_IN_DRAM;
 cfg.grab_mode=CAMERA_GRAB_WHEN_EMPTY;
 esp_err_t err=esp_camera_init(&cfg);
 if(err!=ESP_OK&&hasPsram){
  Serial.println("High-resolution camera allocation failed; retry VGA");
  cfg.frame_size=FRAMESIZE_VGA;
  err=esp_camera_init(&cfg);
 }
 if(err!=ESP_OK&&hasPsram){
  Serial.println("VGA camera allocation failed; retry QVGA");
  cfg.frame_size=FRAMESIZE_QVGA;cfg.fb_location=CAMERA_FB_IN_DRAM;
  err=esp_camera_init(&cfg);
 }
 if(err!=ESP_OK){
  status.store(Status::NotDetected);
  Serial.printf("Camera unavailable: %s\n",esp_err_to_name(err));
  return;
 }
 sensor_t *sensor=esp_camera_sensor_get();
 if(sensor){
  maxResolution=cfg.frame_size;
  const auto *sensorInfo=esp_camera_sensor_get_info(&sensor->id);
  if(sensorInfo&&sensorInfo->max_size<maxResolution)maxResolution=sensorInfo->max_size;
  switch(sensor->id.PID){
   case OV5640_PID:model="OV5640";break;
   case OV2640_PID:model="OV2640";break;
   case OV3660_PID:model="OV3660";break;
  }
  sensor->set_framesize(sensor,maxResolution>=FRAMESIZE_HVGA?FRAMESIZE_HVGA:FRAMESIZE_QVGA);
  sensor->set_hmirror(sensor,1);
  sensor->set_vflip(sensor,sensor->id.PID==OV2640_PID?1:0);
  sensor->set_brightness(sensor,1);
  sensor->set_saturation(sensor,0);
  sensor->set_ae_level(sensor,0);
  sensor->set_contrast(sensor,0);
  sensor->set_sharpness(sensor,0);
  sensor->set_denoise(sensor,0);
  sensor->set_whitebal(sensor,1);
  sensor->set_exposure_ctrl(sensor,1);
  sensor->set_gain_ctrl(sensor,1);
  if(sensor->set_awb_gain)sensor->set_awb_gain(sensor,1);
  if(sensor->set_aec2)sensor->set_aec2(sensor,0);
  if(sensor->set_raw_gma)sensor->set_raw_gma(sensor,0);
  if(sensor->set_lenc)sensor->set_lenc(sensor,1);
  if(sensor->set_bpc)sensor->set_bpc(sensor,1);
  if(sensor->set_wpc)sensor->set_wpc(sensor,1);
  if(isOv5640(sensor)&&sensor->set_reg){
   sensor->set_reg(sensor,0x3406,1,0); // automatic AWB, no manual RGB override
   sensor->set_reg(sensor,0x3a18,0x3ff,255);
   Serial.printf("OV5640 reduced IO drive: %d\n",sensor->set_reg(sensor,0x302c,0xc0,0));
  }
  readAdvanced(sensor);
  delay(300);
 }
 camera_fb_t *frame=nullptr;
 for(int attempt=0;attempt<3;attempt++){
  frame=esp_camera_fb_get();if(validJpeg(frame))break;
  if(frame){esp_camera_fb_return(frame);frame=nullptr;}
 }
 if(!validJpeg(frame)){
  if(frame)esp_camera_fb_return(frame);
  Serial.println("Camera detected but startup JPEG unavailable; capture may be retried");
 }else esp_camera_fb_return(frame);
 httpd_config_t config=HTTPD_DEFAULT_CONFIG();
 config.server_port=PORT;config.ctrl_port=32769;config.stack_size=8192;
 config.send_wait_timeout=3;
 httpd_uri_t uri={};
 uri.uri="/stream";uri.method=HTTP_GET;uri.handler=stream;
 err=httpd_start(&http,&config);
 if(err==ESP_OK){err=httpd_register_uri_handler(http,&uri);}
 if(err==ESP_OK){httpd_uri_t still={};still.uri="/capture";still.method=HTTP_GET;still.handler=capture;err=httpd_register_uri_handler(http,&still);}
 if(err!=ESP_OK){
  if(http){httpd_stop(http);http=nullptr;}
  esp_camera_deinit();status.store(Status::ServerError);
  Serial.printf("Camera stream server error: %s\n",esp_err_to_name(err));
  return;
 }
 status.store(Status::Ready);Serial.printf("Camera ready: %s\n",model);
}
}
