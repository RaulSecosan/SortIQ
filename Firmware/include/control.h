#pragma once
#include <stdint.h>
namespace SmartBin {
constexpr int MIN_ANGLE=-90, MAX_ANGLE=90;
constexpr int CENTER_US=1500, HALF_RANGE_US=900;
constexpr int PWM_BITS=14;
constexpr uint32_t PWM_MAX=(1UL<<PWM_BITS)-1;
struct Pose { int16_t direction, tilt; };
struct Calibration { uint32_t magic; uint8_t valid; uint8_t reserved[3]; Pose poses[2]; };
constexpr uint32_t LEGACY_MAGIC=0x53424931;
constexpr uint32_t MAGIC=0x53424932;
// Preserve the previous PWM positions if a calibration was saved before widening the range.
inline int16_t migrateAngle(int16_t oldAngle){
 int delta=oldAngle*500/75;
 return (delta>=0?delta+5:delta-5)/10;
}
inline bool migrateCalibration(Calibration &c){
 if(c.magic!=LEGACY_MAGIC||c.valid>3)return false;
 for(auto &pose:c.poses){
  if(pose.direction < -75 || pose.direction > 75 || pose.tilt < -75 || pose.tilt > 75)return false;
 }
 for(auto &pose:c.poses){pose.direction=migrateAngle(pose.direction);pose.tilt=migrateAngle(pose.tilt);}
 c.magic=MAGIC;return true;
}
inline bool validAngle(int value){return value>=MIN_ANGLE && value<=MAX_ANGLE;}
inline bool validPose(Pose p){return validAngle(p.direction)&&validAngle(p.tilt);}
inline unsigned pulseUs(int angle){return CENTER_US + angle*HALF_RANGE_US/MAX_ANGLE;}
inline uint32_t duty(int angle){return (pulseUs(angle)*PWM_MAX+10000UL)/20000UL;}
inline bool validCalibration(const Calibration &c){return c.magic==MAGIC && c.valid<=3 && validPose(c.poses[0]) && validPose(c.poses[1]);}
}
