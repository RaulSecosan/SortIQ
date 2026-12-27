#include "control.h"
#include <cassert>
int main(){using namespace SmartBin;
 assert(validAngle(-90)&&validAngle(90)&&!validAngle(-91)&&!validAngle(91));
 assert(pulseUs(-90)==600&&pulseUs(0)==1500&&pulseUs(90)==2400);
 for(int x=-89;x<=90;x++)assert(duty(x)>duty(x-1));
 assert(validCalibration({MAGIC,3,{0,0,0},{{-90,90},{0,0}}}));
 assert(!validCalibration({MAGIC,4,{0,0,0},{{0,0},{0,0}}}));
 assert(!validCalibration({MAGIC,1,{0,0,0},{{91,0},{0,0}}}));
 Calibration old{LEGACY_MAGIC,3,{0,0,0},{{-75,75},{0,0}}};
 assert(migrateCalibration(old)&&validCalibration(old));
 assert(old.poses[0].direction==-50&&old.poses[0].tilt==50);
}
