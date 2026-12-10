// Reproduces the before/after leakage table of Docs/ControllerDesyncInvestigation.md.
// NEW: g++ -std=c++17 -O2 -DNEWCODE Tests/InvestigationBeforeAfter.cpp CustomHeadsetOpenVR/src/Tracking/PoseStabilizer.cpp
// OLD: extract PoseStabilizer.h/.cpp of commit 7b7ccae as OldPoseStabilizer.h/.cpp next to this file and build without -DNEWCODE.
// Same scenarios against OLD (7b7ccae, user's settings) and NEW (defaults) stabilizer. Compiled twice with -DNEWCODE or not.
#ifdef NEWCODE
#include "../CustomHeadsetOpenVR/src/Tracking/PoseStabilizer.h"
#else
#include "OldPoseStabilizer.h"
#endif
#include <cstdio>
#include <cmath>
#include <random>
#include <algorithm>
using namespace PoseStab;
static DeviceParams Hmd(){ DeviceParams d; d.enable=true; d.blendAfterLoss=false; d.maxPredictionSec=0;
#ifdef NEWCODE
  d.pos.filter=d.rot.filter=false; d.pos.outlierStrength=0.8; d.rot.outlierStrength=0.7; d.outlierPersistSec=0.1; d.maxAcceleration=20; d.maxAngularAcceleration=30;
#else
  d.pos.minCutoffHz=4; d.pos.beta=100; d.rot.minCutoffHz=30; d.rot.beta=8; d.pos.outlierStrength=d.rot.outlierStrength=0.4; d.outlierPersistSec=0.04;
#endif
  return d; }
static DeviceParams Ctl(){ DeviceParams d; d.enable=true; d.maxPredictionSec=0; d.reacquireBlendSec=0.1; d.outlierPersistSec=0.05;
#ifdef NEWCODE
  d.pos.minCutoffHz=1.5; d.pos.beta=50; d.rot.minCutoffHz=2; d.rot.beta=5; d.pos.outlierStrength=0.8; d.rot.outlierStrength=0.7;
#else
  d.pos.minCutoffHz=2.5; d.pos.beta=60; d.rot.minCutoffHz=3; d.rot.beta=6; d.pos.outlierStrength=d.rot.outlierStrength=0.5;
#endif
  return d; }
static double leak(const DeviceParams& d,int dev,double mag,double durMs,double speed){
  PoseStabilizer st; StabilizerParams sp; sp.enable=true; sp.device[dev]=d; st.SetParams(sp);
  std::mt19937 rng(1); std::normal_distribution<double> g(0,1); double worst=0;
  for(int i=0;i<1500;i++){ double t=100+i*0.002,u=t-100; Sample s; s.time=t; s.position={speed*u+g(rng)*0.0005,1.2,0}; s.velocity={speed,0,0};
    if(u>=1.0&&u<1.0+durMs/1000.0) s.position.x+=mag; Output o; st.Update(dev,s,o); if(u>=1.0&&u<1.6) worst=std::max(worst,std::fabs(o.position.x-speed*u)); }
  return worst*100; }
int main(){
#ifdef NEWCODE
  std::printf("NEW defaults\n");
#else
  std::printf("OLD (7b7ccae) at the settings reported in the request\n");
#endif
  std::printf("jump size / duration |  headset still | headset 1 m/s | controller still | controller 1 m/s     (cm of the jump that reaches SteamVR)\n");
  for(double mag:{0.03,0.06,0.10,0.15}) for(double dur:{2.0,12.0,30.0}) std::printf("%4.0f cm / %2.0f ms        | %9.2f      | %9.2f     | %9.2f        | %9.2f\n",mag*100,dur,leak(Hmd(),0,mag,dur,0),leak(Hmd(),0,mag,dur,1),leak(Ctl(),2,mag,dur,0),leak(Ctl(),2,mag,dur,1));
}
