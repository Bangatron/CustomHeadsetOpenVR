// Sweep of the spike-rejection strength over LEGITIMATE motion (hand 2.9 m/s, 3 m/s reversals, fast head), with accurate / zero / half / late device velocity,
// noisy 90 Hz stair-stepped sensors. Prints the number of samples that were held out as suspects: 0 = no false rejection.
// g++ -std=c++17 -O2 Tests/FalseRejectionSweep.cpp CustomHeadsetOpenVR/src/Tracking/PoseStabilizer.cpp -o sweep && ./sweep
#include "../CustomHeadsetOpenVR/src/Tracking/PoseStabilizer.h"
#include <cstdio>
#include <cmath>
#include <random>
#include <functional>
using namespace PoseStab;
struct T{Vec3 p; Vec3 v; Quat q; Vec3 w;};
typedef std::function<T(double)> Fn;
const double PI=3.14159265358979;
// scenarios of LEGITIMATE motion
static T hand(double t){ double w=2*PI*1.5,A=0.30; T r; r.p={A*sin(w*t),1.2,0}; r.v={A*w*cos(w*t),0,0}; double wr=2*PI*1.2,a=60*PI/180; r.q=FromAxisAngle({0,1,0},a*sin(wr*t)); r.w={0,a*wr*cos(wr*t),0}; return r;}
static T tri(double t){ double v=3,h=0.1,ph=fmod(t,2*h); bool f=ph<h; T r; r.p={f?v*ph:v*(2*h-ph),1.2,0}; r.v={f?v:-v,0,0}; r.q={0,0,0,1}; r.w={}; return r;}
static T head(double t){ double w=2*PI*0.9,A=0.12; T r; r.p={A*sin(w*t),1.7,0.05*sin(1.3*w*t)}; r.v={A*w*cos(w*t),0,0.05*1.3*w*cos(1.3*w*t)}; double wr=2*PI*1.0,a=80*PI/180; r.q=FromAxisAngle({0,1,0},a*sin(wr*t)); r.w={0,a*wr*cos(wr*t),0}; return r;}   // ~0.7 m/s, 500 deg/s head
static T snap(double t){ // abrupt head/hand stop-start: 40 m/s^2 steps in velocity
  double ph=fmod(t,0.4); double v= ph<0.2?2.0:-2.0; T r; r.p={ (ph<0.2? 2.0*ph : 0.4-2.0*(ph-0.2)),1.2,0}; r.v={v,0,0}; r.q={0,0,0,1}; r.w={}; return r;}
int vmode=0;
int falsePos(Fn fn,int dev,double strength,double persist,double pn,double vn,bool stair,unsigned seed){
  PoseStabilizer st; StabilizerParams sp; sp.enable=true; DeviceParams d; d.enable=true; d.validateVelocity=(getenv("NOVAL")==nullptr); d.pos.outlierStrength=d.rot.outlierStrength=strength; d.outlierPersistSec=persist; d.pos.filter=d.rot.filter=(dev!=0); if(dev==0) d.blendAfterLoss=false; sp.device[dev]=d; st.SetParams(sp);
  std::mt19937 rng(seed); std::normal_distribution<double> g(0,1); Sample held; double next=0; int flags=0;
  for(int i=0;i<2500;i++){ double t=100+i*0.002; T tr=fn(t-100); Sample s; s.time=t; s.position={tr.p.x+g(rng)*pn,tr.p.y+g(rng)*pn,tr.p.z+g(rng)*pn}; s.rotation=Normalize(Multiply(FromAxisAngle({g(rng),g(rng),g(rng)},0.0026*fabs(g(rng))),tr.q)); { T tv = vmode==3? fn(t-100-0.03): tr; double k = vmode==1?0.0: vmode==2?0.5:1.0; s.velocity={k*tv.v.x+g(rng)*vn,k*tv.v.y+g(rng)*vn,k*tv.v.z+g(rng)*vn}; } s.angularVelocity={tr.w.x+g(rng)*0.02,tr.w.y+g(rng)*0.02,tr.w.z+g(rng)*0.02};
    if(stair){ if(t>=next){held=s; next+=1/90.0;} Sample h=held; h.time=t; s=h; }
    Output o; st.Update(dev,s,o); if(i>200) { if(o.events & (EvPositionSpikeHeld|EvRotationSpikeHeld)) flags++; } }
  Stats k=st.GetStats(dev); return flags + 0*k.positionRelocations; }
int main(){
  struct S{const char*n;Fn f;int dev;} sc[]={{"controller: hand 2.9 m/s",hand,2},{"controller: 3 m/s reversals",tri,2},{"headset: fast head",head,0}};
  const char* vm[]={"accurate","ZERO velocity","HALF velocity","30ms-late velocity"};
  std::printf("false 'held' samples when the reported VELOCITY IS DEGRADED (noisy+stair-stepped sensor)\n%-44s |","scenario / velocity"); for(double s:{0.5,0.6,0.7,0.8,0.9,1.0}) std::printf(" %.1f(%4.1fcm)",s,0.30*pow(0.1,s)*100); std::printf("\n");
  for(auto&c:sc) for(vmode=0;vmode<4;vmode++){ std::printf("%-26s %-17s |",c.n,vm[vmode]); for(double s:{0.5,0.6,0.7,0.8,0.9,1.0}) std::printf(" %9d  ",falsePos(c.f,c.dev,s,0.05,0.003,0.10,true,5)); std::printf("\n"); }
}
