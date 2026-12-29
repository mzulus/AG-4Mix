#pragma once
#include <math.h>
#include <stdint.h>
namespace BtLimiterCurve {
struct Params {double threshold,ratio,expander,knee;};
inline bool valid(const Params& p){return isfinite(p.threshold)&&p.threshold>=-90&&p.threshold<=0&&isfinite(p.ratio)&&p.ratio>=1&&p.ratio<=100&&isfinite(p.expander)&&p.expander>=1&&p.expander<=100&&isfinite(p.knee)&&p.knee>=1&&p.knee<=100&&floor(p.knee)==p.knee;}
struct Curve {
 double x0,xb,xe,y0,yb,ye,cl,cu,pr,xl,xu,sn,co,a0,a2,a4;
 explicit Curve(const Params& p){
  // SigmaStudio's graph stores breakpoint coordinates as PointF (float32).
  x0=(float)(p.threshold+(-135.0-p.threshold)/p.expander);y0=-135;
  xb=(float)p.threshold;yb=xb;xe=21;ye=(float)(p.threshold+(21-p.threshold)/p.ratio);
  double low=atan2(yb-y0,xb-x0),up=atan2(ye-yb,xe-xb);
  cl=cos(low);cu=cos(up);pr=cos((up-low)/2);
  xl=(xb-x0)*p.knee/100;xu=(xe-xb)*p.knee/100;
  double dl=xl/cl,du=xu/cu,d;
  if(fabs(dl)<fabs(du)){d=dl*pr;xu*=dl/du;}
  else{d=du*pr;xl*=du/dl;}
  double angle=(low+up)/2,td=tan((up-low)/2);sn=sin(angle);co=cos(angle);
  a4=-td/(8*d*d*d);a2=-6*a4*d*d;a0=d*td-a2*d*d-a4*d*d*d*d;
 }
 double y(double x)const{
  if(x<=xb-xl)return (yb-y0)/(xb-x0)*(x-xb)+yb;
  if(x>=xb+xu)return (ye-yb)/(xe-xb)*(x-xb)+yb;
  double dx=x-xb,u=dx*pr/(dx>=0?cu:cl),u2=u*u,der=2*a2*u+4*a4*u*u2;
  return (a0+a2*u2+a4*u2*u2-der*u+(der*co+sn)*dx)/(co-der*sn)+yb;
 }
};
inline bool generate(const Params& p,double packedGain,uint32_t out[53]){
 if(!valid(p)||!isfinite(packedGain)||packedGain<-24||packedGain>24)return false;
 Curve c(p);
 for(int i=0;i<53;i++){
  double x=c.x0+(c.xe-c.x0)*i/52.0;
  // PackData in SigmaStudio: 10 ^ ((Y - (X - InputGain))/20).
  double w=pow(10.0,(c.y(x)-x+packedGain)/20.0)*16777216.0;
  if(!isfinite(w)||w<0||w>2147483647.0)return false;
  out[i]=(uint32_t)floor(w+0.5);
 }
 return true;
}
}
