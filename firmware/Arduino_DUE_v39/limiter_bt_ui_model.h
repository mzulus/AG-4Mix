#pragma once
#include <math.h>
// Ranges for DSP controls; current values come from ESP32.
namespace LimiterBtUi {
static const float defaults[8]={-3,48.5f,1,1,1,1,80,180};
static const float minimum[8]={-90,1,1,1,-24,1,1,1};
static const float maximum[8]={0,100,100,100,24,500,2000,2000};
static const float step[8]={0.5f,0.5f,0.1f,1,0.5f,1,1,1};
inline float clamp(float v,float lo,float hi){return v<lo?lo:(v>hi?hi:v);}
inline float change(int i,float v,int sign){return clamp(v+sign*step[i],minimum[i],maximum[i]);}
inline float faderAt(int y){return clamp(12.0f-(y-132)*52.0f/360.0f,-40,12);}
inline float faderLinear(float db){return db<=-39.99f?0.0f:powf(10.0f,db/20.0f);}
}
