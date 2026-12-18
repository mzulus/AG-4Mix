#pragma once
#include <math.h>
#include <stdint.h>
namespace BtLimiterScalar {
inline bool valid(int id, double value) {
  if (!isfinite(value)) return false;
  switch(id) {
    case 4: return value >= -24 && value <= 24;
    case 5: return value >= 1 && value <= 500;
    case 6: return value >= 1 && value <= 2000;
    case 7: return value >= 1 && value <= 2000;
    default: return false;
  }
}
inline uint32_t encode(int id, double value) {
  double x = id==4 ? pow(10.0,value/20.0) :
             id==5 ? expm1(2000.0/(48000.0*value)) :
             id==6 ? value*48.0 : 20000.0/(value*log(10.0)*96.0*48000.0);
  return (uint32_t)floor((id==6 ? x : x*16777216.0)+0.5);
}
inline double decode(int id, uint32_t word) {
  double x=word/16777216.0;
  if (!word) return NAN;
  return id==4 ? 20.0*log10(x) :
         id==5 ? 2000.0/(48000.0*log1p(x)) :
         id==6 ? word/48.0 : 20000.0/(x*log(10.0)*96.0*48000.0);
}
inline uint32_t word(const uint8_t* b) {
 return ((uint32_t)b[0]<<24)|((uint32_t)b[1]<<16)|((uint32_t)b[2]<<8)|b[3];
}
inline void bytes(uint32_t w,uint8_t* b) {
 b[0]=w>>24;b[1]=w>>16;b[2]=w>>8;b[3]=w;
}
}
