#pragma once
// Internal implementation; included only by esp32_due_link.cpp.
// Separate MIC state for the 53-point curve, four scalar parameters and presets.
// Existing ON/OFF mux and compensation gain logic remain in the main sketch.
static const uint16_t mcScalarAddr[4]={
 MOD_COMPRESSOR2_2_ALG0_STDRMSCOMPRESSOREXPGAINALGS3002ATTENUATION_ADDR,
 MOD_COMPRESSOR2_2_ALG0_STDRMSCOMPRESSOREXPGAINALGS3002TC_ADDR,
 MOD_COMPRESSOR2_2_ALG0_STDRMSCOMPRESSOREXPGAINALGS3002HOLD_ADDR,
 MOD_COMPRESSOR2_2_ALG0_STDRMSCOMPRESSOREXPGAINALGS3002DECAY_ADDR
};
static_assert(MOD_COMPRESSOR2_2_ALG0_STDRMSCOMPRESSOREXPGAINALGS3002HOLD_ADDR ==
 MOD_COMPRESSOR2_2_ALG0_STDRMSCOMPRESSOREXPGAINALGS3002TC_ADDR+1,"Attack/Hold must be contiguous");
static double mcScalarKnown[4]={0,10,40,120};
static uint32_t mcScalarKnownWord[4]={0,0,0,0};
static int mcPresetActive=0;
static void mcPresetState();
static bool mcScalarFault=false;
static uint8_t mcScalarDefaults[4][4];
static bool mcScalarDefaultsValid=false;
static const uint16_t mcCurveAddr=MOD_COMPRESSOR2_2_ALG0_STDRMSCOMPRESSOREXPGAINALGS3002POINTS0_ADDR;
static_assert(MOD_COMPRESSOR2_2_ALG0_STDRMSCOMPRESSOREXPGAINALGS3002POINTS52_ADDR==mcCurveAddr+52,"MIC curve must be contiguous");
static uint8_t mcCurveDefaults[212],mcCurveCurrent[212];
// Effective curve in this exact Mixer export, recovered from its 53 points.
// SigmaStudio's displayed slider ratio (3.03) is not the effective BP slope.
static const BtLimiterCurve::Params mcCurveInitial={-18.35000038146974,2.9485383994178584,1,2};
static BtLimiterCurve::Params mcCurveParams=mcCurveInitial;
static double mcCurvePackedGain=0;
static bool mcCurveReady=false;
static bool mcCurveRead(uint8_t* b){for(int i=0;i<53;i++)if(!i2cRead4(mcCurveAddr+i,b+4*i))return false;return true;}
void esp32DueLinkCaptureMicLimiterDefaults(){
 mcScalarDefaultsValid=false;mcCurveReady=false;mcPresetActive=0;
 for(int i=0;i<4;i++){
  mcScalarKnownWord[i]=0;
  if(!i2cRead4(mcScalarAddr[i],mcScalarDefaults[i])){Serial.println("[MIC LIMITER DEFAULTS] READ ERROR");return;}
 }
 if(!mcCurveRead(mcCurveDefaults)){Serial.println("[MIC LIMITER DEFAULTS] CURVE READ ERROR");return;}
 memcpy(mcCurveCurrent,mcCurveDefaults,212);mcCurveParams=mcCurveInitial;mcCurvePackedGain=0;
 uint32_t expected[53];bool matched=BtLimiterCurve::generate(mcCurveInitial,0,expected);
 for(int i=0;i<53&&matched;i++){
  uint32_t actual=BtLimiterScalar::word(mcCurveDefaults+4*i);
  matched=llabs((long long)actual-expected[i])<=1;
 }
 mcCurveReady=matched;mcScalarDefaultsValid=true;mcScalarFault=false;
 if (!matched || mixerMonitorEnabled()) Serial.printf("[MIC LIMITER DEFAULTS] Captured 57 words; curve metadata=%s\n",matched?"OK":"UNMATCHED");
}

static bool mcScalarRead(uint8_t b[4][4],double v[4]) {
 for(int n=0;n<4;n++) {
  if(!i2cRead4(mcScalarAddr[n],b[n])){Serial.printf("[MIC LIMITER READ] I2C ERROR id=%d addr=0x%04X\n",n+4,mcScalarAddr[n]);return false;}
  uint32_t w=BtLimiterScalar::word(b[n]);
  v[n]=w==mcScalarKnownWord[n]?mcScalarKnown[n]:BtLimiterScalar::decode(n+4,w);
  if (mixerMonitorEnabled()) Serial.printf("[MIC LIMITER READ] id=%d addr=0x%04X word=0x%08lX value=%.6f\n",n+4,mcScalarAddr[n],(unsigned long)w,v[n]);
  // Decoded, quantized DSP values may lie just outside the nominal range.
  if(!isfinite(v[n]) || v[n]< (n==0?-24.01:0.99) || v[n]>(n==0?24.01:(n==1?500.5:2100)))return false;
 }
 return true;
}
static void mcScalarState() {
 uint8_t b[4][4];double v[4];
 if(!mcScalarRead(b,v)){sendFrame('S',"MCSCERR,READ");return;}
 char msg[100];snprintf(msg,sizeof(msg),"MCSCSTATE,%.4f,%.4f,%.4f,%.4f",v[0],v[1],v[2],v[3]);
 sendFrame('S',msg);
}
static void mcScalarSet(int id,double value) {
 if(mcScalarFault){sendFrame('S',"MCSCERR,RESET_REQUIRED");return;}
 uint8_t old[4][4];double v[4];
 if(!BtLimiterScalar::valid(id,value)){sendFrame('S',"MCSCERR,RANGE");return;}
 if(!mcScalarRead(old,v)){sendFrame('S',"MCSCERR,READ");return;}
 uint8_t next[4][4];memcpy(next,old,sizeof(next));
 int n=id-4;v[n]=value;
 if(id==5 && v[2]<value)v[2]=value;
 if(id==6 && value<v[1])v[2]=v[1];
 bool changed[4]={false,false,false,false};changed[n]=true;
 if(id==5 && BtLimiterScalar::decode(6,BtLimiterScalar::word(old[2]))<value)changed[2]=true;
 for(int i=0;i<4;i++)if(changed[i])BtLimiterScalar::bytes(BtLimiterScalar::encode(i+4,v[i]),next[i]);
 // Attack/Hold in a single contiguous I2C transfer; no intermediate Hold<Attack.
 bool ok;
 if(id==5 || id==6){uint8_t pair[8];memcpy(pair,next[1],4);memcpy(pair+4,next[2],4);ok=sigma_write_block(mcScalarAddr[1],pair,8);}
 else ok=sigma_write_block(mcScalarAddr[n],next[n],4);
 for(int i=0;i<4 && ok;i++)if(changed[i]){uint8_t check[4];ok=i2cRead4(mcScalarAddr[i],check)&&memcmp(check,next[i],4)==0;}
 if(!ok){
  bool restored=true;
  if(id==5 || id==6){uint8_t pair[8];memcpy(pair,old[1],4);memcpy(pair+4,old[2],4);restored=sigma_write_block(mcScalarAddr[1],pair,8);}
  else restored=sigma_write_block(mcScalarAddr[n],old[n],4);
  for(int i=0;i<4;i++)if(changed[i]){uint8_t check[4];bool match=i2cRead4(mcScalarAddr[i],check)&&memcmp(check,old[i],4)==0;restored=match&&restored;}
  mcScalarFault=!restored;if(mcScalarFault)mcPresetActive=0;
  sendFrame('S',restored?"MCSCERR,WRITE_ROLLED_BACK":"MCSCERR,RESET_REQUIRED");return;
 }
 for(int i=0;i<4;i++)if(changed[i]){mcScalarKnown[i]=v[i];mcScalarKnownWord[i]=BtLimiterScalar::word(next[i]);}
 if (mixerMonitorEnabled()) Serial.printf("[MIC LIMITER] DSP OK id=%d value=%.4f Hold=%.4f\n",id,value,v[2]);
 mcPresetActive=0;mcScalarState();mcPresetState();
}



static bool mcCurveApply(const uint8_t target[212],const uint8_t* scalars=nullptr){
 uint8_t oldCurve[212],oldScalars[16],fader[4];
 const uint16_t faderAddr=MOD_MULTIPLE1_4_ALG0_TARGET_ADDR;
 if(!mcCurveRead(oldCurve)||!i2cRead4(faderAddr,fader)){sendFrame('S',"MCSCERR,READ");return false;}
 for(int i=0;i<4;i++)if(!i2cRead4(mcScalarAddr[1]+i,oldScalars+4*i)){sendFrame('S',"MCSCERR,READ");return false;}
 uint8_t zero[4]={0,0,0,0},check[212];
 // Avoid processing a partially written 53-point table. Only MIC is muted;
 // exact MIC fader bytes are restored, without changing Mixer state or NVS.
 bool ok=sigma_write_block(faderAddr,zero,4);
 if(ok){uint8_t q[4];ok=i2cRead4(faderAddr,q)&&memcmp(q,zero,4)==0;}
 if(ok){delay(10);ok=sigma_write_block(mcCurveAddr,target,212);}
 if(ok)ok=mcCurveRead(check)&&memcmp(check,target,212)==0;
 if(ok&&scalars)ok=sigma_write_block(mcScalarAddr[1],scalars,16);
 for(int i=0;i<4&&ok&&scalars;i++){uint8_t q[4];ok=i2cRead4(mcScalarAddr[1]+i,q)&&memcmp(q,scalars+4*i,4)==0;}
 if(ok)ok=sigma_write_block(faderAddr,fader,4);
 if(ok){uint8_t q[4];ok=i2cRead4(faderAddr,q)&&memcmp(q,fader,4)==0;}
 if(!ok){
  // Keep/restore MIC mute while rolling back both data ranges.
  bool restored=sigma_write_block(faderAddr,zero,4);
  bool q=sigma_write_block(mcCurveAddr,oldCurve,212);restored=q&&restored;
  q=mcCurveRead(check)&&memcmp(check,oldCurve,212)==0;restored=q&&restored;
  if(scalars){q=sigma_write_block(mcScalarAddr[1],oldScalars,16);restored=q&&restored;}
  for(int i=0;i<4&&scalars;i++){uint8_t bytes[4];q=i2cRead4(mcScalarAddr[1]+i,bytes)&&memcmp(bytes,oldScalars+4*i,4)==0;restored=q&&restored;}
  // Restore output only after a verified rollback.
  if(restored){q=sigma_write_block(faderAddr,fader,4);restored=q&&restored;uint8_t bytes[4];q=i2cRead4(faderAddr,bytes)&&memcmp(bytes,fader,4)==0;restored=q&&restored;}
  if(!restored)sigma_write_block(faderAddr,zero,4);
  mcScalarFault=!restored;if(mcScalarFault)mcPresetActive=0;
  sendFrame('S',restored?"MCSCERR,WRITE_ROLLED_BACK":"MCSCERR,RESET_REQUIRED");return false;
 }
 memcpy(mcCurveCurrent,target,212);return true;
}
static void mcCurveState(){
 if(!mcCurveReady){sendFrame('S',"MCCRERR,UNMATCHED_EXPORT");return;}
 uint8_t actual[212];
 if(!mcCurveRead(actual)||memcmp(actual,mcCurveCurrent,212)!=0){sendFrame('S',"MCCRERR,CURVE_CHANGED");return;}
 char msg[112];snprintf(msg,sizeof(msg),"MCCRSTATE,%.6f,%.6f,%.6f,%.0f,%.4f",mcCurveParams.threshold,mcCurveParams.ratio,mcCurveParams.expander,mcCurveParams.knee,mcCurvePackedGain);
 sendFrame('S',msg);
}
static void mcCurveSet(int id,double value){
 if(mcScalarFault){sendFrame('S',"MCSCERR,RESET_REQUIRED");return;}
 if(!mcCurveReady){sendFrame('S',"MCCRERR,UNMATCHED_EXPORT");return;}
 uint8_t actual[212];
 if(!mcCurveRead(actual)||memcmp(actual,mcCurveCurrent,212)!=0){sendFrame('S',"MCCRERR,CURVE_CHANGED");return;}
 BtLimiterCurve::Params next=mcCurveParams;
 if(id==0)next.threshold=value;else if(id==1)next.ratio=value;else if(id==2)next.expander=value;else if(id==3)next.knee=value;else{sendFrame('S',"MCCRERR,RANGE");return;}
 uint8_t b[4][4];double v[4];uint32_t words[53];uint8_t target[212];
 if(!mcScalarRead(b,v)){sendFrame('S',"MCSCERR,READ");return;}
 if(!BtLimiterCurve::generate(next,v[0],words)){sendFrame('S',"MCCRERR,RANGE");return;}
 for(int i=0;i<53;i++)BtLimiterScalar::bytes(words[i],target+4*i);
 if(!mcCurveApply(target))return;
 mcCurveParams=next;mcCurvePackedGain=v[0];
 if (mixerMonitorEnabled()) Serial.printf("[MIC LIMITER CURVE] DSP OK id=%d value=%.4f; 53 points verified\n",id,value);
 mcPresetActive=0;mcCurveState();mcPresetState();
}
static void mcScalarReset(){
 if(!mcScalarDefaultsValid){sendFrame('S',"MCSCERR,NO_DEFAULTS");return;}
 if(mcScalarFault){sendFrame('S',"MCSCERR,RESET_REQUIRED");return;}
 uint8_t target[16];for(int i=0;i<4;i++)memcpy(target+4*i,mcScalarDefaults[(i+1)%4],4);
 if(!mcCurveApply(mcCurveDefaults,target))return;
 for(int i=0;i<4;i++){
  mcScalarKnownWord[i]=BtLimiterScalar::word(mcScalarDefaults[i]);
  mcScalarKnown[i]=BtLimiterScalar::decode(i+4,mcScalarKnownWord[i]);
 }
 mcCurveParams=mcCurveInitial;mcCurvePackedGain=0;
 char msg[100];snprintf(msg,sizeof(msg),"MCSCRESETOK,%.4f,%.4f,%.4f,%.4f",mcScalarKnown[0],mcScalarKnown[1],mcScalarKnown[2],mcScalarKnown[3]);
 mcPresetActive=0;sendFrame('S',msg);mcCurveState();mcPresetState();
 if (mixerMonitorEnabled()) Serial.println("[MIC LIMITER RESET] DSP verified - 57 loaded words restored");
}
static_assert(MOD_COMPRESSOR2_2_ALG0_STDRMSCOMPRESSOREXPGAINALGS3002DECAY_ADDR==MOD_COMPRESSOR2_2_ALG0_STDRMSCOMPRESSOREXPGAINALGS3002TC_ADDR+2,"Decay must be contiguous");
static_assert(MOD_COMPRESSOR2_2_ALG0_STDRMSCOMPRESSOREXPGAINALGS3002ATTENUATION_ADDR==MOD_COMPRESSOR2_2_ALG0_STDRMSCOMPRESSOREXPGAINALGS3002TC_ADDR+3,"Gain must be contiguous");


// Seven persistent slots, separate from Mixer preferences and EQ20 SD files.
struct MicPresetBlob {
 uint32_t magic,version;
 uint8_t curve[212],scalars[16]; // TC / HOLD / DECAY / ATTENUATION order
 double values[8],packedGain;
 uint32_t crc;
};
static Preferences mcPresetPrefs;
static bool mcPresetPrefsReady=false;
static int mcPresetCachedMask=-1;
static bool mcPresetOpen(){if(!mcPresetPrefsReady)mcPresetPrefsReady=mcPresetPrefs.begin("mclimiter",false);return mcPresetPrefsReady;}
static uint32_t mcPresetCrc(const MicPresetBlob& p){
 uint32_t c=0xffffffffU;const uint8_t* b=(const uint8_t*)&p;
 for(size_t i=0;i<offsetof(MicPresetBlob,crc);i++){c^=b[i];for(int k=0;k<8;k++)c=(c>>1)^((c&1)?0xedb88320U:0);}
 return ~c;
}
static bool mcPresetValid(const MicPresetBlob& p){
 if(p.magic!=0x4D435031U||p.version!=1||p.crc!=mcPresetCrc(p))return false;
 BtLimiterCurve::Params curve={p.values[0],p.values[1],p.values[2],p.values[3]};uint32_t words[53];
 if(!BtLimiterCurve::generate(curve,p.packedGain,words))return false;
 for(int i=0;i<53;i++)if(llabs((long long)words[i]-BtLimiterScalar::word(p.curve+4*i))>1)return false;
 for(int i=0;i<4;i++){
  double v=p.values[i+4];uint32_t w=BtLimiterScalar::word(p.scalars+4*((i+3)%4));
  if(!isfinite(v)||v<(i==0?-24.01:0.99)||v>(i==0?24.01:(i==1?500.5:2100)))return false;
  if(llabs((long long)BtLimiterScalar::encode(i+4,v)-w)>1)return false;
 }
 return p.values[6]+0.03>=p.values[5];
}
static bool mcPresetRead(int slot,MicPresetBlob& p){
 if(slot<1||slot>7||!mcPresetOpen())return false;
 char key[4];snprintf(key,sizeof(key),"m%d",slot);
 return mcPresetPrefs.getBytesLength(key)==sizeof(p)&&mcPresetPrefs.getBytes(key,&p,sizeof(p))==sizeof(p)&&mcPresetValid(p);
}
static uint8_t mcPresetMask(){if(mcPresetCachedMask>=0)return (uint8_t)mcPresetCachedMask;uint8_t mask=0;MicPresetBlob p;for(int slot=1;slot<=7;slot++)if(mcPresetRead(slot,p))mask|=1U<<(slot-1);mcPresetCachedMask=mask;return mask;}
static void mcPresetState(){
 if(!mcPresetOpen()){sendFrame('S',"MCMEMERR,NVS");return;}
 char msg[48];snprintf(msg,sizeof(msg),"MCMEMSTATE,%u,%d",(unsigned)mcPresetMask(),mcPresetActive);sendFrame('S',msg);
}
static void mcPresetCommand(bool save,int slot){
 if(slot<1||slot>7){sendFrame('S',"MCMEMERR,SLOT");return;}
 if(mcScalarFault){sendFrame('S',"MCMEMERR,RESET_REQUIRED");return;}
 if(!mcCurveReady){sendFrame('S',"MCMEMERR,UNMATCHED_EXPORT");return;}
 if(!mcPresetOpen()){sendFrame('S',"MCMEMERR,NVS");return;}
 MicPresetBlob p;memset(&p,0,sizeof(p));
 if(save){
  p.magic=0x4D435031U;p.version=1;
  if(!mcCurveRead(p.curve)||memcmp(p.curve,mcCurveCurrent,212)!=0){sendFrame('S',"MCMEMERR,CURVE_READ");return;}
  uint8_t b[4][4];double v[4];if(!mcScalarRead(b,v)){sendFrame('S',"MCMEMERR,READ");return;}
  p.values[0]=mcCurveParams.threshold;p.values[1]=mcCurveParams.ratio;p.values[2]=mcCurveParams.expander;p.values[3]=mcCurveParams.knee;
  for(int i=0;i<4;i++){p.values[i+4]=v[i];memcpy(p.scalars+4*i,b[(i+1)%4],4);}
  p.packedGain=mcCurvePackedGain;p.crc=mcPresetCrc(p);
  if(!mcPresetValid(p)){sendFrame('S',"MCMEMERR,DATA");return;}
  char key[4];snprintf(key,sizeof(key),"m%d",slot);
  if(mcPresetPrefs.putBytes(key,&p,sizeof(p))!=sizeof(p)){sendFrame('S',"MCMEMERR,SAVE");return;}
  mcPresetCachedMask=-1;MicPresetBlob verify;
  if(!mcPresetRead(slot,verify)||memcmp(&p,&verify,sizeof(p))!=0){sendFrame('S',"MCMEMERR,VERIFY");return;}
 }else{
  if(!mcPresetRead(slot,p)){mcPresetCachedMask=-1;mcPresetState();sendFrame('S',"MCMEMERR,EMPTY_OR_INVALID");return;}
  if(!mcCurveApply(p.curve,p.scalars)){mcPresetState();sendFrame('S',"MCMEMERR,DSP_WRITE");return;}
  mcCurveParams={p.values[0],p.values[1],p.values[2],p.values[3]};mcCurvePackedGain=p.packedGain;
  for(int i=0;i<4;i++){mcScalarKnown[i]=p.values[i+4];mcScalarKnownWord[i]=BtLimiterScalar::word(p.scalars+4*((i+3)%4));}
  mcPresetActive=slot;mcScalarState();mcCurveState();
 }
 char msg[64];snprintf(msg,sizeof(msg),"MCMEMACK,%s,%d,%u,%d",save?"SAVE":"LOAD",slot,(unsigned)mcPresetMask(),mcPresetActive);sendFrame('S',msg);
 if (mixerMonitorEnabled()) Serial.printf("[MIC LIMITER MEMORY] %s M%d OK - %s\n",save?"SAVE":"LOAD",slot,save?"NVS verified":"57 DSP words verified");
}

