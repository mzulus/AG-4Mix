#pragma once
// Internal implementation; included only by esp32_due_link.cpp.
// Separate LINE state for the 53-point curve, four scalar parameters and presets.
// Existing ON/OFF mux and compensation gain logic remain in the main sketch.
static const uint16_t lnScalarAddr[4]={
 MOD_COMPRESSOR2_4_ALG0_STDRMSCOMPRESSOREXPGAINALGS3004ATTENUATION_ADDR,
 MOD_COMPRESSOR2_4_ALG0_STDRMSCOMPRESSOREXPGAINALGS3004TC_ADDR,
 MOD_COMPRESSOR2_4_ALG0_STDRMSCOMPRESSOREXPGAINALGS3004HOLD_ADDR,
 MOD_COMPRESSOR2_4_ALG0_STDRMSCOMPRESSOREXPGAINALGS3004DECAY_ADDR
};
static_assert(MOD_COMPRESSOR2_4_ALG0_STDRMSCOMPRESSOREXPGAINALGS3004HOLD_ADDR ==
 MOD_COMPRESSOR2_4_ALG0_STDRMSCOMPRESSOREXPGAINALGS3004TC_ADDR+1,"Attack/Hold must be contiguous");
static double lnScalarKnown[4]={0,2,80,180};
static uint32_t lnScalarKnownWord[4]={0,0,0,0};
static int lnPresetActive=0;
static void lnPresetState();
static bool lnScalarFault=false;
static uint8_t lnScalarDefaults[4][4];
static bool lnScalarDefaultsValid=false;
static const uint16_t lnCurveAddr=MOD_COMPRESSOR2_4_ALG0_STDRMSCOMPRESSOREXPGAINALGS3004POINTS0_ADDR;
static_assert(MOD_COMPRESSOR2_4_ALG0_STDRMSCOMPRESSOREXPGAINALGS3004POINTS52_ADDR==lnCurveAddr+52,"LINE curve must be contiguous");
static uint8_t lnCurveDefaults[212],lnCurveCurrent[212];
// Effective curve in this exact Mixer export, recovered from its 53 points.
// SigmaStudio's displayed slider ratio (48.5) is not the effective BP slope.
static const BtLimiterCurve::Params lnCurveInitial={-3,47.17661736071483,1,1};
static BtLimiterCurve::Params lnCurveParams=lnCurveInitial;
static double lnCurvePackedGain=0;
static bool lnCurveReady=false;
static bool lnCurveRead(uint8_t* b){for(int i=0;i<53;i++)if(!i2cRead4(lnCurveAddr+i,b+4*i))return false;return true;}
void esp32DueLinkCaptureLineLimiterDefaults(){
 lnScalarDefaultsValid=false;lnCurveReady=false;lnPresetActive=0;
 for(int i=0;i<4;i++){
  lnScalarKnownWord[i]=0;
  if(!i2cRead4(lnScalarAddr[i],lnScalarDefaults[i])){Serial.println("[LINE LIMITER DEFAULTS] READ ERROR");return;}
 }
 if(!lnCurveRead(lnCurveDefaults)){Serial.println("[LINE LIMITER DEFAULTS] CURVE READ ERROR");return;}
 memcpy(lnCurveCurrent,lnCurveDefaults,212);lnCurveParams=lnCurveInitial;lnCurvePackedGain=0;
 uint32_t expected[53];bool matched=BtLimiterCurve::generate(lnCurveInitial,0,expected);
 for(int i=0;i<53&&matched;i++){
  uint32_t actual=BtLimiterScalar::word(lnCurveDefaults+4*i);
  matched=llabs((long long)actual-expected[i])<=1;
 }
 lnCurveReady=matched;lnScalarDefaultsValid=true;lnScalarFault=false;
 if (!matched || mixerMonitorEnabled()) Serial.printf("[LINE LIMITER DEFAULTS] Captured 57 words; curve metadata=%s\n",matched?"OK":"UNMATCHED");
}

static bool lnScalarRead(uint8_t b[4][4],double v[4]) {
 for(int n=0;n<4;n++) {
  if(!i2cRead4(lnScalarAddr[n],b[n])){Serial.printf("[LINE LIMITER READ] I2C ERROR id=%d addr=0x%04X\n",n+4,lnScalarAddr[n]);return false;}
  uint32_t w=BtLimiterScalar::word(b[n]);
  v[n]=w==lnScalarKnownWord[n]?lnScalarKnown[n]:BtLimiterScalar::decode(n+4,w);
  if (mixerMonitorEnabled()) Serial.printf("[LINE LIMITER READ] id=%d addr=0x%04X word=0x%08lX value=%.6f\n",n+4,lnScalarAddr[n],(unsigned long)w,v[n]);
  // Decoded, quantized DSP values may lie just outside the nominal range.
  if(!isfinite(v[n]) || v[n]< (n==0?-24.01:0.99) || v[n]>(n==0?24.01:(n==1?500.5:2100)))return false;
 }
 return true;
}
static void lnScalarState() {
 uint8_t b[4][4];double v[4];
 if(!lnScalarRead(b,v)){sendFrame('S',"LNSCERR,READ");return;}
 char msg[100];snprintf(msg,sizeof(msg),"LNSCSTATE,%.4f,%.4f,%.4f,%.4f",v[0],v[1],v[2],v[3]);
 sendFrame('S',msg);
}
static void lnScalarSet(int id,double value) {
 if(lnScalarFault){sendFrame('S',"LNSCERR,RESET_REQUIRED");return;}
 uint8_t old[4][4];double v[4];
 if(!BtLimiterScalar::valid(id,value)){sendFrame('S',"LNSCERR,RANGE");return;}
 if(!lnScalarRead(old,v)){sendFrame('S',"LNSCERR,READ");return;}
 uint8_t next[4][4];memcpy(next,old,sizeof(next));
 int n=id-4;v[n]=value;
 if(id==5 && v[2]<value)v[2]=value;
 if(id==6 && value<v[1])v[2]=v[1];
 bool changed[4]={false,false,false,false};changed[n]=true;
 if(id==5 && BtLimiterScalar::decode(6,BtLimiterScalar::word(old[2]))<value)changed[2]=true;
 for(int i=0;i<4;i++)if(changed[i])BtLimiterScalar::bytes(BtLimiterScalar::encode(i+4,v[i]),next[i]);
 // Attack/Hold in a single contiguous I2C transfer; no intermediate Hold<Attack.
 bool ok;
 if(id==5 || id==6){uint8_t pair[8];memcpy(pair,next[1],4);memcpy(pair+4,next[2],4);ok=sigma_write_block(lnScalarAddr[1],pair,8);}
 else ok=sigma_write_block(lnScalarAddr[n],next[n],4);
 for(int i=0;i<4 && ok;i++)if(changed[i]){uint8_t check[4];ok=i2cRead4(lnScalarAddr[i],check)&&memcmp(check,next[i],4)==0;}
 if(!ok){
  bool restored=true;
  if(id==5 || id==6){uint8_t pair[8];memcpy(pair,old[1],4);memcpy(pair+4,old[2],4);restored=sigma_write_block(lnScalarAddr[1],pair,8);}
  else restored=sigma_write_block(lnScalarAddr[n],old[n],4);
  for(int i=0;i<4;i++)if(changed[i]){uint8_t check[4];bool match=i2cRead4(lnScalarAddr[i],check)&&memcmp(check,old[i],4)==0;restored=match&&restored;}
  lnScalarFault=!restored;if(lnScalarFault)lnPresetActive=0;
  sendFrame('S',restored?"LNSCERR,WRITE_ROLLED_BACK":"LNSCERR,RESET_REQUIRED");return;
 }
 for(int i=0;i<4;i++)if(changed[i]){lnScalarKnown[i]=v[i];lnScalarKnownWord[i]=BtLimiterScalar::word(next[i]);}
 if (mixerMonitorEnabled()) Serial.printf("[LINE LIMITER] DSP OK id=%d value=%.4f Hold=%.4f\n",id,value,v[2]);
 lnPresetActive=0;lnScalarState();lnPresetState();
}



static bool lnCurveApply(const uint8_t target[212],const uint8_t* scalars=nullptr){
 uint8_t oldCurve[212],oldScalars[16],fader[4];
 const uint16_t faderAddr=MOD_MULTIPLE1_6_ALG0_TARGET_ADDR;
 if(!lnCurveRead(oldCurve)||!i2cRead4(faderAddr,fader)){sendFrame('S',"LNSCERR,READ");return false;}
 for(int i=0;i<4;i++)if(!i2cRead4(lnScalarAddr[1]+i,oldScalars+4*i)){sendFrame('S',"LNSCERR,READ");return false;}
 uint8_t zero[4]={0,0,0,0},check[212];
 // Avoid processing a partially written 53-point table. Only LINE is muted;
 // exact LINE fader bytes are restored, without changing Mixer state or NVS.
 bool ok=sigma_write_block(faderAddr,zero,4);
 if(ok){uint8_t q[4];ok=i2cRead4(faderAddr,q)&&memcmp(q,zero,4)==0;}
 if(ok){delay(10);ok=sigma_write_block(lnCurveAddr,target,212);}
 if(ok)ok=lnCurveRead(check)&&memcmp(check,target,212)==0;
 if(ok&&scalars)ok=sigma_write_block(lnScalarAddr[1],scalars,16);
 for(int i=0;i<4&&ok&&scalars;i++){uint8_t q[4];ok=i2cRead4(lnScalarAddr[1]+i,q)&&memcmp(q,scalars+4*i,4)==0;}
 if(ok)ok=sigma_write_block(faderAddr,fader,4);
 if(ok){uint8_t q[4];ok=i2cRead4(faderAddr,q)&&memcmp(q,fader,4)==0;}
 if(!ok){
  // Keep/restore LINE mute while rolling back both data ranges.
  bool restored=sigma_write_block(faderAddr,zero,4);
  bool q=sigma_write_block(lnCurveAddr,oldCurve,212);restored=q&&restored;
  q=lnCurveRead(check)&&memcmp(check,oldCurve,212)==0;restored=q&&restored;
  if(scalars){q=sigma_write_block(lnScalarAddr[1],oldScalars,16);restored=q&&restored;}
  for(int i=0;i<4&&scalars;i++){uint8_t bytes[4];q=i2cRead4(lnScalarAddr[1]+i,bytes)&&memcmp(bytes,oldScalars+4*i,4)==0;restored=q&&restored;}
  // Restore output only after a verified rollback.
  if(restored){q=sigma_write_block(faderAddr,fader,4);restored=q&&restored;uint8_t bytes[4];q=i2cRead4(faderAddr,bytes)&&memcmp(bytes,fader,4)==0;restored=q&&restored;}
  if(!restored)sigma_write_block(faderAddr,zero,4);
  lnScalarFault=!restored;if(lnScalarFault)lnPresetActive=0;
  sendFrame('S',restored?"LNSCERR,WRITE_ROLLED_BACK":"LNSCERR,RESET_REQUIRED");return false;
 }
 memcpy(lnCurveCurrent,target,212);return true;
}
static void lnCurveState(){
 if(!lnCurveReady){sendFrame('S',"LNCRERR,UNMATCHED_EXPORT");return;}
 uint8_t actual[212];
 if(!lnCurveRead(actual)||memcmp(actual,lnCurveCurrent,212)!=0){sendFrame('S',"LNCRERR,CURVE_CHANGED");return;}
 char msg[112];snprintf(msg,sizeof(msg),"LNCRSTATE,%.6f,%.6f,%.6f,%.0f,%.4f",lnCurveParams.threshold,lnCurveParams.ratio,lnCurveParams.expander,lnCurveParams.knee,lnCurvePackedGain);
 sendFrame('S',msg);
}
static void lnCurveSet(int id,double value){
 if(lnScalarFault){sendFrame('S',"LNSCERR,RESET_REQUIRED");return;}
 if(!lnCurveReady){sendFrame('S',"LNCRERR,UNMATCHED_EXPORT");return;}
 uint8_t actual[212];
 if(!lnCurveRead(actual)||memcmp(actual,lnCurveCurrent,212)!=0){sendFrame('S',"LNCRERR,CURVE_CHANGED");return;}
 BtLimiterCurve::Params next=lnCurveParams;
 if(id==0)next.threshold=value;else if(id==1)next.ratio=value;else if(id==2)next.expander=value;else if(id==3)next.knee=value;else{sendFrame('S',"LNCRERR,RANGE");return;}
 uint8_t b[4][4];double v[4];uint32_t words[53];uint8_t target[212];
 if(!lnScalarRead(b,v)){sendFrame('S',"LNSCERR,READ");return;}
 if(!BtLimiterCurve::generate(next,v[0],words)){sendFrame('S',"LNCRERR,RANGE");return;}
 for(int i=0;i<53;i++)BtLimiterScalar::bytes(words[i],target+4*i);
 if(!lnCurveApply(target))return;
 lnCurveParams=next;lnCurvePackedGain=v[0];
 if (mixerMonitorEnabled()) Serial.printf("[LINE LIMITER CURVE] DSP OK id=%d value=%.4f; 53 points verified\n",id,value);
 lnPresetActive=0;lnCurveState();lnPresetState();
}
static void lnScalarReset(){
 if(!lnScalarDefaultsValid){sendFrame('S',"LNSCERR,NO_DEFAULTS");return;}
 if(lnScalarFault){sendFrame('S',"LNSCERR,RESET_REQUIRED");return;}
 uint8_t target[16];for(int i=0;i<4;i++)memcpy(target+4*i,lnScalarDefaults[(i+1)%4],4);
 if(!lnCurveApply(lnCurveDefaults,target))return;
 for(int i=0;i<4;i++){
  lnScalarKnownWord[i]=BtLimiterScalar::word(lnScalarDefaults[i]);
  lnScalarKnown[i]=BtLimiterScalar::decode(i+4,lnScalarKnownWord[i]);
 }
 lnCurveParams=lnCurveInitial;lnCurvePackedGain=0;
 char msg[100];snprintf(msg,sizeof(msg),"LNSCRESETOK,%.4f,%.4f,%.4f,%.4f",lnScalarKnown[0],lnScalarKnown[1],lnScalarKnown[2],lnScalarKnown[3]);
 lnPresetActive=0;sendFrame('S',msg);lnCurveState();lnPresetState();
 if (mixerMonitorEnabled()) Serial.println("[LINE LIMITER RESET] DSP verified - 57 loaded words restored");
}
static_assert(MOD_COMPRESSOR2_4_ALG0_STDRMSCOMPRESSOREXPGAINALGS3004DECAY_ADDR==MOD_COMPRESSOR2_4_ALG0_STDRMSCOMPRESSOREXPGAINALGS3004TC_ADDR+2,"Decay must be contiguous");
static_assert(MOD_COMPRESSOR2_4_ALG0_STDRMSCOMPRESSOREXPGAINALGS3004ATTENUATION_ADDR==MOD_COMPRESSOR2_4_ALG0_STDRMSCOMPRESSOREXPGAINALGS3004TC_ADDR+3,"Gain must be contiguous");


// Seven persistent slots, separate from Mixer preferences and EQ20 SD files.
struct LinePresetBlob {
 uint32_t magic,version;
 uint8_t curve[212],scalars[16]; // TC / HOLD / DECAY / ATTENUATION order
 double values[8],packedGain;
 uint32_t crc;
};
static Preferences lnPresetPrefs;
static bool lnPresetPrefsReady=false;
static int lnPresetCachedMask=-1;
static bool lnPresetOpen(){if(!lnPresetPrefsReady)lnPresetPrefsReady=lnPresetPrefs.begin("lnlimiter",false);return lnPresetPrefsReady;}
static uint32_t lnPresetCrc(const LinePresetBlob& p){
 uint32_t c=0xffffffffU;const uint8_t* b=(const uint8_t*)&p;
 for(size_t i=0;i<offsetof(LinePresetBlob,crc);i++){c^=b[i];for(int k=0;k<8;k++)c=(c>>1)^((c&1)?0xedb88320U:0);}
 return ~c;
}
static bool lnPresetValid(const LinePresetBlob& p){
 if(p.magic!=0x4C4E5031U||p.version!=1||p.crc!=lnPresetCrc(p))return false;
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
static bool lnPresetRead(int slot,LinePresetBlob& p){
 if(slot<1||slot>7||!lnPresetOpen())return false;
 char key[4];snprintf(key,sizeof(key),"m%d",slot);
 return lnPresetPrefs.getBytesLength(key)==sizeof(p)&&lnPresetPrefs.getBytes(key,&p,sizeof(p))==sizeof(p)&&lnPresetValid(p);
}
static uint8_t lnPresetMask(){if(lnPresetCachedMask>=0)return (uint8_t)lnPresetCachedMask;uint8_t mask=0;LinePresetBlob p;for(int slot=1;slot<=7;slot++)if(lnPresetRead(slot,p))mask|=1U<<(slot-1);lnPresetCachedMask=mask;return mask;}
static void lnPresetState(){
 if(!lnPresetOpen()){sendFrame('S',"LNMEMERR,NVS");return;}
 char msg[48];snprintf(msg,sizeof(msg),"LNMEMSTATE,%u,%d",(unsigned)lnPresetMask(),lnPresetActive);sendFrame('S',msg);
}
static void lnPresetCommand(bool save,int slot){
 if(slot<1||slot>7){sendFrame('S',"LNMEMERR,SLOT");return;}
 if(lnScalarFault){sendFrame('S',"LNMEMERR,RESET_REQUIRED");return;}
 if(!lnCurveReady){sendFrame('S',"LNMEMERR,UNMATCHED_EXPORT");return;}
 if(!lnPresetOpen()){sendFrame('S',"LNMEMERR,NVS");return;}
 LinePresetBlob p;memset(&p,0,sizeof(p));
 if(save){
  p.magic=0x4C4E5031U;p.version=1;
  if(!lnCurveRead(p.curve)||memcmp(p.curve,lnCurveCurrent,212)!=0){sendFrame('S',"LNMEMERR,CURVE_READ");return;}
  uint8_t b[4][4];double v[4];if(!lnScalarRead(b,v)){sendFrame('S',"LNMEMERR,READ");return;}
  p.values[0]=lnCurveParams.threshold;p.values[1]=lnCurveParams.ratio;p.values[2]=lnCurveParams.expander;p.values[3]=lnCurveParams.knee;
  for(int i=0;i<4;i++){p.values[i+4]=v[i];memcpy(p.scalars+4*i,b[(i+1)%4],4);}
  p.packedGain=lnCurvePackedGain;p.crc=lnPresetCrc(p);
  if(!lnPresetValid(p)){sendFrame('S',"LNMEMERR,DATA");return;}
  char key[4];snprintf(key,sizeof(key),"m%d",slot);
  if(lnPresetPrefs.putBytes(key,&p,sizeof(p))!=sizeof(p)){sendFrame('S',"LNMEMERR,SAVE");return;}
  lnPresetCachedMask=-1;LinePresetBlob verify;
  if(!lnPresetRead(slot,verify)||memcmp(&p,&verify,sizeof(p))!=0){sendFrame('S',"LNMEMERR,VERIFY");return;}
 }else{
  if(!lnPresetRead(slot,p)){lnPresetCachedMask=-1;lnPresetState();sendFrame('S',"LNMEMERR,EMPTY_OR_INVALID");return;}
  if(!lnCurveApply(p.curve,p.scalars)){lnPresetState();sendFrame('S',"LNMEMERR,DSP_WRITE");return;}
  lnCurveParams={p.values[0],p.values[1],p.values[2],p.values[3]};lnCurvePackedGain=p.packedGain;
  for(int i=0;i<4;i++){lnScalarKnown[i]=p.values[i+4];lnScalarKnownWord[i]=BtLimiterScalar::word(p.scalars+4*((i+3)%4));}
  lnPresetActive=slot;lnScalarState();lnCurveState();
 }
 char msg[64];snprintf(msg,sizeof(msg),"LNMEMACK,%s,%d,%u,%d",save?"SAVE":"LOAD",slot,(unsigned)lnPresetMask(),lnPresetActive);sendFrame('S',msg);
 if (mixerMonitorEnabled()) Serial.printf("[LINE LIMITER MEMORY] %s M%d OK - %s\n",save?"SAVE":"LOAD",slot,save?"NVS verified":"57 DSP words verified");
}

