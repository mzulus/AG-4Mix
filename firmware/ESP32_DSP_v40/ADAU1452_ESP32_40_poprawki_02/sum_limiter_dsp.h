#pragma once
// Internal implementation; included only by esp32_due_link.cpp.
// Separate SUM state for the 53-point curve, four scalar parameters and presets.
// Existing ON/OFF mux and compensation gain logic remain in the main sketch.
static const uint16_t smScalarAddr[4]={
 MOD_COMPRESSOR2_5_ALG0_STDRMSCOMPRESSOREXPGAINALGS3005ATTENUATION_ADDR,
 MOD_COMPRESSOR2_5_ALG0_STDRMSCOMPRESSOREXPGAINALGS3005TC_ADDR,
 MOD_COMPRESSOR2_5_ALG0_STDRMSCOMPRESSOREXPGAINALGS3005HOLD_ADDR,
 MOD_COMPRESSOR2_5_ALG0_STDRMSCOMPRESSOREXPGAINALGS3005DECAY_ADDR
};
static_assert(MOD_COMPRESSOR2_5_ALG0_STDRMSCOMPRESSOREXPGAINALGS3005HOLD_ADDR ==
 MOD_COMPRESSOR2_5_ALG0_STDRMSCOMPRESSOREXPGAINALGS3005TC_ADDR+1,"Attack/Hold must be contiguous");
static double smScalarKnown[4]={0,1,5,60};
static uint32_t smScalarKnownWord[4]={0,0,0,0};
static int smPresetActive=0;
static void smPresetState();
static bool smScalarFault=false;
static uint8_t smScalarDefaults[4][4];
static bool smScalarDefaultsValid=false;
static const uint16_t smCurveAddr=MOD_COMPRESSOR2_5_ALG0_STDRMSCOMPRESSOREXPGAINALGS3005POINTS0_ADDR;
static_assert(MOD_COMPRESSOR2_5_ALG0_STDRMSCOMPRESSOREXPGAINALGS3005POINTS52_ADDR==smCurveAddr+52,"SUM curve must be contiguous");
static uint8_t smCurveDefaults[212],smCurveCurrent[212];
// Effective curve in this exact Mixer export, recovered from its 53 points.
// SigmaStudio's displayed slider ratio (3.03) is not the effective BP slope.
static const BtLimiterCurve::Params smCurveInitial={-1,100,1,1};
static BtLimiterCurve::Params smCurveParams=smCurveInitial;
static double smCurvePackedGain=0;
static bool smCurveReady=false;
static bool smCurveRead(uint8_t* b){for(int i=0;i<53;i++)if(!i2cRead4(smCurveAddr+i,b+4*i))return false;return true;}
void esp32DueLinkCaptureSumLimiterDefaults(){
 smScalarDefaultsValid=false;smCurveReady=false;smPresetActive=0;
 for(int i=0;i<4;i++){
  smScalarKnownWord[i]=0;
  if(!i2cRead4(smScalarAddr[i],smScalarDefaults[i])){Serial.println("[SUM LIMITER DEFAULTS] READ ERROR");return;}
 }
 if(!smCurveRead(smCurveDefaults)){Serial.println("[SUM LIMITER DEFAULTS] CURVE READ ERROR");return;}
 memcpy(smCurveCurrent,smCurveDefaults,212);smCurveParams=smCurveInitial;smCurvePackedGain=0;
 uint32_t expected[53];bool matched=BtLimiterCurve::generate(smCurveInitial,0,expected);
 for(int i=0;i<53&&matched;i++){
  uint32_t actual=BtLimiterScalar::word(smCurveDefaults+4*i);
  matched=llabs((long long)actual-expected[i])<=1;
 }
 smCurveReady=matched;smScalarDefaultsValid=true;smScalarFault=false;
 if (!matched || mixerMonitorEnabled()) Serial.printf("[SUM LIMITER DEFAULTS] Captured 57 words; curve metadata=%s\n",matched?"OK":"UNMATCHED");
}

static bool smScalarRead(uint8_t b[4][4],double v[4]) {
 for(int n=0;n<4;n++) {
  if(!i2cRead4(smScalarAddr[n],b[n])){Serial.printf("[SUM LIMITER READ] I2C ERROR id=%d addr=0x%04X\n",n+4,smScalarAddr[n]);return false;}
  uint32_t w=BtLimiterScalar::word(b[n]);
  v[n]=w==smScalarKnownWord[n]?smScalarKnown[n]:BtLimiterScalar::decode(n+4,w);
  if (mixerMonitorEnabled()) Serial.printf("[SUM LIMITER READ] id=%d addr=0x%04X word=0x%08lX value=%.6f\n",n+4,smScalarAddr[n],(unsigned long)w,v[n]);
  // Decoded, quantized DSP values may lie just outside the nominal range.
  if(!isfinite(v[n]) || v[n]< (n==0?-24.01:0.99) || v[n]>(n==0?24.01:(n==1?500.5:2100)))return false;
 }
 return true;
}
static void smScalarState() {
 uint8_t b[4][4];double v[4];
 if(!smScalarRead(b,v)){sendFrame('S',"SMSCERR,READ");return;}
 char msg[100];snprintf(msg,sizeof(msg),"SMSCSTATE,%.4f,%.4f,%.4f,%.4f",v[0],v[1],v[2],v[3]);
 sendFrame('S',msg);
}
static void smScalarSet(int id,double value) {
 if(smScalarFault){sendFrame('S',"SMSCERR,RESET_REQUIRED");return;}
 uint8_t old[4][4];double v[4];
 if(!BtLimiterScalar::valid(id,value)){sendFrame('S',"SMSCERR,RANGE");return;}
 if(!smScalarRead(old,v)){sendFrame('S',"SMSCERR,READ");return;}
 uint8_t next[4][4];memcpy(next,old,sizeof(next));
 int n=id-4;v[n]=value;
 if(id==5 && v[2]<value)v[2]=value;
 if(id==6 && value<v[1])v[2]=v[1];
 bool changed[4]={false,false,false,false};changed[n]=true;
 if(id==5 && BtLimiterScalar::decode(6,BtLimiterScalar::word(old[2]))<value)changed[2]=true;
 for(int i=0;i<4;i++)if(changed[i])BtLimiterScalar::bytes(BtLimiterScalar::encode(i+4,v[i]),next[i]);
 // Attack/Hold in a single contiguous I2C transfer; no intermediate Hold<Attack.
 bool ok;
 if(id==5 || id==6){uint8_t pair[8];memcpy(pair,next[1],4);memcpy(pair+4,next[2],4);ok=sigma_write_block(smScalarAddr[1],pair,8);}
 else ok=sigma_write_block(smScalarAddr[n],next[n],4);
 for(int i=0;i<4 && ok;i++)if(changed[i]){uint8_t check[4];ok=i2cRead4(smScalarAddr[i],check)&&memcmp(check,next[i],4)==0;}
 if(!ok){
  bool restored=true;
  if(id==5 || id==6){uint8_t pair[8];memcpy(pair,old[1],4);memcpy(pair+4,old[2],4);restored=sigma_write_block(smScalarAddr[1],pair,8);}
  else restored=sigma_write_block(smScalarAddr[n],old[n],4);
  for(int i=0;i<4;i++)if(changed[i]){uint8_t check[4];bool match=i2cRead4(smScalarAddr[i],check)&&memcmp(check,old[i],4)==0;restored=match&&restored;}
  smScalarFault=!restored;if(smScalarFault)smPresetActive=0;
  sendFrame('S',restored?"SMSCERR,WRITE_ROLLED_BACK":"SMSCERR,RESET_REQUIRED");return;
 }
 for(int i=0;i<4;i++)if(changed[i]){smScalarKnown[i]=v[i];smScalarKnownWord[i]=BtLimiterScalar::word(next[i]);}
 if (mixerMonitorEnabled()) Serial.printf("[SUM LIMITER] DSP OK id=%d value=%.4f Hold=%.4f\n",id,value,v[2]);
 smPresetActive=0;smScalarState();smPresetState();
}



static bool smCurveApply(const uint8_t target[212],const uint8_t* scalars=nullptr){
 uint8_t oldCurve[212],oldScalars[16],fader[4];
 const uint16_t faderAddr=MOD_SUMA_ALG0_TARGET_ADDR;
 if(!smCurveRead(oldCurve)||!i2cRead4(faderAddr,fader)){sendFrame('S',"SMSCERR,READ");return false;}
 for(int i=0;i<4;i++)if(!i2cRead4(smScalarAddr[1]+i,oldScalars+4*i)){sendFrame('S',"SMSCERR,READ");return false;}
 uint8_t zero[4]={0,0,0,0},check[212];
 // Avoid processing a partially written 53-point table. Only SUM is muted;
 // exact SUM fader bytes are restored, without changing Mixer state or NVS.
 bool ok=sigma_write_block(faderAddr,zero,4);
 if(ok){uint8_t q[4];ok=i2cRead4(faderAddr,q)&&memcmp(q,zero,4)==0;}
 if(ok){delay(10);ok=sigma_write_block(smCurveAddr,target,212);}
 if(ok)ok=smCurveRead(check)&&memcmp(check,target,212)==0;
 if(ok&&scalars)ok=sigma_write_block(smScalarAddr[1],scalars,16);
 for(int i=0;i<4&&ok&&scalars;i++){uint8_t q[4];ok=i2cRead4(smScalarAddr[1]+i,q)&&memcmp(q,scalars+4*i,4)==0;}
 if(ok)ok=sigma_write_block(faderAddr,fader,4);
 if(ok){uint8_t q[4];ok=i2cRead4(faderAddr,q)&&memcmp(q,fader,4)==0;}
 if(!ok){
  // Keep/restore SUM mute while rolling back both data ranges.
  bool restored=sigma_write_block(faderAddr,zero,4);
  bool q=sigma_write_block(smCurveAddr,oldCurve,212);restored=q&&restored;
  q=smCurveRead(check)&&memcmp(check,oldCurve,212)==0;restored=q&&restored;
  if(scalars){q=sigma_write_block(smScalarAddr[1],oldScalars,16);restored=q&&restored;}
  for(int i=0;i<4&&scalars;i++){uint8_t bytes[4];q=i2cRead4(smScalarAddr[1]+i,bytes)&&memcmp(bytes,oldScalars+4*i,4)==0;restored=q&&restored;}
  // Restore output only after a verified rollback.
  if(restored){q=sigma_write_block(faderAddr,fader,4);restored=q&&restored;uint8_t bytes[4];q=i2cRead4(faderAddr,bytes)&&memcmp(bytes,fader,4)==0;restored=q&&restored;}
  if(!restored)sigma_write_block(faderAddr,zero,4);
  smScalarFault=!restored;if(smScalarFault)smPresetActive=0;
  sendFrame('S',restored?"SMSCERR,WRITE_ROLLED_BACK":"SMSCERR,RESET_REQUIRED");return false;
 }
 memcpy(smCurveCurrent,target,212);return true;
}
static void smCurveState(){
 if(!smCurveReady){sendFrame('S',"SMCRERR,UNMATCHED_EXPORT");return;}
 uint8_t actual[212];
 if(!smCurveRead(actual)||memcmp(actual,smCurveCurrent,212)!=0){sendFrame('S',"SMCRERR,CURVE_CHANGED");return;}
 char msg[112];snprintf(msg,sizeof(msg),"SMCRSTATE,%.6f,%.6f,%.6f,%.0f,%.4f",smCurveParams.threshold,smCurveParams.ratio,smCurveParams.expander,smCurveParams.knee,smCurvePackedGain);
 sendFrame('S',msg);
}
static void smCurveSet(int id,double value){
 if(smScalarFault){sendFrame('S',"SMSCERR,RESET_REQUIRED");return;}
 if(!smCurveReady){sendFrame('S',"SMCRERR,UNMATCHED_EXPORT");return;}
 uint8_t actual[212];
 if(!smCurveRead(actual)||memcmp(actual,smCurveCurrent,212)!=0){sendFrame('S',"SMCRERR,CURVE_CHANGED");return;}
 BtLimiterCurve::Params next=smCurveParams;
 if(id==0)next.threshold=value;else if(id==1)next.ratio=value;else if(id==2)next.expander=value;else if(id==3)next.knee=value;else{sendFrame('S',"SMCRERR,RANGE");return;}
 uint8_t b[4][4];double v[4];uint32_t words[53];uint8_t target[212];
 if(!smScalarRead(b,v)){sendFrame('S',"SMSCERR,READ");return;}
 if(!BtLimiterCurve::generate(next,v[0],words)){sendFrame('S',"SMCRERR,RANGE");return;}
 for(int i=0;i<53;i++)BtLimiterScalar::bytes(words[i],target+4*i);
 if(!smCurveApply(target))return;
 smCurveParams=next;smCurvePackedGain=v[0];
 if (mixerMonitorEnabled()) Serial.printf("[SUM LIMITER CURVE] DSP OK id=%d value=%.4f; 53 points verified\n",id,value);
 smPresetActive=0;smCurveState();smPresetState();
}
static void smScalarReset(){
 if(!smScalarDefaultsValid){sendFrame('S',"SMSCERR,NO_DEFAULTS");return;}
 if(smScalarFault){sendFrame('S',"SMSCERR,RESET_REQUIRED");return;}
 uint8_t target[16];for(int i=0;i<4;i++)memcpy(target+4*i,smScalarDefaults[(i+1)%4],4);
 if(!smCurveApply(smCurveDefaults,target))return;
 for(int i=0;i<4;i++){
  smScalarKnownWord[i]=BtLimiterScalar::word(smScalarDefaults[i]);
  smScalarKnown[i]=BtLimiterScalar::decode(i+4,smScalarKnownWord[i]);
 }
 smCurveParams=smCurveInitial;smCurvePackedGain=0;
 char msg[100];snprintf(msg,sizeof(msg),"SMSCRESETOK,%.4f,%.4f,%.4f,%.4f",smScalarKnown[0],smScalarKnown[1],smScalarKnown[2],smScalarKnown[3]);
 smPresetActive=0;sendFrame('S',msg);smCurveState();smPresetState();
 if (mixerMonitorEnabled()) Serial.println("[SUM LIMITER RESET] DSP verified - 57 loaded words restored");
}
static_assert(MOD_COMPRESSOR2_5_ALG0_STDRMSCOMPRESSOREXPGAINALGS3005DECAY_ADDR==MOD_COMPRESSOR2_5_ALG0_STDRMSCOMPRESSOREXPGAINALGS3005TC_ADDR+2,"Decay must be contiguous");
static_assert(MOD_COMPRESSOR2_5_ALG0_STDRMSCOMPRESSOREXPGAINALGS3005ATTENUATION_ADDR==MOD_COMPRESSOR2_5_ALG0_STDRMSCOMPRESSOREXPGAINALGS3005TC_ADDR+3,"Gain must be contiguous");


// Seven persistent slots, separate from Mixer preferences and EQ20 SD files.
struct SumPresetBlob {
 uint32_t magic,version;
 uint8_t curve[212],scalars[16]; // TC / HOLD / DECAY / ATTENUATION order
 double values[8],packedGain;
 uint32_t crc;
};
static Preferences smPresetPrefs;
static bool smPresetPrefsReady=false;
static int smPresetCachedMask=-1;
static bool smPresetOpen(){if(!smPresetPrefsReady)smPresetPrefsReady=smPresetPrefs.begin("smlimiter",false);return smPresetPrefsReady;}
static uint32_t smPresetCrc(const SumPresetBlob& p){
 uint32_t c=0xffffffffU;const uint8_t* b=(const uint8_t*)&p;
 for(size_t i=0;i<offsetof(SumPresetBlob,crc);i++){c^=b[i];for(int k=0;k<8;k++)c=(c>>1)^((c&1)?0xedb88320U:0);}
 return ~c;
}
static bool smPresetValid(const SumPresetBlob& p){
 if(p.magic!=0x534D5031U||p.version!=1||p.crc!=smPresetCrc(p))return false;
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
static bool smPresetRead(int slot,SumPresetBlob& p){
 if(slot<1||slot>7||!smPresetOpen())return false;
 char key[4];snprintf(key,sizeof(key),"m%d",slot);
 return smPresetPrefs.getBytesLength(key)==sizeof(p)&&smPresetPrefs.getBytes(key,&p,sizeof(p))==sizeof(p)&&smPresetValid(p);
}
static uint8_t smPresetMask(){if(smPresetCachedMask>=0)return (uint8_t)smPresetCachedMask;uint8_t mask=0;SumPresetBlob p;for(int slot=1;slot<=7;slot++)if(smPresetRead(slot,p))mask|=1U<<(slot-1);smPresetCachedMask=mask;return mask;}
static void smPresetState(){
 if(!smPresetOpen()){sendFrame('S',"SMMEMERR,NVS");return;}
 char msg[48];snprintf(msg,sizeof(msg),"SMMEMSTATE,%u,%d",(unsigned)smPresetMask(),smPresetActive);sendFrame('S',msg);
}
static void smPresetCommand(bool save,int slot){
 if(slot<1||slot>7){sendFrame('S',"SMMEMERR,SLOT");return;}
 if(smScalarFault){sendFrame('S',"SMMEMERR,RESET_REQUIRED");return;}
 if(!smCurveReady){sendFrame('S',"SMMEMERR,UNMATCHED_EXPORT");return;}
 if(!smPresetOpen()){sendFrame('S',"SMMEMERR,NVS");return;}
 SumPresetBlob p;memset(&p,0,sizeof(p));
 if(save){
  p.magic=0x534D5031U;p.version=1;
  if(!smCurveRead(p.curve)||memcmp(p.curve,smCurveCurrent,212)!=0){sendFrame('S',"SMMEMERR,CURVE_READ");return;}
  uint8_t b[4][4];double v[4];if(!smScalarRead(b,v)){sendFrame('S',"SMMEMERR,READ");return;}
  p.values[0]=smCurveParams.threshold;p.values[1]=smCurveParams.ratio;p.values[2]=smCurveParams.expander;p.values[3]=smCurveParams.knee;
  for(int i=0;i<4;i++){p.values[i+4]=v[i];memcpy(p.scalars+4*i,b[(i+1)%4],4);}
  p.packedGain=smCurvePackedGain;p.crc=smPresetCrc(p);
  if(!smPresetValid(p)){sendFrame('S',"SMMEMERR,DATA");return;}
  char key[4];snprintf(key,sizeof(key),"m%d",slot);
  if(smPresetPrefs.putBytes(key,&p,sizeof(p))!=sizeof(p)){sendFrame('S',"SMMEMERR,SAVE");return;}
  smPresetCachedMask=-1;SumPresetBlob verify;
  if(!smPresetRead(slot,verify)||memcmp(&p,&verify,sizeof(p))!=0){sendFrame('S',"SMMEMERR,VERIFY");return;}
 }else{
  if(!smPresetRead(slot,p)){smPresetCachedMask=-1;smPresetState();sendFrame('S',"SMMEMERR,EMPTY_OR_INVALID");return;}
  if(!smCurveApply(p.curve,p.scalars)){smPresetState();sendFrame('S',"SMMEMERR,DSP_WRITE");return;}
  smCurveParams={p.values[0],p.values[1],p.values[2],p.values[3]};smCurvePackedGain=p.packedGain;
  for(int i=0;i<4;i++){smScalarKnown[i]=p.values[i+4];smScalarKnownWord[i]=BtLimiterScalar::word(p.scalars+4*((i+3)%4));}
  smPresetActive=slot;smScalarState();smCurveState();
 }
 char msg[64];snprintf(msg,sizeof(msg),"SMMEMACK,%s,%d,%u,%d",save?"SAVE":"LOAD",slot,(unsigned)smPresetMask(),smPresetActive);sendFrame('S',msg);
 if (mixerMonitorEnabled()) Serial.printf("[SUM LIMITER MEMORY] %s M%d OK - %s\n",save?"SAVE":"LOAD",slot,save?"NVS verified":"57 DSP words verified");
}

