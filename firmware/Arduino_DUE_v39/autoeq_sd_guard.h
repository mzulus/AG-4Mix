#ifndef AUTOEQ_SD_GUARD_H
#define AUTOEQ_SD_GUARD_H
#include <Arduino.h>
#include <SD.h>
#include "due_esp32_link.h"
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>

// Wspolna kontrola plikow AutoEQ. Indeksy jak w EQ20; nie dotyczy M1-M4.
struct AutoEqSdData {
  float gain[20];
  uint32_t mask;
  uint32_t session;
  uint8_t count;
};
static inline int aeSdBand(int hz) {
  const int freq[20]={50,75,100,135,185,250,340,450,630,860,1200,1600,2200,3000,4000,5500,7400,10000,13500,18500};
  for (int i=0;i<20;++i) if (freq[i]==hz) return i;
  return -1;
}
static inline char* aeSdTrim(char* p) {
  while (*p==' ' || *p=='\t' || *p=='\r') ++p;
  size_t n=strlen(p);
  while (n && (p[n-1]==' ' || p[n-1]=='\t' || p[n-1]=='\r')) p[--n]=0;
  return p;
}
static inline bool aeSdNumber(const char* p, float& value) {
  char* end;
  value=strtof(p,&end);
  if (end==p || !isfinite(value)) return false;
  while (*end==' ' || *end=='\t' || *end=='\r') ++end;
  return *end==0;
}
static inline bool aeSdUint(const char* p, uint32_t& value) {
  if (*p<'0' || *p>'9') return false;
  uint64_t n=0;
  while (*p>='0' && *p<='9') { n=n*10+(*p++-'0'); if (n>UINT32_MAX) return false; }
  while (*p==' ' || *p=='\t' || *p=='\r') ++p;
  if (*p) return false;
  value=(uint32_t)n; return true;
}
static inline bool aeSdEqLine(char* line, int& band, float& gain) {
  char* comma=strchr(line,',');
  if (!comma || strchr(comma+1,',')) return false;
  *comma=0; char* p=aeSdTrim(line); char* end;
  long hz=strtol(p,&end,10);
  if (end==p) return false;
  if (strncmp(end,"Hz",2)==0) end+=2;
  if (*aeSdTrim(end)!=0 || hz<0 || hz>20000) return false;
  band=aeSdBand((int)hz);
  return band>=1 && band<=18 && aeSdNumber(aeSdTrim(comma+1),gain) && gain>=-12.0f && gain<=12.0f;
}
static inline bool aeSdComplete(uint32_t mask, uint8_t expected=0) {
  const uint32_t core=0x0003FFFCUL; // EQ20 index 2..17: 100..10000 Hz
  const uint32_t full=core | (1UL<<1) | (1UL<<18); // 75 i 13500 Hz z aktualnego eksportu
  return (expected==0 && (mask==core || mask==full)) ||
         (expected==16 && mask==core) || (expected==18 && mask==full);
}
struct AeSdParser {
  AutoEqSdData data;
  bool inEq, seenEq, ended, modern, gotCount, gotSession, bad;
  AeSdParser():data{},inEq(false),seenEq(false),ended(false),modern(false),gotCount(false),gotSession(false),bad(false){}
  void line(char* raw) {
    char* p=aeSdTrim(raw); if (!*p) return;
    if (ended) { bad=true; return; }
    if (strcmp(p,"Q_VERSION=1")==0) { if(modern)bad=true; modern=true; return; }
    if (strncmp(p,"EQ_COUNT=",9)==0) {
      uint32_t n=0; if(gotCount || !aeSdUint(p+9,n) || (n!=16 && n!=18))bad=true;
      else {data.count=(uint8_t)n;gotCount=true;} return;
    }
    if (strncmp(p,"SESSION=",8)==0) {
      if(gotSession || !aeSdUint(p+8,data.session) || !data.session)bad=true;
      gotSession=true;return;
    }
    if (*p=='[') {
      inEq=false;
      if(strcmp(p,"[EQ]")==0) { if(seenEq)bad=true;seenEq=true;inEq=true; }
      if(strcmp(p,"[END]")==0) ended=true;
      return;
    }
    if (!inEq) return;
    int b;float v;
    if(!aeSdEqLine(p,b,v) || (data.mask & (1UL<<b))) {bad=true;return;}
    data.mask|=1UL<<b;data.gain[b]=v;
  }
  bool finish(uint8_t expected=0) {
    if(bad || !seenEq || !aeSdComplete(data.mask,expected)) return false;
    if(modern || gotCount || gotSession) {
      if(!modern || !gotCount || !gotSession || !ended || !aeSdComplete(data.mask,data.count))return false;
    } else {data.count=(data.mask & (1UL<<1)) ? 18 : 16;}
    return true;
  }
};
static inline bool aeSdReadFile(const char* path, AutoEqSdData& out, uint8_t expected=0) {
  dueEsp32LinkCaptureRx();
  File f=SD.open(path,FILE_READ);if(!f)return false;
  AeSdParser parser;char line[160];size_t pos=0;bool longLine=false;
  while(f.available()) {
    dueEsp32LinkCaptureRx();
    int c=f.read();if(c<0){f.close();return false;}
    if(c=='\n') {line[pos]=0; if(longLine)parser.bad=true;else parser.line(line);pos=0;longLine=false;}
    else if(pos<sizeof(line)-1)line[pos++]=(char)c;else longLine=true;
  }
  if(longLine)parser.bad=true;
  else if(pos){line[pos]=0;parser.line(line);}
  f.close();if(!parser.finish(expected))return false;out=parser.data;return true;
}
static inline bool aeSdNames(const char* path,char tmp[20],char bak[20]) {
  if(!path)return false;
  while(*path=='/')++path;
  const char* dot=strrchr(path,'.');if(!dot || dot-path>8 || strchr(path,'/'))return false;
  snprintf(tmp,20,"%.*s.TMP",(int)(dot-path),path);
  snprintf(bak,20,"%.*s.BAK",(int)(dot-path),path);return true;
}
static inline bool aeSdReadResult(const char* path,AutoEqSdData& out,uint8_t expected=0) {
  if(aeSdReadFile(path,out,expected))return true;
  char tmp[20],bak[20];return aeSdNames(path,tmp,bak) && aeSdReadFile(bak,out,expected);
}
static inline bool aeSdSameFiles(const char* a,const char* b) {
  dueEsp32LinkCaptureRx();
  File x=SD.open(a,FILE_READ),y=SD.open(b,FILE_READ);
  if(!x || !y){x.close();y.close();return false;}
  bool ok=x.size()==y.size();
  // SD ma wspolny cache sektora. Naprzemienny odczyt po 1 bajcie z dwoch
  // plikow wymuszal ponowne odczyty sektorow i zajmowal okolo 11 sekund.
  uint8_t xb[512], yb[512];
  while(ok && x.available()) {
    dueEsp32LinkCaptureRx();
    int nx=x.read(xb,sizeof(xb));
    dueEsp32LinkCaptureRx();
    int ny=y.read(yb,sizeof(yb));
    dueEsp32LinkCaptureRx();
    ok=nx>0 && nx==ny && memcmp(xb,yb,(size_t)nx)==0;
  }
  x.close();y.close();return ok;
}
static inline bool aeSdCopy(const char* from,const char* to) {
  dueEsp32LinkCaptureRx();
  File in=SD.open(from,FILE_READ);if(!in)return false;
  if(SD.exists(to) && !SD.remove(to)){in.close();return false;}
  File out=SD.open(to,FILE_WRITE);if(!out){in.close();return false;}
  uint8_t bytes[512];bool ok=true;
  while(in.available()) {
    dueEsp32LinkCaptureRx();
    int n=in.read(bytes,sizeof(bytes));
    dueEsp32LinkCaptureRx();
    if(n<=0 || out.write(bytes,(size_t)n)!=(size_t)n){ok=false;break;}
  }
  dueEsp32LinkCaptureRx();
  out.flush();in.close();out.close();
  dueEsp32LinkCaptureRx();
  return ok && aeSdSameFiles(from,to);
}
static inline File aeSdBegin(const char* path,uint8_t count,uint32_t session) {
  char tmp[20],bak[20];if(!aeSdNames(path,tmp,bak))return File();
  if(SD.exists(tmp) && !SD.remove(tmp))return File();
  File f=SD.open(tmp,FILE_WRITE);if(!f)return f;
  f.println("Q_VERSION=1");f.print("EQ_COUNT=");f.println(count);
  f.print("SESSION=");f.println(session);return f;
}
// SD Arduino nie gwarantuje atomowej zamiany nazwy. Staging + zweryfikowana
// kopia BAK zachowuja poprzedni wynik; loader moze odczytac BAK po awarii.
static inline bool aeSdCommit(const char* path,uint8_t count,uint32_t session) {
  char tmp[20],bak[20];AutoEqSdData staged,old,check;
  if(!aeSdNames(path,tmp,bak) || !aeSdReadFile(tmp,staged,count) || staged.session!=session)return false;
  bool hadOld=false;
  if(aeSdReadFile(path,old)) {
    if(!aeSdCopy(path,bak))return false;
    hadOld=true;
  } else if(aeSdReadFile(bak,old)) {
    hadOld=true; // Nie nadpisuj poprawnej BAK uszkodzonym plikiem aktywnym.
  } else if(SD.exists(path)) {
    // Takze przy chwilowym bledzie odczytu zachowaj poprzednie bajty
    // przed usunieciem aktywnego pliku. Blad kopii zatrzymuje zamiane.
    if(!aeSdCopy(path,bak))return false;
    hadOld=true;
  }
  if(aeSdCopy(tmp,path) && aeSdReadFile(path,check,count) && check.session==session) {
    SD.remove(tmp);return true;
  }
  if(hadOld)aeSdCopy(bak,path); // BAK pozostaje takze gdy odtwarzanie zawiedzie.
  else SD.remove(path);
  return false;
}
static inline bool aeSdSameSession(const AutoEqSdData& a,const AutoEqSdData& b) {
  return a.session==b.session; // 0/0 dopuszcza kompletne pliki starszego formatu.
}
#endif
