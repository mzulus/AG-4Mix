#include <Arduino.h>
#include <LCD.h>
#include <string.h>
#include <stdio.h>
#include <math.h>
#include <stdlib.h>
#include "screen_seting.h"
#include "screens.h"
#include "joystick.h"
#include "touch_gt9271.h"
#include "limiter_hold.h"
#include "screen_mikser.h"
#include "due_esp32_link.h"

extern ER5517Basic ER5517;
extern bool guiTouchIsDown();
namespace {
struct Rect { int x, y, w, h; };
// Paleta RGB565 zgodna z screen_mikser.cpp (przyciski, fokus i VU).
const uint16_t BG=0x0000, BORDER=0xFFFF, TEXT=0xFFFF;
const uint16_t ECRU=0xFF9C, GREEN=0x07E0, FOCUS=0x041F, EDIT=0xF800;
const uint16_t LIMIT_ON=0xE4FE, LIMIT_OFF=0xFFE6, UNKNOWN=0x8410;
// Proporcje zalacznika przeliczone na ekran 1024 x 600.
const Rect panels[]={{40,10,968,580},{48,84,172,502},{224,26,218,564},
                     {452,32,536,390},{452,430,536,158}};
enum Button { MIX, MIC_IN, MIC_OUT, EQ, LIMIT, COUNT };
const Rect buttons[COUNT]={{64,26,156,40},{57,108,151,40},{57,160,151,40},
                          {59,485,149,40},{60,533,148,40}};
int focus=MIX, touchButton=-1, pendingScreen=-1;
bool dirty=true, micInside=false, micKnown=false, ready=false;
bool touchDown=false, waitRelease=false, joyWaitRelease=false;
uint16_t touchX=0,touchY=0;
uint32_t lastQuery=0, stateSeenAt=0;
const uint32_t QUERY_MS=1000, STATE_TIMEOUT_MS=3500;
LimiterHold touchHold, joyHold;
bool lastEq=false,lastLimiter=false;
const Rect genControls[7]={{718,46,60,158},{718,242,60,158},{532,222,60,158},
                          {496,130,56,60},{464,268,56,60},{874,46,60,158},{874,242,60,158}};
int genValue[7]={-41,-41,-41,0,0,-41,-41},genWanted[7]={-41,-41,-41,0,0,-41,-41};
bool genKnown=false,genDirty=true,genEdit=false;
int genTouch=-1,genPending=-1,genSent=0;
uint32_t genSentAt=0,genSeenAt=0;
int controlPainted[7],buttonPainted[COUNT];
// Oddzielny cache pozycji uchwytu, stanu potwierdzenia i ramki fokusu.
// -1 w controlPainted oznacza brak narysowanej kontrolki na aktualnym ekranie.
int fieldPaintedSelected=-1;
char fieldPainted[4][8]={{0}};
char statusPainted[64]={0};
bool statusPaintedValid=false;
int vuTarget[2][2]={{0,0},{0,0}},vuPainted[2][2]={{0,0},{0,0}};
uint32_t vuSeen[2]={0,0};
const Rect sweepFields[4]={{240,102,186,32},{240,166,186,32},{240,230,186,32},{240,294,186,32}};
const Rect sweepKeys[12]={{280,536,44,40},{230,396,44,40},{280,396,44,40},{330,396,44,40},
 {230,443,44,40},{280,443,44,40},{330,443,44,40},{230,490,44,40},{280,490,44,40},
 {330,490,44,40},{383,400,46,126},{335,542,94,28}};
bool sineMode=false,sineMiniDirty=false;
bool editorEdited=false,sinePlotKnown=false,sweepPlotKnown=false;
int plotGenerator=0;
struct PlotKey {
 int id,level;
 bool known,off,mute;
 unsigned long params[4];
 bool same(const PlotKey& other) const {
   if(id!=other.id || known!=other.known)return false;
   if(!known)return true;
   if(level!=other.level || off!=other.off || mute!=other.mute)return false;
   for(int i=0;i<4;++i)if(params[i]!=other.params[i])return false;
   return true;
 }
};
PlotKey plotPainted={};bool plotPaintedValid=false;
char miniPainted[7][16]={{0}};
unsigned long sineActual[4]={440,0,61,1};
bool sweepOpen=false,sweepKnown=false,sweepPending=false,sweepPanelDirty=false,sweepMiniDirty=false;
bool sweepReplace[4]={true,true,true,true};
int sweepSelected=0,sweepTouch=-1;
unsigned long sweepActual[4]={20,20000,48000,500},sweepSent[4]={};
char sweepDraft[4][8]={{0}};
uint32_t sweepRequestAt=0;
const char* sweepMessage="";
unsigned sweepFieldDirty=0;
bool insideRect(const Rect& r,int x,int y){return x>=r.x && x<=r.x+r.w && y>=r.y && y<=r.y+r.h;}
int sweepHit(int x,int y) {
 if(insideRect({580,102,110,110},x,y))return 20;
 if(insideRect({600,262,110,92},x,y))return 21;
 if(insideRect({464,400,100,20},x,y))return 23;
 if(!sweepOpen)return -1;
 if(sineMode && insideRect({230,536,44,40},x,y))return 22;
 for(int i=0;i<(sineMode?3:4);++i)if(insideRect(sweepFields[i],x,y))return 12+i;
 for(int i=0;i<12;++i)if(insideRect({sweepKeys[i].x-(i<10?2:0),sweepKeys[i].y-(i<10?2:0),
 sweepKeys[i].w+(i<10?4:0),sweepKeys[i].h+(i<10?4:0)},x,y))return i;
 return -1;
}
void sweepStatus(const char* message){if(strcmp(sweepMessage,message)!=0){sweepMessage=message;sweepFieldDirty|=16;}}
void sweepAction(int action) {
 if(action==23){plotGenerator=2;return;}
 if(action==20 || action==21) {
   if(sweepPending)return;
   sineMode=action==21;plotGenerator=sineMode?1:0;editorEdited=false;
   if(sineMode)for(int i=0;i<3;++i) {
     snprintf(sweepDraft[i],sizeof(sweepDraft[i]),"%d",i==2?(int)sineActual[i]-60:(int)sineActual[i]);
     sweepReplace[i]=true;
   }
   sweepOpen=true;sweepKnown=false;sweepPanelDirty=true;sweepSelected=0;
   sweepRequestAt=millis();sweepStatus("Reading ADAU...");if(sineMode)dueEsp32LinkGetSine();else dueEsp32LinkGetSweep();return;
 }
 if((!sweepKnown && !sineMode) || sweepPending)return;
 if(action>=12 && action<(sineMode?15:16)) {
   plotGenerator=sineMode?1:0;
   sweepFieldDirty|=(1U<<sweepSelected);sweepSelected=action-12;
   sweepReplace[sweepSelected]=true;sweepFieldDirty|=(1U<<sweepSelected);return;
 }
 char* value=sweepDraft[sweepSelected];
 if(action==22 && sineMode && sweepSelected==2) {
   editorEdited=true;
   if(value[0]=='-')memmove(value,value+1,strlen(value));
   else if(strlen(value)<7){memmove(value+1,value,strlen(value)+1);value[0]='-';}
   sweepReplace[2]=false;sweepFieldDirty|=4;sweepStatus("ENTER = save");
 } else if(action>=0 && action<=9) {
   editorEdited=true;
   if(sweepReplace[sweepSelected]){value[0]=0;sweepReplace[sweepSelected]=false;}
   size_t n=strlen(value);if(n<7){value[n]=(char)('0'+action);value[n+1]=0;}
   sweepFieldDirty|=1U<<sweepSelected;sweepStatus("ENTER = save");
 } else if(action==11) {
   editorEdited=true;
   size_t n=strlen(value);if(n)value[n-1]=0;
   sweepReplace[sweepSelected]=false;sweepFieldDirty|=1U<<sweepSelected;sweepStatus("ENTER = save");
 } else if(action==10) {
   if(!genKnown){sweepStatus("ADAU connection lost");return;}
   if(sineMode) {
     for(int i=0;i<3;++i) {
       char* end=nullptr;long n=strtol(sweepDraft[i],&end,10);
       if(end==sweepDraft[i] || *end || n<(i==0?1:i==1?0:-60) || n>(i==0?20000:i==1?359:6)) {
         sweepFieldDirty|=(1U<<sweepSelected)|(1U<<i);sweepSelected=i;
         sweepStatus(i==0?"Range: 1..20000 Hz":i==1?"Phase: 0..359 deg":"Gain: -60..+6 dB");return;
       }
       sweepSent[i]=(unsigned long)(i==2?n+60:n);
     }
     sweepSent[3]=1;
   } else for(int i=0;i<4;++i) {
     unsigned long n=strtoul(sweepDraft[i],nullptr,10);
     if(!sweepDraft[i][0] || n<(i==2?2UL:1UL) || n>(i<2?20000UL:1000000UL)) {
       sweepFieldDirty|=(1U<<sweepSelected)|(1U<<i);sweepSelected=i;
       sweepStatus(i<2?"Range: 1..20000 Hz":i==2?"Steps: 2..1000000":"Cycles: 1..1000000");return;
     }
     sweepSent[i]=n;
   }
   sweepPending=true;sweepRequestAt=millis();sweepStatus("Writing ADAU...");
   if(sineMode)dueEsp32LinkSetSine(sweepSent);else dueEsp32LinkSetSweep(sweepSent);
 }
}
void syncGroupFaders() {
 mixerSetMasterDb((float)genValue[5],currentScreen==MIXER);
 mixerSetAuxFaderDb((float)genValue[6],currentScreen==MIXER);
}
bool genHit(int id,int x,int y) {
 const Rect &r=genControls[id];return x>=r.x && x<=r.x+r.w && y>=r.y && y<=r.y+r.h;
}
void querySettingIfDue() {
 const uint32_t now=millis();
 if(currentScreen==SETING && genPending<0 && !sweepPending && (uint32_t)(now-lastQuery)>=QUERY_MS) {
   lastQuery=now;dueEsp32LinkGetSettingState();
 }
}
void genFlush() {
 if(!genKnown || genPending>=0)return;
 // Przy dlugim ciagu ACK odczyt stanu nie moze byc zaglodzony.
 querySettingIfDue();
 for(int i=0;i<7;++i)if(genWanted[i]!=genValue[i]) {
   genPending=i;genSent=genWanted[i];genSentAt=millis();
   dueEsp32LinkSetGenerator(i,genSent);return;
 }
}
void genTouchLevel(int id,int y) {
 const Rect &r=genControls[id];
 const int top=r.y+16,bottom=r.y+r.h-26;
 if(y<top)y=top;
 if(y>bottom)y=bottom;
 int value=12-((y-top)*53+(bottom-top)/2)/(bottom-top);
 if(genWanted[id]!=value){genWanted[id]=value;genDirty=true;}
 genFlush();
}
void frame(const Rect& r,uint16_t color,int inset=0) {
  int x=r.x+inset,y=r.y+inset,x2=r.x+r.w-inset,y2=r.y+r.h-inset;
  ER5517.Foreground_color_65k(color);
  ER5517.Line_Start_XY(x,y);ER5517.Line_End_XY(x2,y);ER5517.Start_Line();
  ER5517.Line_Start_XY(x2,y);ER5517.Line_End_XY(x2,y2);ER5517.Start_Line();
  ER5517.Line_Start_XY(x2,y2);ER5517.Line_End_XY(x,y2);ER5517.Start_Line();
  ER5517.Line_Start_XY(x,y2);ER5517.Line_End_XY(x,y);ER5517.Start_Line();
}
// Generatory i SUMA/AUX sterowane przez ESP32; VU z ramek SUMVU/AUXVU.
// Wspolrzedne dla LCD 1024x600; wszystkie elementy w prawym gornym panelu.
void diagramLine(int x,int y,int x2,int y2,uint16_t color) {
  ER5517.Foreground_color_65k(color);
  ER5517.Line_Start_XY(x,y);ER5517.Line_End_XY(x2,y2);ER5517.Start_Line();
}
void diagramText(int x,int y,const char* s,uint16_t fg,uint16_t bg) {
  ER5517.Foreground_color_65k(fg);ER5517.Background_color_65k(bg);
  ER5517.Goto_Text_XY(x,y);ER5517.Show_String((char*)s);
}
void diagramFill(const Rect& r,uint16_t color) {
  ER5517.DrawSquare_Fill(r.x,r.y,r.x+r.w,r.y+r.h,color);
}
void diagramLabel(int x,int y,const char* s) {
  const Rect r={x,y,8*(int)strlen(s)+8,20};
  diagramFill(r,0xB6FB);diagramText(x+4,y+2,s,0x0000,0xB6FB);
}
void diagramWire(int x,int y,int x2,int y2) {
  diagramLine(x,y,x2,y2,0xFFE0);
}
void diagramPort(int x,int y,uint16_t color) {
  diagramLine(x-3,y,x,y-3,color);diagramLine(x,y-3,x+3,y,color);
  diagramLine(x+3,y,x,y+3,color);diagramLine(x,y+3,x-3,y,color);
}
// Ramka wewnetrzna: po zdjeciu fokusu przywracamy rzeczywiste tlo,
// takze ecru, zielone, rozowe i zolte, nie czarne na sile.
void controlFocus(const Rect& r,uint16_t bg,int mode) {
  const uint16_t c=mode==2?EDIT:mode==1?FOCUS:bg;
  frame(r,c,1);frame(r,c,2);
}
void buttonText(const Rect& r,int y,const char* label,uint16_t fg,uint16_t bg,bool bold=false) {
  const int x=r.x+(r.w-8*(int)strlen(label))/2;
  diagramText(x,y,label,fg,bg);
  if(bold){diagramText(x+1,y,label,fg,bg);diagramText(x,y+1,label,fg,bg);diagramText(x+1,y+1,label,fg,bg);}
}
uint16_t switchBackground(bool on,bool known) {return !known?UNKNOWN:on?ECRU:BG;}
void diagramSwitch(int x,int y,bool on,bool known) {
  // Zostaje ten sam obszar dotyku oraz port schematu. Kolor tylko z ACK.
  const Rect r={x,y,56,60};
  const uint16_t bg=switchBackground(on,known);
  diagramFill(r,bg);frame(r,TEXT);
  buttonText(r,y+22,known?(on?"ON":"OFF"):"?",bg==BG?TEXT:BG,bg,known && on);
  diagramPort(x+59,y+30,0x001F); // port poza wewnetrzna ramka fokusu
}
int faderHandleY(const Rect& r,int value) {
  const int top=r.y+16,bottom=r.y+r.h-26;
  return top+((12-value)*(bottom-top)+26)/53;
}
// Odtworzenie tylko fragmentu nieruchomej skali spod starego uchwytu.
void faderScale(const Rect& r,int clipTop,int clipBottom) {
  const int axis=r.x+30,top=r.y+6,bottom=r.y+r.h-6;
  const int zero=faderHandleY(r,0);
  int lo=clipTop>top?clipTop:top,hi=clipBottom<bottom?clipBottom:bottom;
  if(lo<=hi)diagramLine(axis,lo,axis,hi,TEXT);
  for(int i=1;i<=4;++i) {
    const int up=zero-i*(zero-top)/5,down=zero+i*(bottom-zero)/5;
    if(up>=clipTop && up<=clipBottom)diagramLine(axis-7,up,axis,up,TEXT);
    if(down>=clipTop && down<=clipBottom)diagramLine(axis-7,down,axis,down,TEXT);
  }
  if(zero>=clipTop && zero<=clipBottom)diagramLine(axis-16,zero,axis+10,zero,TEXT);
}
void faderHandle(const Rect& r,int value,bool known) {
  const int axis=r.x+30,handle=faderHandleY(r,value);
  const uint16_t c=known?TEXT:UNKNOWN;
  frame({axis-22,handle-10,44,20},c);frame({axis-7,handle+10,14,8},c);
}
void faderLabel(const Rect& r,int value,bool known) {
  diagramFill({r.x,r.y+r.h+2,60,16},BG);
  char label[8];
  if(!known)strcpy(label,"?");
  else if(value==-41)strcpy(label,"MUTE");
  else snprintf(label,sizeof(label),"%+ddB",value);
  diagramText(r.x+(60-8*(int)strlen(label))/2,r.y+r.h+3,label,known?FOCUS:UNKNOWN,BG);
}
void diagramFader(const Rect& r,int value,bool known,int oldKey) {
  if(oldKey<0) {
    diagramFill(r,BG);frame(r,TEXT);
    faderScale(r,r.y,r.y+r.h);
  } else {
    const int oldValue=oldKey/8-42;
    const int oldY=faderHandleY(r,oldValue);
    // Stary uchwyt + zakladka, bez naruszania ramki ani sasiedniego VU.
    if(oldY!=faderHandleY(r,value) || ((oldKey&4)!=0)!=known) {
      diagramFill({r.x+8,oldY-10,44,28},BG);
      faderScale(r,oldY-10,oldY+18);
    }
  }
  faderHandle(r,value,known);faderLabel(r,value,known);
}
void diagramVu(int x,int y) {
  // Obrys rysowany raz; aktualizacje zmieniaja tylko wnetrza segmentow.
  const int segments=14,segH=8,gap=3,segW=12,colGap=4;
  const int h=segments*segH+(segments-1)*gap;
  for(int i=0;i<segments;++i) {
    const int top=y+h-i*(segH+gap)-segH;
    for(int channel=0;channel<2;++channel) {
      Rect r={x+channel*(segW+colGap),top,segW,segH};
      diagramFill(r,BG);frame(r,TEXT);
    }
  }
}
void updateSettingVu() {
 for(int group=0;group<2;++group) {
   if((uint32_t)(millis()-vuSeen[group])>600)vuTarget[group][0]=vuTarget[group][1]=0;
   for(int ch=0;ch<2;++ch) {
     const int old=vuPainted[group][ch],now=vuTarget[group][ch];
     if(old==now)continue;
     for(int seg=0;seg<14;++seg)if((seg<old)!=(seg<now)) {
       const int x=950+ch*16,top=(group==0?49:245)+151-seg*11-8;
       const uint16_t color=seg>=12?0xF800:seg>=9?0xFFE0:0x07E0;
       diagramFill({x+1,top+1,10,6},seg<now?color:BG);
     }
     vuPainted[group][ch]=now;
   }
 }
}
void diagramField(int x,int y,uint16_t color,const char* value) {
  // Kolorowe przyciski nastawy i jasne pola liczbowe SigmaStudio.
  diagramFill({x,y+2,10,12},color);frame({x,y+2,10,12},0x4208);
  diagramLine(x+5,y+4,x+5,y+12,TEXT);
  diagramLine(x+3,y+6,x+5,y+4,TEXT);diagramLine(x+5,y+4,x+7,y+6,TEXT);
  diagramFill({x+14,y,80,16},0xFFFC);
  diagramText(x+16,y,value,0x0000,0xFFFC);
}
bool isFader(int i){return i<3 || i>=5;}
void drawGeneratorControls() {
 for(int i=0;i<7;++i) {
   const bool fader=isFader(i);
   // Suwak podaza za operatorem do ACK, bez cofania do starej wartosci
   // po puszczeniu palca. Przelaczniki pokazuja tylko potwierdzony stan DSP.
   const int value=fader && genKnown?genWanted[i]:genValue[i];
   const int mode=focus==COUNT+i?(genEdit && genKnown && fader?2:1):0;
   const int key=(value+42)*8+(genKnown?4:0)+mode;
   const int old=controlPainted[i];
   if(old==key)continue;
   const Rect &r=genControls[i];
   const uint16_t bg=fader?BG:switchBackground(value!=0,genKnown);
   const bool bodyChanged=old<0 || old/4!=key/4;
   if(bodyChanged) {
     if(fader)diagramFader(r,value,genKnown,old);
     else diagramSwitch(r.x,r.y,value!=0,genKnown);
   }
   // Uchwyt nie dochodzi do obwodki; zmiana poziomu nie wymaga jej rysowania.
   if(old<0 || (old&3)!=mode || (!fader && bodyChanged))controlFocus(r,bg,mode);
   controlPainted[i]=key;
 }
 genDirty=false;
}
void drawSweepEditor() {
 if(!sweepOpen)return;
 if(sweepPanelDirty) {
   diagramFill({230,36,204,352},BG);
   diagramLabel(274,46,sineMode?"Sine Gen":"Sweep1");
   diagramFill({230,536,44,40},BG);
   if(sineMode){frame({230,536,44,40},TEXT);diagramText(240,548,"+/-",TEXT,BG);}
   diagramFill({234,74,198,260},BG);frame({234,74,198,260},BORDER);
   const char* names[4]={"Start Freq (Hz)","Stop Freq (Hz)","# Steps","Cycles / Step"};
   const char* sineNames[3]={"Frequency (Hz)","Start phase (deg)","Gain (dB)"};
   for(int i=0;i<(sineMode?3:4);++i)diagramText(240,sweepFields[i].y-20,sineMode?sineNames[i]:names[i],TEXT,BG);
   sweepFieldDirty=31;sweepPanelDirty=false;
   fieldPaintedSelected=-1;memset(fieldPainted,0,sizeof(fieldPainted));statusPaintedValid=false;
 }
 for(int i=0;i<(sineMode?3:4);++i)if(sweepFieldDirty&(1U<<i)) {
   const Rect &r=sweepFields[i];
   const char* value=(sweepKnown || sineMode)?sweepDraft[i]:"...";
   if(fieldPaintedSelected<0 || strcmp(fieldPainted[i],value)!=0) {
     diagramFill(r,BG);frame(r,TEXT);diagramText(r.x+10,r.y+8,value,TEXT,BG);
     controlFocus(r,BG,i==sweepSelected?1:0);
     strcpy(fieldPainted[i],value);
   } else if((i==fieldPaintedSelected)!=(i==sweepSelected))controlFocus(r,BG,i==sweepSelected?1:0);
 }
 fieldPaintedSelected=sweepSelected;
 if((sweepFieldDirty&16) && (!statusPaintedValid || strcmp(statusPainted,sweepMessage)!=0)) {
   diagramFill({234,348,200,36},BG);
   // Pole ma 200 px: maks. 24 znaki na wiersz, bez wyjscia na schemat.
   char line[25];snprintf(line,sizeof(line),"%.24s",sweepMessage);
   diagramText(234,348,line,TEXT,BG);
   if(strlen(sweepMessage)>24)diagramText(234,365,sweepMessage+24,TEXT,BG);
   snprintf(statusPainted,sizeof(statusPainted),"%s",sweepMessage);statusPaintedValid=true;
 }
 sweepFieldDirty=0;
}
void drawMiniField(int index,int x,int y,uint16_t color,const char* value) {
 if(strcmp(miniPainted[index],value)==0)return;
 diagramField(x,y,color,value);
 snprintf(miniPainted[index],sizeof(miniPainted[index]),"%s",value);
}
void drawSineMini() {
 char b[16];snprintf(b,sizeof(b),"%lu Hz",sineActual[0]);drawMiniField(4,605,294,0x4D3F,b);
 snprintf(b,sizeof(b),"%lu deg",sineActual[1]);drawMiniField(5,605,312,0x07E0,b);
 snprintf(b,sizeof(b),"%+d dB",(int)sineActual[2]-60);drawMiniField(6,605,330,0xF800,b);
 sineMiniDirty=false;
}
void drawSweepMini() {
 const char* names[4]={"F0","F1","N","C"};
 for(int i=0;i<4;++i){char b[16];snprintf(b,sizeof(b),"%s %lu",names[i],sweepActual[i]);
   drawMiniField(i,585,134+i*18,0x4D3F,b);}
 sweepMiniDirty=false;
}
// Klawiatura numeryczna edytora Sweep1; wykres na razie pusty.
// Rysowane tylko przy wejsciu na ekran, poza odswiezaniem kontrolek i VU.
void drawSettingKeypadAndPlot() {
  const uint16_t keyFill=BG;
  for(int row=0;row<3;++row)for(int col=0;col<3;++col) {
    const Rect key=sweepKeys[1+row*3+col];
    diagramFill(key,keyFill);frame(key,TEXT);frame(key,TEXT,1);
    char digit[2]={(char)('1'+row*3+col),0};
    diagramText(key.x+18,key.y+12,digit,TEXT,keyFill);
  }
  const Rect zero=sweepKeys[0];
  diagramFill(zero,keyFill);frame(zero,TEXT);frame(zero,TEXT,1);
  diagramText(zero.x+18,zero.y+12,"0",TEXT,keyFill);
  const Rect enter={383,400,46,126};
  diagramFill(enter,keyFill);frame(enter,TEXT);frame(enter,TEXT,1);
  const char* letters[5]={"E","N","T","E","R"};
  for(int i=0;i<5;++i)diagramText(402,414+i*19,letters[i],TEXT,keyFill);

  const Rect back=sweepKeys[11];
  diagramFill(back,keyFill);frame(back,TEXT);frame(back,TEXT,1);
  diagramLine(360,556,402,556,TEXT);diagramLine(360,556,370,550,TEXT);
  diagramLine(360,556,370,562,TEXT);

  ER5517.Background_color_65k(BG);ER5517.Foreground_color_65k(TEXT);
}

// Static SETTINGS preview, not an FFT or measured acoustic response.
int plotX(unsigned long hz) {
 if(hz<20)hz=20;
 if(hz>20000)hz=20000;
 return 502+(int)lround(log10((double)hz/20.0)*154.0);
}
int plotY(int db) {
 if(db>18)db=18;
 if(db< -40)db=-40;
 return 469+(18-db)*79/58;
}
void drawSettingPlot() {
 const int id=plotGenerator;
 const bool known=genKnown && (id==0?sweepPlotKnown:id==1?sinePlotKnown:true);
 const bool off=id==0?genValue[3]==0:id==2?genValue[4]==0:false;
 const bool mute=genValue[id]==-41;
 const int level=genValue[id]+(id==1?(int)sineActual[2]-60:0);
 // Porownanie wartosci zamiast formatowania tekstu przy kazdym loop().
 PlotKey key={id,level,known,off,mute,{0,0,0,0}};
 if(known && id==0)for(int i=0;i<4;++i)key.params[i]=sweepActual[i];
 else if(known && id==1)for(int i=0;i<3;++i)key.params[i]=sineActual[i];
 if(plotPaintedValid && plotPainted.same(key))return;
 plotPainted=key;plotPaintedValid=true;
 diagramFill({457,435,526,148},BG);
 const char* title=id==0?"Sweep-er":id==1?"Sine Gen":"White Noise";
 const char* state=!known?"UNCONFIRMED":off?"OFF":mute?"MUTE":"";
 char text[100];
 if(!known)snprintf(text,sizeof(text),"%s  %s - %s",title,state,id==2?"waiting for ADAU":"tap generator icon");
 else if(id==1)snprintf(text,sizeof(text),"%s  %lu Hz  %+d dB  %s",title,sineActual[0],level,state);
 else if(id==0)snprintf(text,sizeof(text),"%s  %lu -> %lu Hz  %+d dB  %s",title,sweepActual[0],sweepActual[1],level,state);
 else snprintf(text,sizeof(text),"%s  %+d dB  %s",title,level,state);
 if(known && mute)snprintf(text,sizeof(text),"%s  %s",title,off?"OFF / MUTE":"MUTE");
 diagramText(466,438,text,TEXT,BG);
 const bool active=known && !off && !mute;
 const uint16_t trace=active?0xFFE0:0x8C51;
 const int y=plotY(level),bottom=548;
 // Filled regions show nominal gain, not the spectrum of a captured signal.
 if(known && id!=1) {
   int x1=id==0?plotX(sweepActual[0]):502;
   int x2=id==0?plotX(sweepActual[1]):964;
   if(x2<x1){int t=x1;x1=x2;x2=t;}
   if(active)diagramFill({x1,y,x2-x1,bottom-y},0x3208);
 }
 const int ticks[4]={18,0,-20,-40};
 for(int i=0;i<4;++i) {
   int yy=plotY(ticks[i]);diagramLine(502,yy,964,yy,i==1?0xAD55:0x528A);
   char label[8];snprintf(label,sizeof(label),"%d",ticks[i]);diagramText(470,yy-7,label,TEXT,BG);
 }
 const unsigned long hz[10]={20,50,100,200,500,1000,2000,5000,10000,20000};
 const char* labels[10]={"20","50","100","200","500","1k","2k","5k","10k","20k"};
 for(int i=0;i<10;++i) {
   int x=plotX(hz[i]);diagramLine(x,469,x,548,0x528A);
   diagramText(x-4*(int)strlen(labels[i]),551,labels[i],TEXT,BG);
 }
 diagramLine(502,469,502,548,TEXT);diagramLine(502,548,964,548,TEXT);
 diagramText(492,451,"dB",TEXT,BG);diagramText(960,567,"Hz",TEXT,BG);
 if(known) {
   if(id==1) {
     int x=plotX(sineActual[0]);diagramLine(x,bottom,x,y,trace);
     diagramFill({x-3,y-3,6,6},trace);
     snprintf(text,sizeof(text),"Start: %lu deg | Gain: %+ld dB | Settings",sineActual[1],(long)sineActual[2]-60);
   } else if(id==0) {
     int x1=plotX(sweepActual[0]),x2=plotX(sweepActual[1]);
     diagramLine(x1,bottom,x1,y,trace);diagramLine(x2,bottom,x2,y,trace);diagramLine(x1,y,x2,y,trace);
     if(x1!=x2){int dir=x2>x1?1:-1;int mid=(x1+x2)/2;diagramLine(mid-dir*5,y-4,mid,y,trace);diagramLine(mid-dir*5,y+4,mid,y,trace);}
     snprintf(text,sizeof(text),"Steps: %lu | Cycles/Step: %lu",sweepActual[2],sweepActual[3]);
   } else {
     diagramLine(502,y,964,y,trace);strcpy(text,"Nominal level | Settings, not measurement");
   }
   diagramText(502,567,text,TEXT,BG);
   // Edge markers flag values outside the displayed axis range.
   if(!mute && level< -40){diagramLine(956,542,960,548,trace);diagramLine(960,548,964,542,trace);}
   if((id==1 && sineActual[0]<20) || (id==0 && (sweepActual[0]<20 || sweepActual[1]<20))) {
     diagramLine(508,480,502,484,trace);diagramLine(502,484,508,488,trace);
   }
 } else diagramText(502,567,"Settings preview - no measurement",TEXT,BG);
}

void drawGeneratorDiagram() {
  // Najpierw przewody; ramki i moduly przykrywaja przewod pod soba.
  diagramWire(552,160,788,160);diagramWire(788,160,788,229);diagramWire(788,229,802,229);
  diagramWire(520,298,596,298);diagramWire(596,298,596,237);diagramWire(596,237,802,237);
  diagramWire(710,306,788,306);diagramWire(788,306,788,245);diagramWire(788,245,802,245);
  diagramWire(852,237,862,237);diagramWire(862,160,862,306);
  diagramWire(862,160,950,160);diagramWire(862,306,950,306);


  diagramLabel(582,102,"Sweep-er");
  diagramFill({580,128,110,84},TEXT);frame({580,128,110,84},0xAD55);
  drawMiniField(0,585,134,0x4D3F,"F0 ?");
  drawMiniField(1,585,152,0x4D3F,"F1 ?");
  drawMiniField(2,585,170,0x4D3F,"N ?");
  drawMiniField(3,585,188,0x4D3F,"C ?");
  diagramPort(580,160,0x07E0);diagramPort(690,160,0x001F);

  diagramLabel(606,262,"Sine Gen");
  diagramFill({600,288,110,66},TEXT);frame({600,288,110,66},0xAD55);
  drawMiniField(4,605,294,0x4D3F,"? Hz");
  drawMiniField(5,605,312,0x07E0,"? deg");
  drawMiniField(6,605,330,0xF800,"? dB");
  diagramPort(710,306,0x001F);
  diagramLabel(464,400,"Noise Gen");
  drawGeneratorControls();

  diagramFill({802,216,50,42},TEXT);frame({802,216,50,42},0xAD55);
  // Ikona sumatora: sigma narysowana liniami (bez zaleznosci od fontu).
  diagramLine(835,226,818,226,0x001F);diagramLine(818,226,827,237,0x001F);
  diagramLine(827,237,818,248,0x001F);diagramLine(818,248,835,248,0x001F);
  diagramLine(835,226,835,230,0x001F);diagramLine(835,244,835,248,0x001F);
  diagramPort(802,229,0x07E0);diagramPort(802,237,0x07E0);diagramPort(802,245,0x07E0);
  diagramPort(852,237,0x001F);
  diagramLabel(822,124,"MAIN");diagramLabel(830,331,"AUX");

  diagramVu(950,49);diagramVu(950,245);
  // Przywroc tlo tekstu dla pozostalych elementow ekranu.
  ER5517.Background_color_65k(BG);ER5517.Foreground_color_65k(TEXT);
}

bool hit(int b,uint16_t x,uint16_t y) {
  const Rect& r=buttons[b];return x>=r.x && x<=r.x+r.w && y>=r.y && y<=r.y+r.h;
}
uint16_t settingButtonBackground(int b,bool active,bool known) {
 if(!known)return UNKNOWN;
 if(b==LIMIT)return active?LIMIT_ON:LIMIT_OFF;
 if(b==EQ)return active?GREEN:BG;
 if(b==MIC_IN || b==MIC_OUT)return active?ECRU:BG;
 return BG;
}
void drawButtons() {
  lastEq=mixerGetSumEq20On();lastLimiter=mixerGetSumLimiterOn();
  for(int b=0;b<COUNT;++b) {
    const Rect& r=buttons[b];
    const bool known=b==MIX || (ready && ((b!=MIC_IN && b!=MIC_OUT) || micKnown));
    const bool active=known && ((b==MIC_IN && micInside) || (b==MIC_OUT && !micInside) ||
                                (b==EQ && lastEq) || (b==LIMIT && lastLimiter));
    const uint16_t bg=settingButtonBackground(b,active,known),fg=bg==BG?TEXT:BG;
    const int key=(active?1:0)+(focus==b?2:0)+(known?4:0);
    const int old=buttonPainted[b];
    if(old==key)continue;
    if(old<0 || (old^key)!=2) {
      diagramFill(r,bg);frame(r,TEXT);
      if(b==MIX)buttonText(r,r.y+12,"Mixer",fg,bg);
      else if(b==MIC_IN)buttonText(r,r.y+12,known?"Mic Balanced":"Mic Balanced ?",fg,bg,active);
      else if(b==MIC_OUT)buttonText(r,r.y+12,known?"Mic Unbalanced":"Mic Unbalanced ?",fg,bg,active);
      else if(b==EQ)buttonText(r,r.y+12,known?(lastEq?"EQ20  ON":"EQ20  OFF"):"EQ20  ?",fg,bg,known);
      else {buttonText(r,r.y+4,"Main Limiter",fg,bg,active);buttonText(r,r.y+22,known?(lastLimiter?"ON":"OFF"):"?",fg,bg,active);}
    }
    controlFocus(r,bg,focus==b?1:0);buttonPainted[b]=key;
  }
  dirty=false;
}
void activate(int b,LimiterHold::Result action) {
  if(action==LimiterHold::NONE)return;
  if(b>=COUNT) {
    if(action!=LimiterHold::CLICK || !genKnown)return;
    int id=b-COUNT;
    if(id<3)plotGenerator=id;else if(id==3)plotGenerator=0;else if(id==4)plotGenerator=2;
    if((id<3 || id>=5)){genEdit=!genEdit;genDirty=true;}
    else {genWanted[id]=!genWanted[id];genFlush();}
    return;
  }
  if(b==MIX) {if(action==LimiterHold::CLICK)pendingScreen=MIXER;return;}
  if(b==EQ && action==LimiterHold::HOLD) {pendingScreen=EQ20;return;}
  if(b==LIMIT && action==LimiterHold::HOLD) {pendingScreen=SCREEN_LIMITER_SUM;return;}
  if(action!=LimiterHold::CLICK || !ready)return;
  if(b==MIC_IN || b==MIC_OUT) {
    // Stan zmienia dopiero potwierdzenie z odczytu DSP.
    if(micInside!=(b==MIC_IN))dueEsp32LinkSendMixerMicInside(b==MIC_IN);
  } else if(b==EQ) {
    // Ten sam parametr 'off' i komenda co SUMA PRE/POST w Mixer.
    dueEsp32LinkSendSumEq20PrePost(mixerGetSumEq20On());
  } else if(b==LIMIT) {
    dueEsp32LinkSendSumLimiter(!mixerGetSumLimiterOn());
  }
}
}
void settingReceiveState(bool inside,bool eqOff,bool limiterOn) {
  const bool eqChanged=mixerGetSumEq20On()==eqOff;
  const bool limChanged=mixerGetSumLimiterOn()!=limiterOn;
  dirty=dirty || !ready || !micKnown || micInside!=inside || eqChanged || limChanged;
  micInside=inside;micKnown=true;ready=true;stateSeenAt=millis();
  mixerSetSumEq20PrePostState(eqOff,eqChanged && currentScreen==MIXER);
  mixerSetSumLimiterState(limiterOn,limChanged && currentScreen==MIXER);
}
void settingReceiveGenerators(const int values[7]) {
 for(int i=0;i<7;++i)if((i<3 || i>=5)?(values[i]<-41 || values[i]>12):(values[i]<0 || values[i]>1))return;
 genSeenAt=millis();
 for(int i=0;i<7;++i) {
   const bool keepWanted=genKnown && (genPending==i || genWanted[i]!=genValue[i]);
   if(!genKnown || genValue[i]!=values[i])genDirty=true;
   if(genPending!=i)genValue[i]=values[i];
   if(!keepWanted)genWanted[i]=values[i];
 }
 if(!genKnown)genDirty=true;
 genKnown=true;
 syncGroupFaders();
}
void settingGeneratorAck(int id,int value) {
 if(id!=genPending || value!=genSent)return;
 genValue[id]=value;genPending=-1;genSeenAt=millis();genDirty=true;
 if(id>=5)syncGroupFaders();
 genFlush();
}
void settingGeneratorsUnavailable() {
 if(genKnown || genEdit)genDirty=true;
 genKnown=false;genPending=-1;genTouch=-1;genEdit=false;
 for(int i=0;i<7;++i)genWanted[i]=genValue[i];
}
void settingStateUnavailable() {if(sweepOpen)settingSweepError();settingGeneratorsUnavailable();dirty=dirty || ready || micKnown;ready=false;micKnown=false;}
void settingReceiveVu(bool aux,float left,float right) {
 if(!isfinite(left) || !isfinite(right))return;
 const int group=aux?1:0;float v[2]={left,right};
 for(int ch=0;ch<2;++ch) {
   if(v[ch]<0)v[ch]=0;
   if(v[ch]>1)v[ch]=1;
   vuTarget[group][ch]=(int)(v[ch]*14.0f+0.999f);
 }
 vuSeen[group]=millis();
}
void settingReceiveSweep(const unsigned long v[4],bool ack) {
 if(!sweepOpen || sineMode)return;
 for(int i=0;i<4;++i)if(v[i]<(i==2?2UL:1UL) || v[i]>(i<2?20000UL:1000000UL))return;
 if(ack) {
   if(!sweepPending)return;
   for(int i=0;i<4;++i)if(v[i]!=sweepSent[i]){settingSweepError();return;}
 } else if(sweepPending || sweepKnown)return;
 for(int i=0;i<4;++i) {
   sweepActual[i]=v[i];snprintf(sweepDraft[i],sizeof(sweepDraft[i]),"%lu",v[i]);sweepReplace[i]=true;
 }
 sweepPlotKnown=true;editorEdited=false;
 sweepKnown=true;sweepPending=false;sweepFieldDirty=31;sweepMiniDirty=true;
 sweepStatus(ack?"Write confirmed":"Select field and type");
}
void settingReceiveSine(const unsigned long v[4],bool ack) {
 if(!sweepOpen || !sineMode || v[0]<1 || v[0]>20000 || v[1]>359 || v[2]>66 || v[3]!=1)return;
 if(ack) {
   if(!sweepPending)return;
   for(int i=0;i<4;++i)if(v[i]!=sweepSent[i]){settingSweepError();return;}
 } else if(sweepPending || sweepKnown)return;
 const bool keepDraft=!ack && editorEdited;
 for(int i=0;i<3;++i)sineActual[i]=v[i];
 sinePlotKnown=true;sineMiniDirty=true;
 if(keepDraft){sweepKnown=true;sweepStatus("Draft - ENTER to apply");return;}
 for(int i=0;i<3;++i) {
   sineActual[i]=v[i];snprintf(sweepDraft[i],sizeof(sweepDraft[i]),"%d",i==2?(int)v[i]-60:(int)v[i]);sweepReplace[i]=true;
 }
 editorEdited=false;
 sweepKnown=true;sweepPending=false;sweepFieldDirty=31;sineMiniDirty=true;
 sweepStatus(ack?"Write accepted":"Select field and type");
}
void settingSineError(){if(sineMode)settingSweepError();}
void settingSineReadError(const char* reason) {
 if(!sineMode)return;
 settingSweepError();
 if(strcmp(reason,"PHASE")==0)sweepStatus("Phase read: edit + ENTER");
 else if(strcmp(reason,"GAIN")==0)sweepStatus("Gain read: edit + ENTER");
 else if(strcmp(reason,"FREQ")==0)sweepStatus("Freq read: edit + ENTER");
 else if(strcmp(reason,"MODE")==0)sweepStatus("ADAU: Mixer mode needed");
 else if(strcmp(reason,"WRITE")==0)sweepStatus("Write failed. Retry ENTER");
 else sweepStatus("Read failed. Edit + ENTER");
}
void settingSweepRemoteError(){if(!sineMode)settingSweepError();}
void settingSweepError() {
 if(sineMode)sinePlotKnown=false;else sweepPlotKnown=false;
 sweepPending=false;sweepKnown=false;
 if(sweepOpen){sweepFieldDirty=31;sweepStatus(sineMode?"Read/write error. Retry":"Error. Tap Sweep-er");}
}
void drawSetingScreen() {
 sineMode=false;sineMiniDirty=false;editorEdited=false;
 sinePlotKnown=false;sweepPlotKnown=false;plotGenerator=0;plotPaintedValid=false;
 memset(miniPainted,0,sizeof(miniPainted));
 sweepOpen=false;sweepKnown=false;sweepPending=false;sweepTouch=-1;sweepPanelDirty=false;sweepMiniDirty=false;
 for(int i=0;i<7;++i)controlPainted[i]=-1;
 for(int i=0;i<COUNT;++i)buttonPainted[i]=-1;
 for(int g=0;g<2;++g)for(int c=0;c<2;++c)vuPainted[g][c]=0;

  focus=MIX;touchButton=-1;pendingScreen=-1;touchHold.reset();joyHold.reset();
  touchDown=guiTouchIsDown();waitRelease=touchDown;
  joyWaitRelease=(digitalRead(JOY_SW)==LOW);
  ready=false;micKnown=false;settingGeneratorsUnavailable();
  dirty=true;genDirty=true; // Nowy ekran: cache pikseli niewazny, stan DSP wymaga odczytu.
  ER5517.DrawSquare_Fill(0,0,1023,599,BG);
  for(unsigned i=0;i<sizeof(panels)/sizeof(panels[0]);++i)frame(panels[i],BORDER);
  drawGeneratorDiagram();
  drawSettingKeypadAndPlot();
  drawSettingPlot();
  drawButtons();updateSettingVu();lastQuery=millis();dueEsp32LinkGetSettingState();
}
void updateSetingScreen() {
  // Zmiana ekranu po aktualizacji globalnego stanu palca przez petle glowna.
  if(pendingScreen>=0){ScreenID next=(ScreenID)pendingScreen;pendingScreen=-1;setScreen(next);return;}
  if(lastEq!=mixerGetSumEq20On() || lastLimiter!=mixerGetSumLimiterOn())dirty=true;
  const uint32_t now=millis();
  if(ready && (uint32_t)(now-stateSeenAt)>STATE_TIMEOUT_MS){ready=false;micKnown=false;dirty=true;}
  if((genPending>=0 && (uint32_t)(now-genSentAt)>800) ||
     (genKnown && (uint32_t)(now-genSeenAt)>STATE_TIMEOUT_MS))settingGeneratorsUnavailable();
  if(sweepOpen && (!sweepKnown || sweepPending) && (uint32_t)(millis()-sweepRequestAt)>1500) {
    if(sweepPending || strcmp(sweepMessage,"Reading ADAU...")==0)settingSweepError();
  }
  if(sweepOpen && (sweepPanelDirty || sweepFieldDirty))drawSweepEditor();
  if(sweepMiniDirty)drawSweepMini();
  if(sineMiniDirty)drawSineMini();
  if(dirty)drawButtons();
  if(genDirty)drawGeneratorControls();
  updateSettingVu();
  drawSettingPlot();
  // Nie zatrzymujemy odczytow na czas trzymania suwaka (np. 5 sekund).
  // Zapytanie tylko poza oczekiwaniem na ACK zapisu.
  querySettingIfDue();
}
bool settingTouchUpdate() {
  GT9271TouchPoint p;
  GT9271TouchEvent event=readTouchGT9271Event(p);
  if(event==GT9271_CONTACT) {
    touchX=p.x;touchY=p.y;
    if(!touchDown && !waitRelease) {
      touchButton=-1;genTouch=-1;sweepTouch=sweepHit(p.x,p.y);
      if(genEdit){genEdit=false;genDirty=true;}
      if(sweepTouch<0) {
        for(int i=0;i<7;++i)if(genHit(i,p.x,p.y)) {
          if(genKnown)genTouch=i;
          if(i<3)plotGenerator=i;else if(i==3)plotGenerator=0;else if(i==4)plotGenerator=2;
          if(focus!=COUNT+i){focus=COUNT+i;genDirty=true;dirty=true;}break;
        }
        for(int b=0;b<COUNT;++b)if(hit(b,p.x,p.y)) {
          touchButton=b;if(focus!=b){focus=b;dirty=true;genDirty=true;}break;
        }
      }
    }
    touchDown=true;
  } else if(event==GT9271_RELEASE)touchDown=false;
  if(waitRelease){if(event==GT9271_RELEASE)waitRelease=false;return touchDown;}
  if(sweepTouch>=0 && event==GT9271_RELEASE) {
    int action=sweepTouch;sweepTouch=-1;
    if(sweepHit(touchX,touchY)==action)sweepAction(action);
  }
  if(genTouch>=0) {
    const int id=genTouch;
    if(genKnown && (id<3 || id>=5) && event==GT9271_CONTACT)genTouchLevel(id,touchY);
    if(event==GT9271_RELEASE) {
      if(genKnown && (id==3 || id==4) && genHit(id,touchX,touchY)) {
        genWanted[id]=!genWanted[id];genFlush();
      }
      genTouch=-1;genDirty=true;
    }
  }
  if(touchButton>=0) {
    const int b=touchButton;
    LimiterHold::Result r=touchHold.update(touchDown,hit(b,touchX,touchY),millis());
    if(!touchDown)touchButton=-1;
    activate(b,r);
  }
  return touchDown;
}
static int settingNextFocus(int current,Direction direction) {
 // Mapa analogiczna do Mixera: lewa kolumna, przelaczniki generatorow,
 // suwaki generatorow i MAIN/AUX. Nie skaczemy w przeciwnym kierunku
 // tylko dlatego, ze sasiad ma kilka pikseli przesuniety srodek.
 enum { SWEEP_GAIN=COUNT, SINE_GAIN, NOISE_GAIN, SWEEP_ON, NOISE_ON, MAIN_GAIN, AUX_GAIN };
 // UP, DOWN, LEFT, RIGHT. Brak sasiada = pozostanie na miejscu.
 static const uint8_t next[COUNT+7][4]={
  {MIX, MIC_IN, MIX, SWEEP_GAIN},
  {MIX, MIC_OUT, MIC_IN, SWEEP_ON},
  {MIC_IN, EQ, MIC_OUT, SWEEP_ON},
  {MIC_OUT, LIMIT, EQ, NOISE_ON},
  {EQ, LIMIT, LIMIT, NOISE_ON},
  {SWEEP_GAIN, SINE_GAIN, SWEEP_ON, MAIN_GAIN},
  {SWEEP_GAIN, SINE_GAIN, NOISE_GAIN, AUX_GAIN},
  {SWEEP_ON, NOISE_GAIN, NOISE_ON, SINE_GAIN},
  {SWEEP_ON, NOISE_ON, MIC_IN, SWEEP_GAIN},
  {SWEEP_ON, NOISE_ON, MIC_OUT, NOISE_GAIN},
  {MAIN_GAIN, AUX_GAIN, SWEEP_GAIN, MAIN_GAIN},
  {MAIN_GAIN, AUX_GAIN, SINE_GAIN, AUX_GAIN}
 };
 if(current<0 || current>=COUNT+7)return MIX;
 int col=direction==UP?0:direction==DOWN?1:direction==LEFT?2:direction==RIGHT?3:-1;
 return col<0?current:next[current][col];
}
void handleSetingScreen() {
  if(currentScreen!=SETING)return;
  bool down=digitalRead(JOY_SW)==LOW;
  if(joyWaitRelease){if(!down)joyWaitRelease=false;return;}
  if(touchDown){joyHold.reset();joyWaitRelease=down;return;}
  activate(focus,joyHold.update(down,true,millis()));
  if(currentScreen!=SETING || pendingScreen>=0 || down || touchDown)return;
  Direction d=readJoystick();int old=focus;
  if(genEdit && genKnown && focus>=COUNT && focus<COUNT+7 && focus!=COUNT+3 && focus!=COUNT+4) {
    int id=focus-COUNT,delta=(d==UP || d==RIGHT)?1:(d==DOWN || d==LEFT)?-1:0;
    int v=genWanted[id]+delta;
    if(v>=-41 && v<=12 && delta){genWanted[id]=v;genDirty=true;genFlush();}
    return;
  }
  focus=settingNextFocus(focus,d);
  if(focus!=old){dirty=true;genDirty=true;}
}
