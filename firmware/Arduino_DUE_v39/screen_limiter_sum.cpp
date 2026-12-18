#include <Arduino.h>
#include <LCD.h>
#include <stdio.h>
#include <math.h>
#include "screen_limiter_sum.h"
#include "limiter_bt_ui_model.h"
#include "bt_limiter_curve.h"
#include "screens.h"
#include "joystick.h"
#include "screen_mikser.h"
#include "due_esp32_link.h"
extern ER5517Basic ER5517;
namespace {
const uint16_t BG=0x0000,FG=0xFFFF,FOCUS=0x7D7C,EDIT=0xFFE0;
bool scalarReady=false,scalarPending=false,curveReady=false,curvePending=false;
float packedCurveGain=0;
float limiterVu=0;uint32_t limiterVuAt=0;int paintedLimiterVu=-1;
uint8_t memoryMask=0;int activeMemory=0,flashMemory=0;uint32_t flashUntil=0;
bool memoryPending=false;int pendingMemory=0;bool pendingMemorySave=false;uint32_t memoryAt=0;
int touchMemory=0,joyMemory=0,pendingTouchLoad=0;bool touchMemorySaved=false,joyMemorySaved=false;
uint32_t touchMemoryAt=0,joyMemoryAt=0,touchLoadAt=0;
float faderGrabOffset=0,lastSentFaderDb=1000;bool faderReleasePending=false;uint32_t faderReleaseAt=0;
char headerShown[24]="";
void text(int x,int y,const char* s,uint16_t c);
uint8_t dspWriting=0;uint32_t dspGreenUntil[8]={0};
void dspLabel(int i){int x=12+(i%4)*184,y=280+(i/4)*134;bool green=(dspWriting&(1U<<i))||(dspGreenUntil[i]&&(int32_t)(dspGreenUntil[i]-millis())>0);text(x+132,y+8,"DSP",green?0x03E0:0x7BEF);}
void dspStart(uint8_t mask){dspWriting|=mask;for(int i=0;i<8;i++)if(mask&(1U<<i)){dspGreenUntil[i]=0;if(currentScreen==SCREEN_LIMITER_SUM)dspLabel(i);}}
void dspFinish(uint8_t mask,bool ok){mask&=dspWriting;dspWriting&=~mask;for(int i=0;i<8;i++)if(mask&(1U<<i)){dspGreenUntil[i]=ok?millis()+400:0;if(currentScreen==SCREEN_LIMITER_SUM)dspLabel(i);}}
void memoryButton(int slot);void memoryAction(bool save,int slot);void memoryTimers();
const int FADER_TOP=132,FADER_BOTTOM=492,FADER_AXIS=798,FADER_HANDLE_H=18;
int faderHandleY(float db){return FADER_BOTTOM-FADER_HANDLE_H-(int)roundf((LimiterBtUi::clamp(db,-40,12)+40)/52.0f*(FADER_BOTTOM-FADER_TOP-FADER_HANDLE_H));}
float faderDbAt(float center){return LimiterBtUi::clamp(-40+(FADER_BOTTOM-FADER_HANDLE_H/2-center)*52.0f/(FADER_BOTTOM-FADER_TOP-FADER_HANDLE_H),-40,12);}
bool faderHit(int x,int y){return x>=750&&x<844&&y>=114&&y<=513;}

uint32_t scalarAt=0;
char scalarStatus[60]="Odczyt DSP...";
bool waitTouch=true,waitJoy=true,touchWas=false,edit=false,drag=false;
int repeatId=0,repeatSign=0;uint32_t repeatStart=0,repeatLast=0;
int previewIndex=-1;float previewValues[8];bool previewSent=false,repeatReleasePending=false;
uint32_t repeatReleaseAt=0;
void finishParameter();void cancelParameter();
int focus=0; // 0 Mikser, 1 ON/OFF, 2 reset podgladu, 3..10 parametry, 11 suwak
float values[8]={-1,100,1,1,0,1,5,60};
float vu[2][2]={{0,0},{0,0}};
int paintedVu[2][2]={{-1,-1},{-1,-1}};
bool paintedLive[2]={false,false};
uint32_t vuAt[2]={0,0},lastDraw=0,lastSend=0;
float lastDb=1000;bool lastOn=false,vuDirty=true;
const char* names[8]={"Threshold","Ratio","Expander","Knee","Input Gain","Attack","Hold","Release"};
void fill(int x,int y,int w,int h,uint16_t c){ER5517.DrawSquare_Fill(x,y,x+w-1,y+h-1,c);dueEsp32LinkCaptureRx();}
void frame(int x,int y,int w,int h,uint16_t c){fill(x,y,w,2,c);fill(x,y+h-2,w,2,c);fill(x,y+2,2,h-4,c);fill(x+w-2,y+2,2,h-4,c);}
void text(int x,int y,const char* s,uint16_t c=FG){ER5517.Foreground_color_65k(c);ER5517.Background_color_65k(BG);ER5517.Goto_Text_XY(x,y);ER5517.Show_String((char*)s);dueEsp32LinkCaptureRx();}
void line(int x,int y,int x2,int y2,uint16_t c){ER5517.Foreground_color_65k(c);ER5517.Line_Start_XY(x,y);ER5517.Line_End_XY(x2,y2);ER5517.Start_Line();dueEsp32LinkCaptureRx();}
uint16_t color(int id){return focus==id?(edit?EDIT:FOCUS):FG;}
void title(){
 uint16_t bg=mixerGetSumLimiterOn()?0xBF57:BG;
 fill(206,14,190,42,bg);
 bool error=strncmp(headerShown,"Blad:",5)==0;
 ER5517.Foreground_color_65k(error?0xF800:(bg==BG?FG:BG));ER5517.Background_color_65k(bg);
 if(error)ER5517.Font_Select_8x16_16x16();
 ER5517.Goto_Text_XY(error?214:238,error?27:23);ER5517.Show_String(headerShown);
 if(error)ER5517.Font_Select_12x24_24x24();dueEsp32LinkCaptureRx();
}
void top(){
 frame(12,12,184,46,color(0));text(66,23,"Mikser");
 frame(204,12,194,46,FG);title();
 frame(406,12,150,46,color(1));text(460,23,mixerGetSumLimiterOn()?"ON":"OFF");
 frame(564,12,216,46,color(2));text(581,23,"Odczytaj DSP");
 frame(788,12,224,46,color(12));text(870,23,"Reset");
}
void cardValue(int i){
 int x=12+(i%4)*184,y=280+(i/4)*134;char b[32];
 float shown=(previewIndex==i||(previewIndex==5&&i==6))?previewValues[i]:values[i];
 if((i>=4 && !scalarReady)||(i<4 && !curveReady))snprintf(b,sizeof(b),"--");
 else if(i==1||i==2)snprintf(b,sizeof(b),"%.1f:1",shown);
 else if(i==0||i==4)snprintf(b,sizeof(b),"%+.1f dB",shown);
 else if(i>=5)snprintf(b,sizeof(b),"%.0f ms",shown);
 else snprintf(b,sizeof(b),"%.0f",shown);
 fill(x+5,y+37,166,29,BG);text(x+14,y+39,b,focus==i+3?FOCUS:FG);
}
void card(int i){
 int x=12+(i%4)*184,y=280+(i/4)*134;
 frame(x,y,176,126,color(i+3));text(x+8,y+8,names[i]);
 dspLabel(i);cardValue(i);
 frame(x+8,y+78,72,40,FG);text(x+37,y+86,"-");
 frame(x+96,y+78,72,40,FG);text(x+125,y+86,"+");
}
void focusElement(int id){
 if(id==0)frame(12,12,184,46,color(0));
 else if(id==1)frame(406,12,150,46,color(1));
 else if(id==2)frame(564,12,216,46,color(2));
 else if(id>=3&&id<=10){int i=id-3;frame(12+(i%4)*184,280+(i/4)*134,176,126,color(id));cardValue(i);}
 else if(id==11)frame(756,72,84,464,color(11));
 else if(id==12)frame(788,12,224,46,color(12));
 else if(id>=13&&id<=19)memoryButton(id-12);
}
void refreshFocus(int old){focusElement(old);if(old!=focus)focusElement(focus);}
void chooseFocus(int next,bool editing=false){
 int old=focus;bool oldEdit=edit;focus=next;edit=editing;
 if(old!=focus || oldEdit!=edit)refreshFocus(old);
}
void onValue(){fill(450,23,72,24,BG);text(460,23,mixerGetSumLimiterOn()?"ON":"OFF");title();}
// Illustrative response to a fixed test step, never a live audio/GR readback.
// Logarithmic time proportions keep all three stages legible.
struct TimingLayout {int attack,hold,release;};
TimingLayout timingLayout(){
 double a=log1p(values[5]),h=log1p(values[6]),r=log1p(values[7]),total=a+h+r;
 TimingLayout q={48+(int)round(84*a/total),40+(int)round(84*h/total),0};
 q.release=236-q.attack-q.hold;return q;
}
double responseMin=-135,responseMax=30;
int responseY(double db){return 227-(int)round((LimiterBtUi::clamp(db,responseMin,responseMax)-responseMin)*115/(responseMax-responseMin));}
void responseTransition(int x1,int x2,double from,double to,uint16_t c){
 int py=responseY(from);
 for(int x=x1+1;x<=x2;x++){
  double t=(double)(x-x1)/(x2-x1);
  // Normalized easing illustrates convergence, without implying exact DSP timing.
  double easing=(1-exp(-3*t))/(1-exp(-3.0));
  int y=responseY(from+(to-from)*easing);line(x-1,py,x,y,c);py=y;
 }
}
void reduction(){
 const uint16_t INPUT_COLOR=0x841F,OUTPUT_COLOR=0xF800,GUIDE=0x630C;
 fill(390,74,346,188,BG);frame(388,72,350,192,FG);
 ER5517.Font_Select_8x16_16x16();
 text(430,78,"Przykladowa odpowiedz");
 text(415,96,"IN",INPUT_COLOR);text(461,96,"OUT",OUTPUT_COLOR);text(652,96,"Prog",GUIDE);
 if(!scalarReady || !curveReady){text(445,161,"Odczyt ustawien DSP");ER5517.Font_Select_12x24_24x24();return;}
 BtLimiterCurve::Params p={values[0],values[1],values[2],values[3]};
 if(!BtLimiterCurve::valid(p)||values[5]<1||values[6]<1||values[7]<1){text(453,161,"Brak poprawnych danych");ER5517.Font_Select_12x24_24x24();return;}
 TimingLayout q=timingLayout();BtLimiterCurve::Curve curve(p);
 const int rise=440,attackEnd=rise+q.attack,fall=attackEnd+22,holdEnd=fall+q.hold,releaseEnd=holdEnd+q.release;
 double low=-42+values[4],high=6+values[4];
 double lowGain=curve.y(low)-low+packedCurveGain,highGain=curve.y(high)-high+packedCurveGain;
 double lowOut=low+lowGain,highOut=high+highGain;
 double levels[7]={low,high,lowOut,highOut,high+lowGain,low+highGain,values[0]};
 responseMin=30;responseMax=-135;
 for(int i=0;i<7;i++){double v=LimiterBtUi::clamp(levels[i],-135,30);if(v<responseMin)responseMin=v;if(v>responseMax)responseMax=v;}
 responseMin-=8;responseMax+=8;
 line(410,112,410,234,FG);line(410,234,730,234,FG);
 int thresholdY=responseY(values[0]);
 for(int x=414;x<730;x+=10)line(x,thresholdY,x+5,thresholdY,GUIDE);
 const int guides[4]={rise,attackEnd,holdEnd,releaseEnd};
 for(int i=0;i<4;i++)line(guides[i],112,guides[i],234,0x3186);
 // Blue: signal after Input Gain. Red: illustrative gain-envelope response.
 line(414,responseY(low),rise,responseY(low),INPUT_COLOR);
 line(rise,responseY(low),rise,responseY(high),INPUT_COLOR);
 line(rise,responseY(high),fall,responseY(high),INPUT_COLOR);
 line(fall,responseY(high),fall,responseY(low),INPUT_COLOR);
 line(fall,responseY(low),730,responseY(low),INPUT_COLOR);
 line(414,responseY(lowOut),rise,responseY(lowOut),OUTPUT_COLOR);
 line(rise,responseY(lowOut),rise,responseY(high+lowGain),OUTPUT_COLOR);
 responseTransition(rise,attackEnd,high+lowGain,highOut,OUTPUT_COLOR);
 line(attackEnd,responseY(highOut),fall,responseY(highOut),OUTPUT_COLOR);
 line(fall,responseY(highOut),fall,responseY(low+highGain),OUTPUT_COLOR);
 line(fall,responseY(low+highGain),holdEnd,responseY(low+highGain),OUTPUT_COLOR);
 responseTransition(holdEnd,releaseEnd,low+highGain,lowOut,OUTPUT_COLOR);
 line(releaseEnd,responseY(lowOut),730,responseY(lowOut),OUTPUT_COLOR);
 text(414,242,"t");text(rise+(q.attack-48)/2,242,"Attack");
 text(fall+(q.hold-32)/2,242,"Hold");text(holdEnd+(q.release-56)/2,242,"Release");
 ER5517.Font_Select_12x24_24x24();
}
void graph(){
 fill(16,74,356,188,BG);frame(14,72,360,192,FG);text(25,78,"Charakterystyka ustawien");
 if(!curveReady){text(38,149,"Brak danych DSP");return;}
 BtLimiterCurve::Params p={values[0],values[1],values[2],values[3]};
 if(!BtLimiterCurve::valid(p))return;
 BtLimiterCurve::Curve curve(p);
 for(int d=-60;d<=0;d+=20){int y=240+(d*2);line(50,y,349,y,0x3186);}
 line(50,112,50,240,FG);line(50,240,349,240,FG);
 int px=50,py=240;
 for(int n=0;n<=120;n++){
  double input=-60+n*0.5,out=curve.y(input)+packedCurveGain;
  int x=50+n*299/120,y=240-(int)((LimiterBtUi::clamp(out,-60,0)+60)*2);
  if(n)line(px,py,x,y,FOCUS);px=x;py=y;
 }
 text(57,240,"-60      IN dB      0");
}
void fader(){
 float db=mixerGetMasterDb();
 fill(758,111,80,421,BG);frame(756,72,84,464,color(11));text(774,83,"SUMA");
 line(FADER_AXIS,FADER_TOP,FADER_AXIS,FADER_BOTTOM,FG);
 int zeroY=FADER_BOTTOM-(int)roundf(40.0f/52*(FADER_BOTTOM-FADER_TOP));
 line(FADER_AXIS-15,zeroY,FADER_AXIS+10,zeroY,FG);
 for(int i=1;i<=4;i++){
  int up=zeroY-i*(zeroY-FADER_TOP)/5,dn=zeroY+i*(FADER_BOTTOM-zeroY)/5;
  line(FADER_AXIS-10,up,FADER_AXIS,up,FG);line(FADER_AXIS-10,dn,FADER_AXIS,dn,FG);
 }
 int y=faderHandleY(db);frame(FADER_AXIS-15,y,31,19,FG);
 frame(FADER_AXIS-5,y+18,11,11,FG);

 char b[16];snprintf(b,sizeof(b),fabsf(db)<0.05f?"0dB":"%+.0fdB",db);
 ER5517.Font_Select_8x16_16x16();text(FADER_AXIS-(int)strlen(b)*4,514,b,0x041F);ER5517.Font_Select_12x24_24x24();
 lastDb=db;
}
void sendFader(bool final){
 float db=mixerGetMasterDb();uint32_t now=millis();
 if(fabsf(db-lastSentFaderDb)>=0.01f && (final || now-lastSend>=50)){
  dueEsp32LinkSendMasterDb(db);lastSentFaderDb=db;lastSend=now;
 }
}
void finishFader(){if(drag)sendFader(true);drag=false;faderReleasePending=false;}
void meters(){
 for(int g=0;g<1;g++){
  int x=850+g*82;
  bool first=paintedVu[g][0]<0;
  bool live=vuAt[g] && (uint32_t)(millis()-vuAt[g])<1500;
  if(first)fill(x,110,158,396,BG);
  for(int ch=0;ch<2;ch++){
   int count=live?(int)ceilf(vu[g][ch]*30.0f):0;
   for(int seg=0;seg<30;seg++){
    bool was=seg<paintedVu[g][ch],lit=seg<count;
    if(!first && was==lit)continue;
    uint16_t c=lit?(seg>=28?0xF800:(seg>=24?0xFFE0:0x07E0)):0x2104;
    fill(x+8+ch*72,480-seg*12,52,9,c);
   }
   paintedVu[g][ch]=count;
  }
  if(first){text(x+28,491,"L");text(x+100,491,"R");}
  if(first || live!=paintedLive[g]){fill(x+54,520,48,24,BG);text(x+54,520,live?"VU":"--");}
  paintedLive[g]=live;
 }
 vuDirty=false;
}
// Same 14-segment top-to-bottom indicator and colors as Mixer SUMA.
void limiterMeter(){
 bool live=limiterVuAt&&(uint32_t)(millis()-limiterVuAt)<1500;
 int count=(live&&mixerGetSumLimiterOn())?(int)(limiterVu*14+0.999f):0;
 if(count==paintedLimiterVu)return;
 const int x=996,y=132,gap=3,height=357;
 for(int i=0;i<14;i++){
  bool was=i<paintedLimiterVu,lit=i<count;
  if(paintedLimiterVu>=0&&was==lit)continue;
  int top=y+(height-13*gap)*i/14+i*gap;
  int bottom=y+(height-13*gap)*(i+1)/14+i*gap-1;
  uint16_t c=lit?(i<4?0x07E0:(i<7?0xFFE0:(i<10?0xFB40:(i<13?0xF800:0xC919)))):BG;
  fill(x,top,8,bottom-top+1,c);frame(x,top,8,bottom-top+1,FG);
 }
 paintedLimiterVu=count;
}
void status(){
 Serial.print("[SUM LIMITER UI] ");Serial.println(scalarStatus);
 char next[24];bool error=strncmp(scalarStatus,"DSP:",4)==0;
 if(error)snprintf(next,sizeof(next),"Blad: %.16s",scalarStatus+5);
 else snprintf(next,sizeof(next),"Limiter SUMA");
 if(currentScreen!=SCREEN_LIMITER_SUM || strcmp(next,headerShown)==0)return;
 snprintf(headerShown,sizeof(headerShown),"%s",next);title();
}
void memoryButton(int slot){
 if(slot<1||slot>7)return;
 int x=12+(slot-1)*144,y=550,id=slot+12;
 uint16_t bg=0x18E3;
 if(memoryMask&(1U<<(slot-1)))bg=0x001F;
 if(activeMemory==slot)bg=0x07E0;
 if(touchMemory==slot||joyMemory==slot||(memoryPending&&pendingMemory==slot))bg=0x001F;
 if(flashMemory==slot && (int32_t)(flashUntil-millis())>0)bg=0xF800;
 frame(x-3,y-3,138,46,BG);fill(x,y,132,40,bg);frame(x,y,132,40,FG);
 if(focus==id)frame(x-3,y-3,138,46,FOCUS);
 char b[4];snprintf(b,sizeof(b),"M%d",slot);
 ER5517.Foreground_color_65k(FG);ER5517.Background_color_65k(bg);ER5517.Goto_Text_XY(x+54,y+8);ER5517.Show_String(b);dueEsp32LinkCaptureRx();
}
void memoryAction(bool save,int slot){
 if(previewIndex>=0||memoryPending||scalarPending||curvePending||!scalarReady||!curveReady){snprintf(scalarStatus,sizeof(scalarStatus),"DSP: Poczekaj na odczyt");status();return;}
 memoryPending=true;pendingMemory=slot;pendingMemorySave=save;memoryAt=millis();memoryButton(slot);dspStart(0xFF);
 dueEsp32LinkSumLimiterMemory(save,(uint8_t)slot);
}
void memoryTimers(){
 uint32_t now=millis();
 for(int i=0;i<8;i++)if(dspGreenUntil[i]&&(int32_t)(now-dspGreenUntil[i])>=0){dspGreenUntil[i]=0;if(currentScreen==SCREEN_LIMITER_SUM)dspLabel(i);}
 if(touchMemory && touchWas && !touchMemorySaved && now-touchMemoryAt>=2000){touchMemorySaved=true;memoryAction(true,touchMemory);}
 if(pendingTouchLoad && now-touchLoadAt>=220){int slot=pendingTouchLoad;pendingTouchLoad=0;memoryAction(false,slot);}
 if(flashMemory && (int32_t)(now-flashUntil)>=0){int slot=flashMemory;flashMemory=0;memoryButton(slot);}
 if(memoryPending && now-memoryAt>=3000){memoryPending=false;dspFinish(0xFF,false);int slot=pendingMemory;pendingMemory=0;memoryButton(slot);snprintf(scalarStatus,sizeof(scalarStatus),"DSP: Brak odpowiedzi M%d",slot);status();dueEsp32LinkGetSumLimiterMemories();}
 if(faderReleasePending && now-faderReleaseAt>=80)finishFader();
}
bool memoryJoystick(){
 bool down=digitalRead(JOY_SW)==LOW;uint32_t now=millis();
 if(joyMemory){
  if(!down){int slot=joyMemory;bool saved=joyMemorySaved;joyMemory=0;joyMemorySaved=false;memoryButton(slot);if(!saved)memoryAction(false,slot);return true;}
  if(!joyMemorySaved && now-joyMemoryAt>=2000){joyMemorySaved=true;memoryAction(true,joyMemory);}return true;
 }
 if(down && focus>=13 && focus<=19){joyMemory=focus-12;joyMemorySaved=false;joyMemoryAt=now;memoryButton(joyMemory);return true;}
 return false;
}
void requestScalars(){
 // Finish the redraw before sending; UART replies must not wait for a full
 // screen repaint. Drawing helpers capture RX bytes without recursive parsing.
 scalarPending=false;curvePending=false;
 snprintf(scalarStatus,sizeof(scalarStatus),"Odczyt DSP...");status();
 scalarPending=true;curvePending=true;scalarAt=millis();dueEsp32LinkGetSumLimiterScalars();dueEsp32LinkGetSumLimiterCurve();
}
void change(int id,int sign){
 if(id>=3&&id<=6){
  if(!curveReady || scalarPending || curvePending || memoryPending)return;
  int i=id-3;float v=LimiterBtUi::change(i,values[i],sign);
  snprintf(scalarStatus,sizeof(scalarStatus),"Zapis charakterystyki DSP...");status();
  curvePending=true;dspStart(1U<<i);scalarAt=millis();dueEsp32LinkSetSumLimiterCurve(i,v);return;
 }

 if(id>=7&&id<=10){
  if(!scalarReady || scalarPending || curvePending || memoryPending)return;
  int i=id-3;float v=LimiterBtUi::change(i,values[i],sign);
  if(i==6 && v<values[5])v=values[5];
  snprintf(scalarStatus,sizeof(scalarStatus),"Zapis DSP...");status();scalarPending=true;dspStart((1U<<i)|((i==5 && v>values[6])?(1U<<6):0));scalarAt=millis();
  dueEsp32LinkSetSumLimiterScalar(i,v);return;
 }

 if(id==11){float db=LimiterBtUi::clamp(mixerGetMasterDb()+sign,-40,12);mixerSetMasterDb(db,false);dueEsp32LinkSendMasterDb(db);fader();}
}
bool repeatHit(int x,int y){
 if(repeatId<3||repeatId>10)return false;
 int i=repeatId-3,bx=12+(i%4)*184+(repeatSign<0?8:96),by=280+(i/4)*134+78;
 return x>=bx&&x<bx+72&&y>=by&&y<by+40;
}
void previewStep(){
 if(previewIndex<0)return;
 int i=previewIndex;float next=LimiterBtUi::change(i,previewValues[i],repeatSign);
 if(i==6&&next<previewValues[5])next=previewValues[5];
 if(next==previewValues[i])return;
 previewValues[i]=next;cardValue(i);
 if(i==5&&next>previewValues[6]){previewValues[6]=next;cardValue(6);}
}
void cancelParameter(){
 int old=previewIndex;previewIndex=-1;previewSent=false;repeatId=0;repeatReleasePending=false;
 if(currentScreen==SCREEN_LIMITER_SUM&&old>=0){cardValue(old);if(old==5)cardValue(6);}
}
void finishParameter(){
 if(previewIndex<0||previewSent){repeatId=0;repeatReleasePending=false;return;}
 int i=previewIndex;repeatId=0;repeatReleasePending=false;
 if(previewValues[i]==values[i]){cancelParameter();return;}
 if(scalarPending||curvePending||memoryPending){cancelParameter();return;}
 previewSent=true;scalarAt=millis();
 snprintf(scalarStatus,sizeof(scalarStatus),"Zapis DSP...");status();
 if(i<4){curvePending=true;dspStart(1U<<i);dueEsp32LinkSetSumLimiterCurve(i,previewValues[i]);}
 else{scalarPending=true;dspStart((1U<<i)|((i==5&&previewValues[6]>values[6])?(1U<<6):0));dueEsp32LinkSetSumLimiterScalar(i,previewValues[i]);}
}
void repeatParameter(){
 uint32_t now=millis();
 if(repeatReleasePending){if((uint32_t)(now-repeatReleaseAt)>=120)finishParameter();return;}
 if(!repeatId||!touchWas||drag||memoryPending||scalarPending||curvePending)return;
 if((repeatId<=6&&!curveReady)||(repeatId>=7&&!scalarReady))return;
 if((uint32_t)(now-repeatStart)<1000||(uint32_t)(now-repeatLast)<150)return;
 repeatLast=now;previewStep();
}
void activate(){
 if(focus>=13&&focus<=19)return;
 if(focus==0){setScreen(MIXER);return;}
 if(focus==1){dueEsp32LinkSendSumLimiter(!mixerGetSumLimiterOn());return;}
 if(focus==12){
  if(scalarPending || curvePending || memoryPending)return;
  chooseFocus(focus,false);snprintf(scalarStatus,sizeof(scalarStatus),"Reset DSP...");status();
  scalarPending=true;curvePending=true;dspStart(0xFF);scalarAt=millis();dueEsp32LinkResetSumLimiter();return;
 }
 if(focus==2){if(memoryPending)return;chooseFocus(focus,false);requestScalars();return;}
 chooseFocus(focus,!edit);
}
}
bool limiterSumFaderDragActive(){return currentScreen==SCREEN_LIMITER_SUM && drag;}
void limiterSumSetLimiterVu(float value){
 if(!isfinite(value))return;
 limiterVu=LimiterBtUi::clamp(value,0,1);limiterVuAt=millis();
}
void limiterSumSetVu(bool sum,float l,float r){
 if(!isfinite(l)||!isfinite(r))return;
 (void)sum;int g=0;vu[g][0]=LimiterBtUi::clamp(l,0,1);vu[g][1]=LimiterBtUi::clamp(r,0,1);vuAt[g]=millis();vuDirty=true;
}
void limiterSumSetScalars(const float* v){
 for(int i=0;i<4;i++)if(!isfinite(v[i])){limiterSumScalarError("FORMAT");return;}
 bool changed[4];int completed=(previewSent&&previewIndex>=4)?previewIndex:-1;
 if(completed>=0){previewIndex=-1;previewSent=false;}
 for(int i=0;i<4;i++){changed[i]=(completed==i+4)||(completed==5&&i==2)||!scalarReady || values[i+4]!=v[i];values[i+4]=v[i];}
 dspFinish(0xF0,true);scalarReady=true;scalarPending=false;snprintf(scalarStatus,sizeof(scalarStatus),curvePending?"Odczyt charakterystyki DSP...":(curveReady?"Wszystkie parametry: DSP OK":"Parametry czasowe / Gain: DSP OK"));
 if(currentScreen==SCREEN_LIMITER_SUM){for(int i=0;i<4;i++)if(changed[i])cardValue(i+4);if(changed[0]||changed[1]||changed[2]||changed[3])reduction();status();}
}
void limiterSumScalarError(const char* reason){
 cancelParameter();
 dspFinish(0xFF,false);bool wasReady=scalarReady;scalarPending=false;scalarReady=false;if(curvePending){curvePending=false;curveReady=false;}snprintf(scalarStatus,sizeof(scalarStatus),"DSP: %s",reason);
 if(currentScreen==SCREEN_LIMITER_SUM){if(wasReady){for(int i=4;i<8;i++)cardValue(i);reduction();}status();}
}
void limiterSumSetCurve(const float* v,float g){
 BtLimiterCurve::Params p={v[0],v[1],v[2],v[3]};
 if(!BtLimiterCurve::valid(p)||!isfinite(g)||g<-24.01f||g>24.01f){limiterSumCurveError("FORMAT");return;}
 int completed=(previewSent&&previewIndex>=0&&previewIndex<4)?previewIndex:-1;
 if(completed>=0){previewIndex=-1;previewSent=false;}
 bool changed[4],redraw=!curveReady||packedCurveGain!=g;
 for(int i=0;i<4;i++){changed[i]=(completed==i)||!curveReady||values[i]!=v[i];redraw=redraw||changed[i];values[i]=v[i];}
 dspFinish(0x0F,true);packedCurveGain=g;curveReady=true;curvePending=false;
 snprintf(scalarStatus,sizeof(scalarStatus),scalarPending?"Odczyt parametrow DSP...":(scalarReady?"Wszystkie parametry: DSP OK":"Charakterystyka: DSP OK"));
 if(currentScreen==SCREEN_LIMITER_SUM){for(int i=0;i<4;i++)if(changed[i])cardValue(i);if(redraw){graph();reduction();}status();}
}
void limiterSumCurveError(const char* reason){
 cancelParameter();
 dspFinish(0x0F,false);bool wasReady=curveReady;curvePending=false;curveReady=false;
 snprintf(scalarStatus,sizeof(scalarStatus),"DSP: %s",reason);
 if(currentScreen==SCREEN_LIMITER_SUM){if(wasReady)for(int i=0;i<4;i++)cardValue(i);graph();reduction();status();}
}
void limiterSumResetDone(const float* v){limiterSumSetScalars(v);}
void limiterSumMemoryState(uint8_t mask,int active){
 uint8_t old=memoryMask;int prev=activeMemory;memoryMask=mask;activeMemory=active;
 if(currentScreen==SCREEN_LIMITER_SUM)for(int slot=1;slot<=7;slot++)if(((old^mask)&(1U<<(slot-1)))||slot==prev||slot==active)memoryButton(slot);
}
void limiterSumMemoryAck(bool save,int slot,uint8_t mask,int active){
 if(!memoryPending||slot!=pendingMemory||save!=pendingMemorySave)return;
 dspFinish(0xFF,true);memoryPending=false;pendingMemory=0;
 if(save){flashMemory=slot;flashUntil=millis()+1000;}
 limiterSumMemoryState(mask,active);if(currentScreen==SCREEN_LIMITER_SUM)memoryButton(slot);
 snprintf(scalarStatus,sizeof(scalarStatus),"M%d %s OK",slot,save?"SAVE":"LOAD");status();
}
void limiterSumMemoryError(const char* reason){
 dspFinish(0xFF,false);int slot=pendingMemory;memoryPending=false;pendingMemory=0;
 if(currentScreen==SCREEN_LIMITER_SUM && slot)memoryButton(slot);
 snprintf(scalarStatus,sizeof(scalarStatus),"DSP: %s",reason);status();
}
void drawLimiterSumScreen(bool touchHeld){
 paintedLimiterVu=-1;
 previewIndex=-1;previewSent=false;repeatReleasePending=false;repeatId=0;
 dspWriting=0;for(int i=0;i<8;i++)dspGreenUntil[i]=0;
 for(int g=0;g<2;g++){paintedVu[g][0]=paintedVu[g][1]=-1;paintedLive[g]=false;}
 scalarReady=false;curveReady=false;touchMemory=joyMemory=pendingTouchLoad=0;touchMemorySaved=joyMemorySaved=false;faderReleasePending=false;lastSentFaderDb=1000;
 snprintf(headerShown,sizeof(headerShown),"Limiter SUMA");
 waitTouch=touchHeld;waitJoy=true;touchWas=false;drag=false;edit=false;focus=0;
 ER5517.Font_Select_12x24_24x24();fill(0,0,1024,600,BG);frame(2,2,1020,596,FG);
 top();graph();reduction();for(int i=0;i<8;i++)card(i);fader();
 text(882,83,"VU SUMA");meters();limiterMeter();
 for(int slot=1;slot<=7;slot++)memoryButton(slot);
 requestScalars();dueEsp32LinkGetSumLimiterMemories();
 lastOn=mixerGetSumLimiterOn();lastDraw=millis();
}
void handleLimiterSumTouch(bool down,uint16_t x,uint16_t y){
 if(waitTouch){if(!down)waitTouch=false;return;}
 bool was=touchWas;
 if(!down){
  touchWas=false;
  if(repeatId&&!repeatReleasePending){repeatReleasePending=true;repeatReleaseAt=millis();}
  if(touchMemory){int slot=touchMemory;bool saved=touchMemorySaved;touchMemory=0;touchMemorySaved=false;memoryButton(slot);if(!saved){pendingTouchLoad=slot;touchLoadAt=millis();}}
  if(drag && !faderReleasePending){faderReleasePending=true;faderReleaseAt=millis();}
  return;
 }
 if(repeatId){
  if(!repeatHit(x,y)){finishParameter();touchWas=true;return;}
  if(repeatReleasePending){
   if((uint32_t)(millis()-repeatReleaseAt)<120){repeatReleasePending=false;touchWas=true;return;}
   finishParameter();touchWas=true;return;
  }
 }
 if(previewSent){touchWas=true;return;}
 if(drag){
  if(faderReleasePending && !faderHit(x,y))finishFader();
  else{faderReleasePending=false;touchWas=true;float db=faderDbAt(y-faderGrabOffset);if(fabsf(db-mixerGetMasterDb())>0.005f){mixerSetMasterDb(db,false);fader();}sendFader(false);return;}
 }
 touchWas=true;bool fresh=!was;
 int memSlot=(y>=550&&y<590&&x>=12&&x<1008)?(x-12)/144+1:0;
 if(memSlot && (x-12)%144>=132)memSlot=0;
 if(touchMemory){
  if(memSlot==touchMemory)return;
  int old=touchMemory;touchMemory=0;touchMemorySaved=false;memoryButton(old);
  if(!memSlot)return;fresh=true;
 }
 if(memSlot && fresh){
  bool resume=pendingTouchLoad==memSlot && (uint32_t)(millis()-touchLoadAt)<220;
  pendingTouchLoad=0;chooseFocus(12+memSlot);touchMemory=memSlot;touchMemorySaved=false;
  if(!resume)touchMemoryAt=millis();memoryButton(memSlot);return;
 }
 if(!fresh)return;
 pendingTouchLoad=0;
 if(y>=12&&y<58){
  if(x>=12&&x<196)chooseFocus(0);
  else if(x>=406&&x<556)chooseFocus(1);
  else if(x>=564&&x<780)chooseFocus(2);
  else if(x>=788&&x<1012)chooseFocus(12);
  else return;activate();return;
 }
 if(faderHit(x,y)){
  chooseFocus(11);drag=true;faderReleasePending=false;
  float center=faderHandleY(mixerGetMasterDb())+FADER_HANDLE_H/2;
  bool onHandle=fabsf((float)y-center)<=27;faderGrabOffset=onHandle?y-center:0;
  if(!onHandle){float db=faderDbAt(y);if(fabsf(db-mixerGetMasterDb())>0.005f){mixerSetMasterDb(db,false);fader();}sendFader(false);}return;
 }
 if(x>=12&&x<748&&y>=280&&y<540){
  int col=(x-12)/184,row=(y-280)/134;
  if(col>3||row>1||(x-12)%184>=176||(y-280)%134>=126)return;
  chooseFocus(3+row*4+col);int dx=(x-12)%184,dy=(y-280)%134;
  if(dy>=78&&dy<118){
   int sign=(dx>=8&&dx<80)?-1:((dx>=96&&dx<168)?1:0);
   if(sign){
    if(scalarPending||curvePending||memoryPending||(focus<=6?!curveReady:!scalarReady))return;
    repeatId=focus;repeatSign=sign;repeatStart=repeatLast=millis();repeatReleasePending=false;
    previewIndex=focus-3;previewSent=false;for(int i=0;i<8;i++)previewValues[i]=values[i];previewStep();
   }
  }return;
 }
}
void handleLimiterSumScreen(){
 uint32_t now=millis();memoryTimers();repeatParameter();
 if(curvePending && (uint32_t)(now-scalarAt)>2000)limiterSumCurveError("Brak potwierdzenia krzywej");
 if(scalarPending && (uint32_t)(now-scalarAt)>2000)limiterSumScalarError("Brak potwierdzenia - Odczytaj DSP");
 if((uint32_t)(now-lastDraw)>=80){
  if(vuDirty || (paintedLive[0]&&vuAt[0]&&(uint32_t)(now-vuAt[0])>=1500) || (paintedLive[1]&&vuAt[1]&&(uint32_t)(now-vuAt[1])>=1500))meters();
  limiterMeter();
  if(lastDb!=mixerGetMasterDb())fader();
  if(lastOn!=mixerGetSumLimiterOn()){lastOn=mixerGetSumLimiterOn();onValue();}
  lastDraw=now;
 }
 Direction dir=readJoystick();
 if(waitJoy){if(digitalRead(JOY_SW)!=LOW&&dir==NONE)waitJoy=false;return;}
 if(drag||touchWas||previewIndex>=0)return;
 if(memoryJoystick())return;
 if(dir==PRESS){activate();return;}
 if(edit){if(dir==UP||dir==RIGHT)change(focus,1);else if(dir==DOWN||dir==LEFT)change(focus,-1);return;}
 int old=focus;
 if(dir==RIGHT){if(focus>=13&&focus<19)focus++;else if(focus<2)focus++;else if(focus==2)focus=12;else if(focus>=3&&focus<=10)focus=(focus==6||focus==10)?11:focus+1;}
 else if(dir==LEFT){if(focus>13&&focus<=19)focus--;else if(focus==12)focus=2;else if(focus==11)focus=6;else if(focus>0&&focus<=2)focus--;else if(focus>=3&&focus<=10&&(focus-3)%4>0)focus--;}
 else if(dir==DOWN){if(focus==12)focus=11;else if(focus<=2)focus=3+focus;else if(focus>=3&&focus<=6)focus+=4;else if(focus>=7&&focus<=10){const int below[4]={13,14,16,17};focus=below[focus-7];}else if(focus==11)focus=18;}
 else if(dir==UP){if(focus>=13&&focus<=19){const int above[7]={7,8,8,9,10,11,11};focus=above[focus-13];}else if(focus>=7&&focus<=10)focus-=4;else if(focus>=3&&focus<=6)focus=focus==3?0:(focus==4?1:2);else if(focus==11)focus=12;}
 if(old!=focus)refreshFocus(old);
}
