#include <Arduino.h>
#include <atomic>
#include <HWCDC.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>
#if ARDUINO_USB_CDC_ON_BOOT && ARDUINO_USB_MODE
#define MaxUsb Serial
#else
HWCDC MaxUsb;
#endif
#include <SPI.h>
#include <Preferences.h>
#include <Adafruit_GFX.h>

GFXcanvas16 screen(172, 240);
// USB mirror: the animation task only copies into an available snapshot slot.
namespace Mirror {
constexpr size_t Pixels=172*240;
constexpr uint32_t CaptureIntervalMs=100; // 10 FPS ceiling; only rendered frames are eligible.
static uint16_t snapshot[Pixels];
static SemaphoreHandle_t freeSlot, ready;
static uint32_t sequence, renewed, lastCapture;
static bool enabled;

// Opt-in USB diagnostics (D enables, d disables); only the worker writes USB.
static std::atomic<bool> diagnostic{false};
static std::atomic<uint32_t> keepalives{0}, lastKeepalive{0}, expired{0}, busy{0};
static uint32_t wireBytes, completed, failed, txMs, maxWriteUs, zeroSpace, writes;
static int lastSpace;

// HWCDC reports software ring capacity, not USB endpoint readiness.
// Only this task writes. Never ask the driver to enqueue more than fits.
constexpr uint32_t DiagnosticBudgetMs=200;
static bool sendBytes(const uint8_t* data,size_t length,uint32_t started,bool frame){
  while(length){
    // A slow host is not a reason to truncate a MAX1 packet.
    if(!MaxUsb || (!frame && millis()-started>=DiagnosticBudgetMs))return false;
    lastSpace=MaxUsb.availableForWrite();
    if(lastSpace<=0){++zeroSpace;vTaskDelay(1);continue;}
    const size_t count=min(length,size_t(lastSpace));
    const uint32_t start=micros();
    const size_t sent=MaxUsb.write(data,count);
    if(frame){
      const uint32_t elapsed=micros()-start;
      if(elapsed>maxWriteUs)maxWriteUs=elapsed;
      ++writes;wireBytes+=sent;
    }
    if(!sent){vTaskDelay(1);continue;}
    data+=sent;length-=sent;
  }
  return true;
}
struct Packet {
  uint8_t chunk[512];
  size_t used=0;
  bool ok=true;
  uint32_t started=millis();
  void flush(){
    if(ok && used)ok=sendBytes(chunk,used,started,true);
    used=0;
  }
  void raw(uint8_t b){if(ok){chunk[used++]=b;if(used==sizeof chunk)flush();}}
  void byte(uint8_t b){
    if(b==0x7e || b==0x7d){raw(0x7d);raw(b^0x20);}else raw(b);
  }
  void le(uint32_t v,int n){while(n--){byte(v&255);v>>=8;}}
};
static size_t run(size_t i){
  const uint16_t color=snapshot[i];
  const size_t limit=min(size_t(255),Pixels-i);
  size_t n=1;
  while(n<limit && snapshot[i+n]==color)++n;
  return n;
}
static void transmit(void*){
  uint32_t reportAt=millis(), previousBytes=0;
  for(;;){
    if(xSemaphoreTake(ready,pdMS_TO_TICKS(100))==pdTRUE){
    uint32_t bytes=0;
    for(size_t i=0;i<Pixels && bytes<Pixels*2;){i+=run(i);bytes+=3;}
    bool compressed=bytes<Pixels*2;
    uint32_t started=millis();
    Packet p;
    p.raw(0x7e);p.byte('M');p.byte('A');p.byte('X');p.byte('1');
    p.le(sequence,4);p.le(compressed?bytes:Pixels*2,4);
    p.le(172,2);p.le(240,2);p.byte(compressed?1:0);
    for(size_t i=0;i<Pixels && p.ok;){
      size_t n=compressed?run(i):1;
      if(compressed)p.byte(n);
      p.le(snapshot[i],2);i+=n;
    }
    p.raw(0x7e);p.flush();
    txMs=millis()-started;
    if(p.ok)++completed;else ++failed;
    xSemaphoreGive(freeSlot);
    }
    uint32_t now=millis(), interval=now-reportAt;
    if(interval>=1000){
      if(diagnostic.load()){
        const uint32_t received=keepalives.load();
        char line[320];
        // Delimit the diagnostic separately so a MAX1 decoder can ignore it.
        int n=snprintf(line,sizeof line,
          "~MAXDIAG transport=HWCDC tx_ms=%lu bytes_per_sec=%lu ok=%lu short=%lu busy=%lu M=%lu M_age_ms=%lu expired=%lu writes=%lu max_write_us=%lu space=%d zero_space=%lu\n~",
          (unsigned long)txMs,(unsigned long)(uint64_t(wireBytes-previousBytes)*1000/interval),
          (unsigned long)completed,(unsigned long)failed,(unsigned long)busy.load(),
          (unsigned long)received,(unsigned long)(received?now-lastKeepalive.load():0),
          (unsigned long)expired.load(),(unsigned long)writes,(unsigned long)maxWriteUs,
          lastSpace,(unsigned long)zeroSpace);
        if(n>0 && size_t(n)<sizeof line)sendBytes(reinterpret_cast<const uint8_t*>(line),n,millis(),false);
        maxWriteUs=0;
      }
      previousBytes=wireBytes;reportAt=now;
    }
  }
}
static void begin(){
  freeSlot=xSemaphoreCreateBinary();ready=xSemaphoreCreateBinary();
  if(freeSlot && ready && xTaskCreate(transmit,"max-mirror",4096,nullptr,tskIDLE_PRIORITY,nullptr)==pdPASS)
    xSemaphoreGive(freeSlot);
}
static void capture(const uint16_t* pixels){
  uint32_t now=millis();
  if(!enabled || now-renewed>=3000 || now-lastCapture<CaptureIntervalMs || !freeSlot ||
     !ready)return;
  if(xSemaphoreTake(freeSlot,0)!=pdTRUE){++busy;return;}
  lastCapture=now;
  memcpy(snapshot,pixels,sizeof snapshot);
  ++sequence;
  xSemaphoreGive(ready);
}
}
constexpr int CS=14, DC=15, RST=21, BL=22;
void cmd(uint8_t c, std::initializer_list<uint8_t> data = {}) {
  digitalWrite(DC, LOW); SPI.transfer(c); digitalWrite(DC, HIGH);
  for (auto v : data) SPI.transfer(v);
}
void beginPanel() {
  pinMode(CS, OUTPUT); digitalWrite(CS, HIGH);
  pinMode(DC, OUTPUT); pinMode(RST, OUTPUT);
  pinMode(BL, OUTPUT); digitalWrite(BL, HIGH);
  SPI.begin(7, -1, 6, -1);
  digitalWrite(RST, LOW); delay(50); digitalWrite(RST, HIGH); delay(50);
  SPI.beginTransaction(SPISettings(20000000, MSBFIRST, SPI_MODE0));
  digitalWrite(CS, LOW);
  cmd(0x11); delay(120);
  cmd(0x36,{0}); cmd(0x3A,{5});
  cmd(0xB2,{0x0C,0x0C,0,0x33,0x33}); cmd(0xB7,{0x35});
  cmd(0xBB,{0x35}); cmd(0xC0,{0x2C}); cmd(0xC2,{1});
  cmd(0xC3,{0x13}); cmd(0xC4,{0x20}); cmd(0xC6,{0x0F});
  cmd(0xD0,{0xA4,0xA1}); cmd(0xD6,{0xA1});
  cmd(0xE0,{0xF0,0,4,4,4,5,0x29,0x33,0x3E,0x38,0x12,0x12,0x28,0x30});
  cmd(0xE1,{0xF0,7,0x0A,0x0D,0x0B,7,0x28,0x33,0x3E,0x36,0x14,0x14,0x29,0x32});
  cmd(0x21); cmd(0x29);
  cmd(0x2A,{0,34,0,205}); cmd(0x2B,{0,0,1,63}); cmd(0x2C);
  for (int i=0;i<172*320;++i) SPI.transfer16(0x10A5);
  digitalWrite(CS,HIGH); SPI.endTransaction();
}
void show() {
  SPI.beginTransaction(SPISettings(20000000, MSBFIRST, SPI_MODE0));
  digitalWrite(CS,LOW);
  cmd(0x2A,{0,34,0,205}); cmd(0x2B,{0,40,1,23}); cmd(0x2C);
  auto pixels=screen.getBuffer();
  for (int i=0;i<172*240;++i) SPI.transfer16(pixels[i]);
  digitalWrite(CS,HIGH); SPI.endTransaction();
  Mirror::capture(pixels);
}
#include <esp_random.h>
Preferences save;
struct Pet { uint32_t age, heatAge; uint8_t egg, element, warmed; } pet;
bool persistent, sleeping;
uint32_t clockAt, frameAt, actionAt;
char action;
constexpr uint32_t Hour=3600, Hatch=2*Hour;
const char* elements[]={"Fire","Water","Earth","Lightning","Grass","Crystal"};
const uint16_t base[]={0xD943,0x237C,0x9270 & 0xFBEF,0xE4A2,0x4DA3,0x9D5D};
const uint16_t light[]={0xFD25,0x6EFF,0xD4AC,0xFFF2,0xB76B,0xDFFF};
const uint16_t dark[]={0x7800,0x1135,0x51C4,0x92A1,0x2282,0x5152};
void store(){if(persistent) save.putBytes("dragon",&pet,sizeof pet);}
void resetPet(){pet={0,0,uint8_t(esp_random()%3),uint8_t(esp_random()%6),0}; sleeping=false;action=0;clockAt=millis();store();}
void setup(){
  MaxUsb.begin(115200);
  MaxUsb.setTxBufferSize(4096); // Falls back to the driver buffer if allocation fails.
  MaxUsb.setTxTimeoutMs(10);
  Mirror::begin();
  persistent=save.begin("dragon-den",false);
  if(!persistent || save.getBytesLength("dragon")!=sizeof pet ||
     save.getBytes("dragon",&pet,sizeof pet)!=sizeof pet || pet.egg>=3 || pet.element>=6 || pet.heatAge>pet.age) resetPet();
  beginPanel();screen.setRotation(1);clockAt=millis();
}
void label(int x,int y,const char* text,uint16_t c=0xFFFF){screen.setTextColor(c);screen.setCursor(x,y);screen.print(text);}
void ember(int x,int y,int i,uint32_t f){
  int a=(f*(1+i%3)+i*13)%40;
  screen.fillRect(x+i*9-25+(a%7),y-a,2+i%2,2,a<18?0xFD20:0xC943);
}
void eggArt(int y,int wobble,int warmth,uint32_t f){
  int x=120+wobble;
  screen.fillEllipse(120,132,36,6,0x18E8);
  uint16_t shell=warmth>65?0xFFB4:warmth>0?0xFFF1:0xE71C;
  screen.fillEllipse(x,y+8,28,33,0xA575);
  screen.fillEllipse(x,y+4,25,33,shell);
  screen.fillEllipse(x-9,y-13,7,11,0xFFFF);
  if(pet.egg==1) for(int row=0;row<4;++row)for(int col=0;col<3;++col){
    int a=x-15+col*12+(row%2)*4,b=y-9+row*9;
    screen.drawLine(a,b,a+4,b+4,0xA575);screen.drawLine(a+4,b+4,a+8,b,0xA575);
  }
  if(pet.egg==2 || pet.age>=Hatch-600){
    screen.drawLine(x+4,y-26,x-2,y-14,0x8410);screen.drawLine(x-2,y-14,x+5,y-9,0x8410);
    screen.drawLine(x+5,y-9,x,y+1,0x8410);screen.drawLine(x+5,y-9,x+15,y-13,0x8410);
  }
  if(warmth>0)for(int i=0;i<6;++i)ember(120,135,i,f);
}
void aura(int e,uint32_t f){
  for(int i=0;i<9;++i){
    int x=14+(i*59)%210,y=44+(i*23+f*(e==0?39:1))%87;
    uint16_t c=light[e];
    switch(e){
      case 0: ember(x,133,i%3,f);break;
      case 1: screen.drawCircle(x,y,2+i%4,c);screen.drawPixel(x-1,y-1,0xFFFF);break;
      case 2: screen.fillTriangle(x-4,y+3,x,y-4,x+4,y+3,base[e]);break;
      case 3: if((f+i)%5<2){screen.drawLine(x+3,y-6,x-2,y,c);screen.drawLine(x-2,y,x+2,y,c);screen.drawLine(x+2,y,x-3,y+6,c);}break;
      case 4: screen.fillEllipse(x,y,4,2,c);screen.drawLine(x-4,y+2,x+3,y-1,dark[e]);break;
      case 5: screen.drawFastHLine(x-3,y,7,c);screen.drawFastVLine(x,y-4,9,c);break;
    }
  }
}
void dragon(int x,int y,int stage,int e,bool curled,bool blink,uint32_t f,int &mx,int &my){
  int s=48+stage*6;
  auto X=[&](int a){return x+a*s/100;};auto Y=[&](int b){return y+b*s/100;};
  auto T=[&](int a,int b,int c,int d,int g,int h,uint16_t k){screen.fillTriangle(X(a),Y(b),X(c),Y(d),X(g),Y(h),k);};
  auto L=[&](int a,int b,int c,int d,uint16_t k){screen.drawLine(X(a),Y(b),X(c),Y(d),k);};
  auto O=[&](int a,int b,int rx,int ry,uint16_t k){screen.fillEllipse(X(a),Y(b),max(1,rx*s/100),max(1,ry*s/100),k);};
  const uint16_t b=base[e],d=dark[e],c=light[e];
  int h=curled?5:-17, hx=curled?16:21;
  int w=curled?-22:(-31-stage*2+int(f%6<3)*3);
  O(-3,32,curled?43:34,5,0x18E8);
  T(-14,12,-4,23,-38,curled?24:32,d);
  T(-16,15,-36,22,-51,curled?8:39,b);
  if(curled){O(-29,18,15,9,b);O(-17,25,18,6,b);}
  T(-4,1,-51,w,-19,w+6,d);
  T(-4,2,-52,w+11,-24,w+6,b);
  T(-4,2,-49,w+21,-22,w+13,d);
  T(-4,2,-40,w+29,-21,w+20,b);
  if(stage>=2)L(-4,1,-49,w+11,c);
  if(stage>=4)L(-4,1,-45,w+21,c);
  if(stage>=7)L(-4,1,-38,w+28,c);
  O(0,9,curled?29:20,curled?17:20,d);
  O(2,7,curled?27:19,curled?15:18,b);
  O(11,12,curled?17:10,12,c);
  if(!curled){T(11,8,20,9,29,18,d);T(-9,18,-19,31,-4,28,d);O(9,26,9,6,b);}
  if(stage>=1){T(hx-9,h-6,hx-19,h-19-stage,hx+1,h-9,c);}
  if(stage>=5){T(hx+1,h-8,hx-3,h-23,hx+9,h-8,d);}
  O(hx,h,stage==0?20:17,13,d); O(hx+1,h-2,stage==0?19:16,12,b);
  O(hx+15,h+4,12,7,b);O(hx+22,h+2,2,1,d);
  L(hx+10,h+8,hx+25,h+8,d);
  if(blink)L(hx+1,h,hx+10,h,d);
  else{O(hx+5,h-2,6,6,c);O(hx+7,h-2,2,5,0x0842);O(hx+4,h-4,2,1,0xFFFF);}
  for(int i=1;i<=stage;++i){
    int a=-15+((i-1)%5)*5,z=3+((i-1)/5)*6;
    L(a,z,a+2,z+2,c);L(a+2,z+2,a+4,z,d);
  }
  if(stage>=3)T(-15,1,-22,-9,-7,-5,c);
  if(stage>=6){T(hx-8,h+4,hx-18,h+9,hx-6,h+9,c);T(-28,23,-38,15,-34,26,c);}
  if(stage>=8)for(int j=0;j<3;++j)L(6+j*3,28,8+j*3,30,c);
  if(stage==9){L(hx-10,h-5,hx-2,h-10,c);L(hx-2,h-10,hx+4,h-6,c);}
  mx=X(hx+25);my=Y(h+8);
}
void loop(){
  uint32_t now=millis(), seconds=(now-clockAt)/1000;
  if(seconds){uint32_t old=pet.age;pet.age+=seconds; clockAt+=seconds*1000;
    if(old/60!=pet.age/60 || (old<Hatch && pet.age>=Hatch))store();}
  if(Mirror::enabled && now-Mirror::renewed>=3000){Mirror::enabled=false;++Mirror::expired;}
  while(MaxUsb.available()){
    char c=MaxUsb.read();bool born=pet.age>=Hatch;
    if(c=='M'){Mirror::enabled=true;Mirror::renewed=now;Mirror::lastKeepalive=now;++Mirror::keepalives;continue;}
    if(c=='D'||c=='d'){Mirror::diagnostic=(c=='D');continue;}
    if(c=='m'){Mirror::enabled=false;continue;}
    if(c=='K'){resetPet();return;}
    if(c=='H'){pet.heatAge=pet.age;pet.warmed=1;store();}
    else if(c=='E'){
      if(!born)pet.age=Hatch;
      else if((pet.age-Hatch)/Hour<9)pet.age=Hatch+((pet.age-Hatch)/Hour+1)*Hour;
      store();
    }else if(born && (c=='P'||c=='F'||c=='B'||c=='Z'||c=='N'||c=='W')){
      sleeping=c=='N'; action=c;actionAt=now;
    }
  }
  if(!screen.getBuffer()||now-frameAt<125)return;
  frameAt=now;
  uint32_t f=now/125, elapsed=now-actionAt;
  if(elapsed>=3000)action=0;
  uint32_t since=pet.age-pet.heatAge;
  int warmth=!pet.warmed || since>=2*Hour?0:since<=Hour?100:int((2*Hour-since)*100/Hour);
  const char* temp=warmth>=95?"Warm":warmth>0?"Cooling":"Cold";
  screen.fillScreen(0x0885);screen.setTextSize(2);
  char text[40];
  if(pet.age<Hatch){
    label(8,8,"Dragon Egg");screen.setTextSize(1);
    label(8,30,temp,warmth?0xFDC8:0x8E7F);
    int wobble=(pet.age>=Hatch-600 || (pet.warmed && since<5) || f%24<5)?int(f%5)-2:0;
    eggArt(94,wobble,warmth,f);
    unsigned left=(Hatch-pet.age+59)/60;
    snprintf(text,sizeof text,"Hatch in %uh %02um",left/60,left%60);label(8,150,text);
  }else{
    int stage=min(9,int((pet.age-Hatch)/Hour)),e=pet.element;
    if(!sleeping || e==5) aura(e,sleeping?f/4:f);
    snprintf(text,sizeof text,"%s Dragon",elements[e]);label(8,8,text,light[e]);screen.setTextSize(1);
    unsigned mins=(pet.age-Hatch)/60;
    snprintf(text,sizeof text,"Stage %d/10 | %uh %02um | %s",stage+1,mins/60,mins%60,temp);label(8,30,text);
    int mx,my;
    bool curled=sleeping && stage>=7;
    dragon(action=='Z'?94+int(f%9)*5:120,108-int(!sleeping && f%8<4)*3,stage,e,curled,sleeping||f%23==0,f,mx,my);
    if(stage>=3 && !warmth && !sleeping && f%32<11) for(int i=0;i<6;++i){
      int j=(f+i*2)%12;
      screen.fillCircle(mx+j*4,my-j/2+i%3,1+i%3,i%2?0xFD20:0xF920);
    }
    if(sleeping)label(mx+3,my-21,"Zzz",0xB6FF);
    if(action=='P'){
      screen.fillEllipse(mx-17,my-2,4,2,0xFB0E);
      int y=75-int(elapsed%1500)/55;
      screen.fillCircle(116,y,4,0xFA0D);screen.fillCircle(124,y,4,0xFA0D);
      screen.fillTriangle(112,y,128,y,120,y+9,0xFA0D);
    }
    if((action=='F'||action=='B') && elapsed<1500){
      int dx=(1500-elapsed)*53/1500,x=mx+dx,y=my-dx/2;
      screen.fillCircle(x,y,5,action=='F'?0xBFDF:0xB30A);
      screen.fillCircle(x-1,y-2,2,action=='F'?0xFFFF:0xFDCB);
      if(action=='B')screen.fillCircle(x+5,y+2,2,0xFFF1);
    }
    label(8,150,sleeping?"Sleeping":action=='F'?"Dragon pearl!":action=='B'?"Meat!":action=='P'?"Happy!":action=='Z'?"Zoomies!":stage==9?"Final form":"Evolves every powered-on hour");
  }
  show();
}
