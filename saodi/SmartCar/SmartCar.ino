#include <Arduino.h>
// START button: UNO D11 -- 4.7k -- normally-open BUTTON -- GND.
const byte runButtonPin=11, cleaningEnable=4;
// LM016L, HD44780 four-bit interface. RW is tied to GND.
class CarLCD {
  const byte rs=A1, en=A2;
  const byte data[4]={A3,A4,A5,11};
  void nibble(byte v){
    for(byte i=0;i<4;++i) digitalWrite(data[i],(v>>i)&1);
    digitalWrite(en,HIGH);delayMicroseconds(1);digitalWrite(en,LOW);delayMicroseconds(50);
  }
  void send(byte value,bool text){
    pinMode(runButtonPin,OUTPUT); // D11 drives LCD D7 only during writes.
    digitalWrite(rs,text);nibble(value>>4);nibble(value&15);
    pinMode(runButtonPin,INPUT_PULLUP); // E is low; sample the button while idle.
  }
public:
  void begin(byte,byte){
    pinMode(rs,OUTPUT);pinMode(en,OUTPUT);
    for(byte i=0;i<4;++i) pinMode(data[i],OUTPUT);
    digitalWrite(en,LOW);digitalWrite(rs,LOW);delay(50);
    nibble(3);delay(5);nibble(3);delayMicroseconds(200);nibble(3);nibble(2);
    send(0x28,false);send(0x0c,false);send(0x06,false);send(1,false);delay(2);
  }
  void setCursor(byte col,byte line){send(0x80|(line?0x40:0)|col,false);}
  void write(char c){send(c,true);}
} lcd;
const byte trig=12, echo=13, leftSwitch=0, rightSwitch=1;
const unsigned pulsesPerRev=24;
const unsigned long controlMs=100;
struct Wheel { byte pwm, a, b; float integral, previous, reference; };
Wheel left={5,7,8,0,0,0}, right={6,9,10,0,0,0};
volatile unsigned long countL=0, countR=0;
void onLeft(){ ++countL; }
void onRight(){ ++countR; }
enum Mode { FORWARD, TURN_RIGHT, TURN_LEFT, STOPPED };
void drive(Wheel &w,int output);
void resetPid(Wheel &w);
int speedMagnitudePid(Wheel &w,float rpm,float dt,int target);

Mode mode=STOPPED;
bool nearLatched=false;
unsigned long lastControl=0, lastDraw=0;
int demand=0;
const int knobOffAdc=12; // Bottom 1.2% reliably commands zero speed.
unsigned long recentLeft[5]={}, recentMs[5]={};
byte historyIndex=0;
int displayRpm=0;
void updateDisplayRpm(unsigned long pulses,unsigned long ms){
  recentLeft[historyIndex]=pulses;
  recentMs[historyIndex]=ms;
  historyIndex=(historyIndex+1)%5;
  unsigned long total=0, duration=0;
  for(byte j=0;j<5;++j){total+=recentLeft[j];duration+=recentMs[j];}
  displayRpm=(int)(60000.0f*total/(pulsesPerRev*(float)duration)+0.5f);
}
float measuredL=0;
long distanceCm=-1;

void drive(Wheel &w,int output){
  analogWrite(w.pwm,0);
  digitalWrite(w.a,output>0);
  digitalWrite(w.b,output<0);
  analogWrite(w.pwm,abs(output));
}
void resetPid(Wheel &w){ w.integral=0; w.previous=0; w.reference=0; }
int speedMagnitudePid(Wheel &w,float rpm,float dt,int target){
  w.reference+=0.3f*(target-w.reference);
  float e=w.reference-rpm;
  float trial=constrain(w.integral+e*dt,-500.0f,500.0f);
  float pd=4.0f*e+0.1f*(e-w.previous)/dt;
  float u=pd+0.5f*trial;
  if((u>=0 && u<=255)||(u>255 && e<0)||(u<0 && e>0)) w.integral=trial;
  w.previous=e;
  return (int)constrain(pd+0.5f*w.integral,0.0f,255.0f);
}
long readDistance(){
  digitalWrite(trig,LOW); delayMicroseconds(2);
  digitalWrite(trig,HIGH); delayMicroseconds(10); digitalWrite(trig,LOW);
  unsigned long us=pulseIn(echo,HIGH,30000UL);
  return us ? (long)(us/58) : -1;
}
// Quarter-turn target from differential-drive geometry (24 counts per wheel revolution).
const float wheelDiameterMm=60.0f, trackWidthMm=150.0f;
const unsigned turnPulses=lroundf(trackWidthMm*pulsesPerRev/(4.0f*wheelDiameterMm));
long lapCount=0;
const byte queueSize=16;
Mode requests[queueSize];
byte head=0, queued=0;
bool queueFull=false;
Mode activeTurn=STOPPED;
bool turning=false;
byte quietSamples=0;
unsigned long turnL=0,turnR=0;
byte rawKeys=0,stableKeys=0;
bool keyArmed=true, manualThisCycle=false;
unsigned long keySince=0;

void enqueueTurn(Mode direction);
void enqueueTurn(Mode direction){
  if(queued==queueSize){ queueFull=true; return; }
  requests[(head+queued)%queueSize]=direction;
  ++queued;
  if(direction==TURN_LEFT) --lapCount; else ++lapCount;
}
byte readKeys(){
  return (digitalRead(leftSwitch)==LOW?1:0) | (digitalRead(rightSwitch)==LOW?2:0);
}
void pollKeys(unsigned long now){
  byte keys=readKeys();
  if(keys!=rawKeys){rawKeys=keys;keySince=now;}
  if(now-keySince<30 || stableKeys==keys) return;
  stableKeys=keys;
  if(!keys){keyArmed=true;return;}
  if(keyArmed && keys!=3 && analogRead(A0)>knobOffAdc){
    enqueueTurn(keys==1?TURN_LEFT:TURN_RIGHT);
    manualThisCycle=true;
  }
  keyArmed=false; // A chord needs a full release before either key can trigger.
}
int turnOutput(Wheel &w,float rpm,float dt,unsigned long travelled,int sign){
  if(travelled>=turnPulses){resetPid(w);return 0;}
  int cap=turnPulses-travelled<=5?20:45;
  return sign*speedMagnitudePid(w,rpm,dt,min(demand,cap));
}
void row(byte n,const char *s){
  lcd.setCursor(0,n);byte k=0;
  while(*s && k<16){lcd.write(*s++);++k;}
  while(k++<16) lcd.write(' ');
}
bool running=false;
bool rawPressed=true, stablePressed=true;
unsigned long rawSince=0;

void pollRunButton(unsigned long now){
  bool pressed=digitalRead(runButtonPin)==LOW;
  if(pressed!=rawPressed){rawPressed=pressed; rawSince=now;}
  if(pressed==stablePressed || now-rawSince<30) return;
  stablePressed=pressed;
  if(!pressed) return; // one toggle per debounced press
  running=!running;
  lapCount=0; head=queued=0; queueFull=false; activeTurn=STOPPED;
  turning=false; turnL=turnR=0; quietSamples=0;
  rawKeys=stableKeys=readKeys(); keyArmed=!rawKeys; manualThisCycle=false;
  keySince=now;
  drive(left,0); drive(right,0);
  digitalWrite(cleaningEnable,LOW);
  mode=STOPPED; resetPid(left); resetPid(right);
  nearLatched=false;
  noInterrupts(); countL=countR=0; interrupts();
  memset(recentLeft,0,sizeof(recentLeft)); memset(recentMs,0,sizeof(recentMs));
  displayRpm=0; historyIndex=0; lastControl=now;
  row(0,running?"RUN ENABLED":"STANDBY");
  row(1,running?"Checking range":"Press to start");
}
void setup(){
  digitalWrite(cleaningEnable,LOW);pinMode(cleaningEnable,OUTPUT);
  pinMode(leftSwitch,INPUT_PULLUP);pinMode(rightSwitch,INPUT_PULLUP);
  pinMode(trig,OUTPUT);pinMode(echo,INPUT);
  Wheel *wheels[2]={&left,&right}; for(Wheel *w : wheels){pinMode(w->pwm,OUTPUT);pinMode(w->a,OUTPUT);pinMode(w->b,OUTPUT);drive(*w,0);}
  pinMode(2,INPUT);pinMode(3,INPUT);
  attachInterrupt(digitalPinToInterrupt(2),onLeft,RISING);
  attachInterrupt(digitalPinToInterrupt(3),onRight,RISING);
  lcd.begin(16,2);row(0,"STANDBY");row(1,"Press to start");lastControl=millis();
}
void loop(){
  unsigned long now=millis();
  pollRunButton(now);
  if(!running) return;
  pollKeys(now);
  unsigned long elapsed=now-lastControl;
  if(elapsed<controlMs) return;
  lastControl=now;
  noInterrupts();unsigned long l=countL,r=countR;countL=countR=0;interrupts();
  float dt=elapsed*0.001f;
  measuredL=l*60.0f/(pulsesPerRev*dt);
  float measuredR=r*60.0f/(pulsesPerRev*dt);
  updateDisplayRpm(l,elapsed);
  const int adc=analogRead(A0);
  demand=adc<=knobOffAdc?0:1+map(adc,knobOffAdc+1,1023,0,199);
  distanceCm=readDistance();
  bool chord=rawKeys==3 || stableKeys==3;
  if(distanceCm>=30) nearLatched=false;
  else if(distanceCm>=0 && !nearLatched && demand && !chord){
    nearLatched=true;
    if(!manualThisCycle && !stableKeys && !rawKeys) enqueueTurn(TURN_RIGHT);
  }
  manualThisCycle=false;

  // Include the preceding interval, including any coast after a stop command.
  if(turning){
    turnL+=l; turnR+=r;
    if(turnL>=turnPulses && turnR>=turnPulses){
      activeTurn=STOPPED; turning=false; quietSamples=0;
    }
  }
  if(activeTurn==STOPPED && queued && demand && !chord){
    activeTurn=requests[head]; head=(head+1)%queueSize; --queued;
    turnL=turnR=0; quietSamples=0; turning=false;
  }
  Mode next=STOPPED;
  if(activeTurn!=STOPPED){
    // Remove forward or previous-turn coast from the new angle measurement.
    if(!turning){
      if(l || r || mode!=STOPPED) quietSamples=0;
      else if(++quietSamples>=2) turning=true;
    }
    if(demand && !chord && turning) next=activeTurn;
  }else if(demand && !chord && distanceCm>=30){
    next=FORWARD;
  }
  if(next!=mode){resetPid(left);resetPid(right);mode=next;}
  int leftPwm=0,rightPwm=0;
  if(mode==FORWARD){
    leftPwm=speedMagnitudePid(left,measuredL,dt,demand);
    rightPwm=speedMagnitudePid(right,measuredR,dt,demand);
  }else if(mode==TURN_LEFT || mode==TURN_RIGHT){
    leftPwm=turnOutput(left,measuredL,dt,turnL,mode==TURN_LEFT?-1:1);
    rightPwm=turnOutput(right,measuredR,dt,turnR,mode==TURN_RIGHT?-1:1);
  }
  drive(left,leftPwm);drive(right,rightPwm);
  digitalWrite(cleaningEnable,mode==STOPPED?LOW:HIGH);
  if(now-lastDraw>=200){
    lastDraw=now; char buf[24];
    snprintf(buf,sizeof(buf),"T:%3d A:%3d",mode==STOPPED?0:demand,displayRpm);row(0,buf);
    const char *state="STOP";
    if(queueFull){state="FULL";queueFull=false;}
    else if(demand && !chord && activeTurn!=STOPPED) state=activeTurn==TURN_LEFT?"LEFT":"RIGHT";
    else if(mode==FORWARD) state="FWD";
    else if(distanceCm<0) state="ECHO?";
    snprintf(buf,sizeof(buf),"N:%ld %s",lapCount,state);row(1,buf);
  }
}
