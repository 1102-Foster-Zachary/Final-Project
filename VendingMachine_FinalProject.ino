

#include <Arduino.h>
#include <avr/io.h>
#include <avr/interrupt.h>


struct Button;
enum State : uint8_t;

const uint8_t START=18, OFF=25, RESTART=27, PIR=A3;
const uint8_t LEDON=9, LEDIDLE=8, LEDOFF=53, LEDERR=49;
const uint8_t ROW[4]={31,33,35,37}, COL[4]={39,41,43,45};
const uint8_t RS=11, EN=12, D4=5, D5=4, D6=3, D7=2;
const uint8_t SERVO=47, MOTOR[4]={52,50,48,46};

struct PinReg { volatile uint8_t *ddr,*port,*input; uint8_t mask; };
bool pinReg(uint8_t n, PinReg &p) {
  switch(n) {
    case 2:p={&DDRE,&PORTE,&PINE,_BV(4)};return true;
    case 3:p={&DDRE,&PORTE,&PINE,_BV(5)};return true;
    case 4:p={&DDRG,&PORTG,&PING,_BV(5)};return true;
    case 5:p={&DDRE,&PORTE,&PINE,_BV(3)};return true;
    case 8:p={&DDRH,&PORTH,&PINH,_BV(5)};return true;
    case 9:p={&DDRH,&PORTH,&PINH,_BV(6)};return true;
    case 11:p={&DDRB,&PORTB,&PINB,_BV(5)};return true;
    case 12:p={&DDRB,&PORTB,&PINB,_BV(6)};return true;
    case 18:p={&DDRD,&PORTD,&PIND,_BV(3)};return true;
    case 25:p={&DDRA,&PORTA,&PINA,_BV(3)};return true;
    case 27:p={&DDRA,&PORTA,&PINA,_BV(5)};return true;
    case 31:p={&DDRC,&PORTC,&PINC,_BV(6)};return true;
    case 33:p={&DDRC,&PORTC,&PINC,_BV(4)};return true;
    case 35:p={&DDRC,&PORTC,&PINC,_BV(2)};return true;
    case 37:p={&DDRC,&PORTC,&PINC,_BV(0)};return true;
    case 39:p={&DDRG,&PORTG,&PING,_BV(2)};return true;
    case 41:p={&DDRG,&PORTG,&PING,_BV(0)};return true;
    case 43:p={&DDRL,&PORTL,&PINL,_BV(6)};return true;
    case 45:p={&DDRL,&PORTL,&PINL,_BV(4)};return true;
    case 46:p={&DDRL,&PORTL,&PINL,_BV(3)};return true;
    case 47:p={&DDRL,&PORTL,&PINL,_BV(2)};return true;
    case 48:p={&DDRL,&PORTL,&PINL,_BV(1)};return true;
    case 49:p={&DDRL,&PORTL,&PINL,_BV(0)};return true;
    case 50:p={&DDRB,&PORTB,&PINB,_BV(3)};return true;
    case 52:p={&DDRB,&PORTB,&PINB,_BV(1)};return true;
    case 53:p={&DDRB,&PORTB,&PINB,_BV(0)};return true;
    default:return false;
  }
}
void out(uint8_t n){PinReg p;if(pinReg(n,p))*p.ddr|=p.mask;}
void inPullup(uint8_t n){PinReg p;if(pinReg(n,p)){*p.ddr&=~p.mask;*p.port|=p.mask;}}
void writePin(uint8_t n,bool v){PinReg p;if(pinReg(n,p)){if(v)*p.port|=p.mask;else *p.port&=~p.mask;}}
bool readPin(uint8_t n){PinReg p;if(!pinReg(n,p))return true;return (*p.input&p.mask)!=0;}


void pirInit(){DDRF&=~_BV(3);PORTF&=~_BV(3);}
bool motion(){return (PINF&_BV(3))!=0;}


void lcdPulse(){writePin(EN,true);for(volatile uint8_t i=0;i<30;i++){}writePin(EN,false);for(volatile uint8_t i=0;i<30;i++){}}
void lcdNib(uint8_t v){writePin(D4,v&1);writePin(D5,v&2);writePin(D6,v&4);writePin(D7,v&8);lcdPulse();}
void lcdSend(uint8_t v,bool data){writePin(RS,data);lcdNib(v>>4);lcdNib(v&15);}
void lcdCmd(uint8_t v){lcdSend(v,false);unsigned long t=millis();while(millis()-t<2){}}
void lcdChar(char c){lcdSend((uint8_t)c,true);}
void lcdPrint(const char *s){while(*s)lcdChar(*s++);}
void lcdClear(){lcdCmd(1);}
void lcdAt(uint8_t c,uint8_t r){lcdCmd(0x80+(r?0x40:0)+c);}
void lcdNum(unsigned int n){char b[6];uint8_t k=0;if(!n){lcdChar('0');return;}while(n&&k<6){b[k++]='0'+n%10;n/=10;}while(k)lcdChar(b[--k]);}
void lcdInit(){
  out(RS);out(EN);out(D4);out(D5);out(D6);out(D7);writePin(RS,false);writePin(EN,false);
  unsigned long t=millis();while(millis()-t<50){}
  lcdNib(3);t=millis();while(millis()-t<5){}
  lcdNib(3);t=millis();while(millis()-t<2){}
  lcdNib(3);lcdNib(2);lcdCmd(0x28);lcdCmd(0x0C);lcdCmd(0x06);lcdClear();
}


void adcInit(){ADMUX=_BV(REFS0)|3;ADCSRA=_BV(ADEN)|_BV(ADPS2)|_BV(ADPS1)|_BV(ADPS0);}
uint16_t readA3(){ADMUX=(ADMUX&0xF0)|3;ADCSRA|=_BV(ADSC);while(ADCSRA&_BV(ADSC)){}return ADC;}


volatile uint16_t servoCompare=2000;
ISR(TIMER5_OVF_vect){PORTL|=_BV(2);}
ISR(TIMER5_COMPA_vect){PORTL&=~_BV(2);}
void servoInit(){out(SERVO);writePin(SERVO,false);TCCR5A=_BV(WGM51);TCCR5B=_BV(WGM53)|_BV(WGM52)|_BV(CS51);ICR5=39999;OCR5A=servoCompare;TIMSK5|=_BV(TOIE5)|_BV(OCIE5A);}
void servoUs(uint16_t us){if(us<900)us=900;if(us>2100)us=2100;uint8_t s=SREG;cli();servoCompare=us*2;OCR5A=servoCompare;SREG=s;}
bool servoOpen=false;unsigned long servoClose=0;
void acceptMoney(){servoUs(1900);servoOpen=true;servoClose=millis()+700;}
void updateServo(){if(servoOpen&&(long)(millis()-servoClose)>=0){servoUs(1000);servoOpen=false;}}


const uint8_t SEQ[8]={1,3,2,6,4,12,8,9};
int8_t stepIndex=0,stepDir=1;long motorPosition=0,stepsLeft=0;
unsigned long lastStep=0;const long DISPENSE_STEPS=512;
void motorInit(){for(uint8_t i=0;i<4;i++){out(MOTOR[i]);writePin(MOTOR[i],false);}}
void motorOff(){for(uint8_t i=0;i<4;i++)writePin(MOTOR[i],false);}
void motorPattern(uint8_t p){for(uint8_t i=0;i<4;i++)writePin(MOTOR[i],p&_BV(i));}
void motorStart(long n,int8_t d){stepsLeft=n;stepDir=d;lastStep=millis();}
bool motorUpdate(){
  if(stepsLeft<=0){motorOff();return true;}
  if(millis()-lastStep<3)return false;lastStep=millis();
  stepIndex+=stepDir;if(stepIndex<0)stepIndex=7;if(stepIndex>7)stepIndex=0;
  motorPattern(SEQ[stepIndex]);motorPosition+=stepDir;--stepsLeft;
  if(!stepsLeft){motorOff();return true;}return false;
}


const char KEY[4][4]={{'1','2','3','A'},{'4','5','6','B'},{'7','8','9','C'},{'*','0','#','D'}};
void keypadInit(){for(uint8_t i=0;i<4;i++){out(ROW[i]);writePin(ROW[i],true);inPullup(COL[i]);}}
char getKey(){
  static bool held=false;
  for(uint8_t r=0;r<4;r++){
    for(uint8_t i=0;i<4;i++)writePin(ROW[i],true);
    writePin(ROW[r],false);
    for(uint8_t c=0;c<4;c++)if(!readPin(COL[c])){if(!held){held=true;return KEY[r][c];}return 0;}
  }
  held=false;return 0;
}


struct Button{uint8_t pin;bool raw,stable;unsigned long changed;};
Button offBtn={OFF,true,true,0},restartBtn={RESTART,true,true,0};
bool pressed(Button &b){
  bool v=readPin(b.pin);unsigned long t=millis();
  if(v!=b.raw){b.raw=v;b.changed=t;}
  if(t-b.changed>=30&&v!=b.stable){b.stable=v;return !v;}return false;
}

enum State:uint8_t{S_OFF,S_IDLE,S_ACTIVE,S_ERROR,S_FORWARD,S_PAUSE,S_RETURN,S_SHUTDOWN_RETURN};
volatile bool startFlag=false;
ISR(INT3_vect){startFlag=true;}
State state=S_OFF;
unsigned int credit=0,price=0;
char itemCode[3]={'\0','\0','\0'};uint8_t codeLen=0;
bool lastMotion=false;
unsigned long pauseUntil=0,lastUptime=0;

void clearCode(){itemCode[0]=itemCode[1]='\0';codeLen=0;}
void ledsOff(){writePin(LEDON,false);writePin(LEDIDLE,false);writePin(LEDOFF,false);writePin(LEDERR,false);}
const char* stateName(State s){
  switch(s){case S_OFF:return "OFF";case S_IDLE:return "IDLE";case S_ACTIVE:return "ACTIVE";case S_ERROR:return "ERROR";case S_FORWARD:return "DISPENSING";case S_PAUSE:return "DISPENSED / WAITING";case S_RETURN:return "MOTOR RETURNING";case S_SHUTDOWN_RETURN:return "SHUTDOWN RETURN";default:return "UNKNOWN";}
}
void setState(State s){
  state=s;ledsOff();
  if(s==S_OFF)writePin(LEDOFF,true);else if(s==S_IDLE)writePin(LEDIDLE,true);else if(s==S_ERROR)writePin(LEDERR,true);else writePin(LEDON,true);
  Serial.print(F("[STATE] "));Serial.println(stateName(s));
}
void readyScreen(){lcdClear();lcdAt(0,0);lcdPrint("Machine ready");lcdAt(0,1);lcdPrint("Waiting for PIR");}
void activeScreen(){lcdClear();lcdAt(0,0);lcdPrint("Credit: $");lcdNum(credit);lcdAt(0,1);lcdPrint("Enter item code");}
void showError(const char *s){Serial.print(F("[ERROR] "));Serial.println(s);setState(S_ERROR);lcdClear();lcdAt(0,0);lcdPrint("ERROR");lcdAt(0,1);lcdPrint(s);}
void dispense(){Serial.print(F("[DISPENSE] Starting item code "));Serial.println(itemCode);Serial.print(F("[DISPENSE] Price: $"));Serial.println(price);lcdClear();lcdAt(0,0);lcdPrint("Dispensing...");lcdAt(0,1);lcdPrint("Please wait");setState(S_FORWARD);motorStart(DISPENSE_STEPS,1);}
void checkCode(){
  unsigned int n=(itemCode[0]-'0')*10+(itemCode[1]-'0');
  Serial.print(F("[KEYPAD] Entered item code: "));Serial.println(n);
  if(n==11)price=1;else if(n==22)price=2;else if(n==33)price=3;
  else{clearCode();showError("Invalid item code");return;}
  if(credit>=price)dispense();
  else{lcdClear();lcdAt(0,0);lcdPrint("Price: $");lcdNum(price);lcdAt(0,1);lcdPrint("Need more credit");clearCode();}
}
void keypadTask(){
  char k=getKey();
  if(k>='0'&&k<='9'&&codeLen<2){
    itemCode[codeLen++]=k;itemCode[codeLen]='\0';
    lcdAt(0,1);lcdPrint("Code: ");lcdChar(itemCode[0]);lcdChar(codeLen==2?itemCode[1]:'_');lcdPrint("          ");
    if(codeLen==2)checkCode();
  }else if(k=='*'){clearCode();activeScreen();}
}

void setup(){
  cli();
  inPullup(START);inPullup(OFF);inPullup(RESTART);
  out(LEDON);out(LEDIDLE);out(LEDOFF);out(LEDERR);
  pirInit();adcInit();lcdInit();keypadInit();motorInit();servoInit();
  EICRA=(EICRA&~(_BV(ISC30)|_BV(ISC31)))|_BV(ISC31);
  EIFR=_BV(INTF3);EIMSK|=_BV(INT3);
  sei();
  Serial.begin(9600);
  Serial.println(F("\r\n=== VENDING MACHINE STARTUP ==="));
  Serial.println(F("Serial Monitor ready - 9600 baud"));
  Serial.println(F("PIR A3 is used as a demo $1 credit input."));
  servoUs(1000);setState(S_OFF);
  lcdClear();lcdAt(0,0);lcdPrint("Vending machine");lcdAt(0,1);lcdPrint("Press START");
}

void loop(){
  unsigned long now=millis();

  if(pressed(offBtn)){
    Serial.println(F("[BUTTON] OFF pressed"));
    servoUs(1000);servoOpen=false;clearCode();
    if(motorPosition>0&&state!=S_RETURN&&state!=S_SHUTDOWN_RETURN){
      setState(S_SHUTDOWN_RETURN);motorStart(motorPosition,-1);
      lcdClear();lcdAt(0,0);lcdPrint("Shutting down");lcdAt(0,1);lcdPrint("Motor returning");
    }else if(state!=S_RETURN&&state!=S_SHUTDOWN_RETURN){
      stepsLeft=0;motorOff();credit=price=0;setState(S_OFF);
      lcdClear();lcdAt(0,0);lcdPrint("Machine OFF");
    }else setState(S_SHUTDOWN_RETURN);
  }

  bool startEvent=false;uint8_t old=SREG;cli();
  if(startFlag){startEvent=true;startFlag=false;}SREG=old;
  if(startEvent&&state==S_OFF){
    Serial.println(F("[BUTTON] START pressed"));
    credit=price=0;clearCode();lastMotion=false;lastUptime=now;
    setState(S_IDLE);readyScreen();
  }
  if(pressed(restartBtn)&&state==S_ERROR){
    Serial.println(F("[BUTTON] RESTART pressed - clearing error"));
    credit=price=0;clearCode();lastMotion=false;setState(S_IDLE);readyScreen();
  }

  if(state==S_IDLE||state==S_ACTIVE){
    bool m=motion();
    if(state==S_IDLE&&m){Serial.println(F("[SENSOR] Motion detected - machine active"));setState(S_ACTIVE);credit=0;lastMotion=false;activeScreen();}
    if(state==S_ACTIVE){
      if(m&&!lastMotion){++credit;Serial.print(F("[CREDIT] Accepted demo credit. Total: $"));Serial.println(credit);acceptMoney();lcdClear();lcdAt(0,0);lcdPrint("Credit accepted");lcdAt(0,1);lcdPrint("$");lcdNum(credit);}
      lastMotion=m;keypadTask();
    }
  }

  updateServo();

  if(state==S_FORWARD&&motorUpdate()){
    Serial.println(F("[DISPENSE] Motor cycle complete; item dispensed"));
    setState(S_PAUSE);pauseUntil=millis()+10000UL;
    lcdClear();lcdAt(0,0);lcdPrint("Item dispensed");lcdAt(0,1);lcdPrint("Returning soon");
  }
  if(state==S_PAUSE&&(long)(millis()-pauseUntil)>=0){
    Serial.println(F("[MOTOR] Returning to home position"));
    setState(S_RETURN);motorStart(motorPosition,-1);
  }
  if(state==S_RETURN&&motorUpdate()){
    Serial.println(F("[COMPLETE] Dispense cycle finished; machine ready"));
    credit=price=0;clearCode();lastMotion=false;setState(S_IDLE);readyScreen();
  }
  if(state==S_SHUTDOWN_RETURN&&motorUpdate()){
    Serial.println(F("[SHUTDOWN] Motor returned; machine is off"));
    credit=price=0;clearCode();setState(S_OFF);lcdClear();lcdAt(0,0);lcdPrint("Machine OFF");
  }


  if(state!=S_OFF&&millis()-lastUptime>=60000UL){
    lastUptime=millis();Serial.print(F("[STATUS] Uptime minutes: "));Serial.print(lastUptime/60000UL);Serial.print(F(" | Credit: $"));Serial.println(credit);lcdClear();lcdAt(0,0);lcdPrint("Uptime min: ");lcdNum((unsigned int)(lastUptime/60000UL));
    lcdAt(0,1);lcdPrint("Credit: $");lcdNum(credit);
  }
}
