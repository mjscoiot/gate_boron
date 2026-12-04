/* 
 * Project gate_boron
 * Author: Matt Stephens
 * Date: 10-06-2025
 * Fixed issues with wiegand library in preparation for adding package box contacts
 */

// Include Particle Device OS APIs
#include "Particle.h"
#include "application.h"
#include "BeaconScanner.h"

// Let Device OS manage the connection to the Particle Cloud
//STARTUP(Cellular.setCredentials("super")); 
SYSTEM_MODE(AUTOMATIC);
STARTUP(System.enableFeature(FEATURE_RESET_INFO)); //needed for System.resetReason() after a panic
//SYSTEM_MODE(MANUAL);

// Show system, cloud connectivity, and application logs over USB
// View logs with CLI using 'particle serial monitor --follow'
SerialLogHandler logHandler(LOG_LEVEL_TRACE);

//load wiegand library for keycards
//below was wiegand.h
class WIEGAND {

public:
	WIEGAND();
	void begin();
	void begin(int pinD0, int pinIntD0, int pinD1, int pinIntD1);
	bool available();
	unsigned long getCode();
	int getWiegandType();
	unsigned long getGlitchCount();		// edges rejected as too short to be real bits
	unsigned long getNoiseFrameCount();	// frames rejected for bits arriving too close together
	unsigned long getEdgeCount();		// every interrupt edge seen, including glitches
	unsigned long getStormCount();		// times interrupts were suspended for an edge storm
	bool isSuspended();					// true while interrupts are suspended

private:
	static void ReadD0();
	static void ReadD1();
	static bool DoWiegandConversion ();
	static unsigned long GetCardId (volatile unsigned long *codehigh, volatile unsigned long *codelow, char bitlength);
	static void CheckBitTiming();
	static bool IsGlitch(int pin);
	static void StormGuard();

	static int						_pinD0;
	static int						_pinD1;
	static int						_pinIntD0;
	static int						_pinIntD1;
	static volatile unsigned long 	_edgeCount;
	static unsigned long			_stormCount;
	static unsigned long			_windowStart;
	static unsigned long			_windowEdgeBase;
	static bool						_suspended;
	static unsigned long			_suspendStart;
	static volatile unsigned long 	_glitchCount;
	static volatile unsigned long 	_noiseFrameCount;
	static volatile unsigned long 	_lastBitMicros;
	static volatile bool			_noisyFrame;
	static volatile unsigned long 	_cardTempHigh;
	static volatile unsigned long 	_cardTemp;
	static volatile unsigned long 	_lastWiegand;
	static volatile int				_bitCount;	
	static int				_wiegandType;
	static unsigned long	_code;
};

//#include "wiegand.h" --- below was wiegand.cpp

//Noise filter: the Wiegand spec puts bits at least 200us apart (typically 1-2ms).
//Any frame with two bits closer together than this is treated as noise and discarded.
#define WIEGAND_MIN_BIT_INTERVAL_US 150

//Glitch filter: a real Wiegand bit holds the line low for 20-100us (typically ~50us).
//The interrupt checks that the line is still low when it runs (a few us after the edge);
//if it has already gone high again, the edge was a noise spike and is ignored.
//No delay is used in the interrupt - under heavy noise that starves Device OS.

//Storm guard: a valid 34-bit card frame is at most 34 edges, and frames are well apart.
//If more than WIEGAND_STORM_EDGES edges arrive within WIEGAND_STORM_WINDOW_MS, the keypad
//interrupts are detached for WIEGAND_STORM_SUSPEND_MS so noise cannot swamp the processor.
#define WIEGAND_STORM_EDGES 200
#define WIEGAND_STORM_WINDOW_MS 100
#define WIEGAND_STORM_SUSPEND_MS 2000

int WIEGAND::_pinD0=D2;
int WIEGAND::_pinD1=D3;
int WIEGAND::_pinIntD0=D2;
int WIEGAND::_pinIntD1=D3;
volatile unsigned long WIEGAND::_edgeCount=0;
unsigned long WIEGAND::_stormCount=0;
unsigned long WIEGAND::_windowStart=0;
unsigned long WIEGAND::_windowEdgeBase=0;
bool WIEGAND::_suspended=false;
unsigned long WIEGAND::_suspendStart=0;
volatile unsigned long WIEGAND::_glitchCount=0;
volatile unsigned long WIEGAND::_noiseFrameCount=0;
volatile unsigned long WIEGAND::_lastBitMicros=0;
volatile bool WIEGAND::_noisyFrame=false;
volatile unsigned long WIEGAND::_cardTempHigh=0;
volatile unsigned long WIEGAND::_cardTemp=0;
volatile unsigned long WIEGAND::_lastWiegand=0;
unsigned long WIEGAND::_code=0;
volatile int WIEGAND::_bitCount=0;	
int WIEGAND::_wiegandType=0;

WIEGAND::WIEGAND()
{
}

unsigned long WIEGAND::getCode()
{
	return _code;
}

int WIEGAND::getWiegandType()
{
	return _wiegandType;
}

unsigned long WIEGAND::getGlitchCount()
{
	return _glitchCount;
}

unsigned long WIEGAND::getNoiseFrameCount()
{
	return _noiseFrameCount;
}

unsigned long WIEGAND::getEdgeCount()
{
	return _edgeCount;
}

unsigned long WIEGAND::getStormCount()
{
	return _stormCount;
}

bool WIEGAND::isSuspended()
{
	return _suspended;
}

//called from loop (not interrupt context): detach the keypad interrupts during an
//edge storm, and reattach them once the suspend period has passed
void WIEGAND::StormGuard()
{
	unsigned long now = millis();
	if (_suspended)
	{
		if (now - _suspendStart >= WIEGAND_STORM_SUSPEND_MS)
		{
			noInterrupts();
			_bitCount = 0;
			_cardTemp = 0;
			_cardTempHigh = 0;
			_noisyFrame = false;
			interrupts();
			_suspended = false;
			_windowStart = now;
			_windowEdgeBase = _edgeCount;
			attachInterrupt(_pinIntD0, ReadD0, FALLING);
			attachInterrupt(_pinIntD1, ReadD1, FALLING);
		}
		return;
	}
	if (_edgeCount - _windowEdgeBase > WIEGAND_STORM_EDGES)
	{
		detachInterrupt(_pinIntD0);
		detachInterrupt(_pinIntD1);
		_suspended = true;
		_suspendStart = now;
		_stormCount++;
		return;
	}
	if (now - _windowStart >= WIEGAND_STORM_WINDOW_MS)
	{
		_windowStart = now;
		_windowEdgeBase = _edgeCount;
	}
}

bool WIEGAND::available()
{
	bool ret;
	StormGuard();
	if (_suspended) return false;
    noInterrupts();
	ret=DoWiegandConversion();
	interrupts();
	return ret;
}

void WIEGAND::begin()
{
  begin(D2,D2,D3,D3);
}

void WIEGAND::begin(int pinD0, int pinIntD0, int pinD1, int pinIntD1)
{
	_lastWiegand = 0;
	_cardTempHigh = 0;
	_cardTemp = 0;
	_code = 0;
	_wiegandType = 0;
	_bitCount = 0;
	_pinD0 = pinD0;
	_pinD1 = pinD1;
	_pinIntD0 = pinIntD0;
	_pinIntD1 = pinIntD1;
	_windowStart = millis();
	_windowEdgeBase = _edgeCount;
	pinMode(pinD0, INPUT);					// Set D0 pin as input
	pinMode(pinD1, INPUT);					// Set D1 pin as input
	attachInterrupt(pinIntD0, ReadD0, FALLING);	// Hardware interrupt - high to low pulse
	attachInterrupt(pinIntD1, ReadD1, FALLING);	// Hardware interrupt - high to low pulse
}

//called at the start of each bit interrupt: flag the frame as noise if this bit
//arrived too soon after the previous one
void WIEGAND::CheckBitTiming()
{
	unsigned long now = micros();
	if (_bitCount > 0 && (now - _lastBitMicros) < WIEGAND_MIN_BIT_INTERVAL_US)
		_noisyFrame = true;
	_lastBitMicros = now;
}

//called at the start of each bit interrupt: true if the line has already returned
//high, meaning the edge was too short to be a real Wiegand bit
bool WIEGAND::IsGlitch(int pin)
{
	_edgeCount++;
	if (pinReadFast(pin) != LOW)
	{
		_glitchCount++;
		return true;
	}
	return false;
}

void WIEGAND::ReadD0 ()
{
	if (IsGlitch(_pinD0)) return;
	CheckBitTiming();
	_bitCount++;				// Increament bit count for Interrupt connected to D0
	if (_bitCount>31)			// If bit count more than 31, process high bits
	{
		_cardTempHigh |= ((0x80000000 & _cardTemp)>>31);	//	shift value to high bits
		_cardTempHigh <<= 1;
		_cardTemp <<=1;
	}
	else
	{
		_cardTemp <<= 1;		// D0 represent binary 0, so just left shift card data
	}
	_lastWiegand = millis();	// Keep track of last wiegand bit received
}

void WIEGAND::ReadD1()
{
	if (IsGlitch(_pinD1)) return;
	CheckBitTiming();
	_bitCount ++;				// Increment bit count for Interrupt connected to D1
	if (_bitCount>31)			// If bit count more than 31, process high bits
	{
		_cardTempHigh |= ((0x80000000 & _cardTemp)>>31);	// shift value to high bits
		_cardTempHigh <<= 1;
		_cardTemp |= 1;
		_cardTemp <<=1;
	}
	else
	{
		_cardTemp |= 1;			// D1 represent binary 1, so OR card data with 1 then
		_cardTemp <<= 1;		// left shift card data
	}
	_lastWiegand = millis();	// Keep track of last wiegand bit received
}

unsigned long WIEGAND::GetCardId (volatile unsigned long *codehigh, volatile unsigned long *codelow, char bitlength)
{
	unsigned long cardID=0;

	if (bitlength==26)								// EM tag
		cardID = (*codelow & 0x1FFFFFE) >>1;

	if (bitlength==34)								// Mifare 
	{
		*codehigh = *codehigh & 0x03;				// only need the 2 LSB of the codehigh
		*codehigh <<= 30;							// shift 2 LSB to MSB		
		*codelow >>=1;
		cardID = *codehigh | *codelow;
	}
	return cardID;
}

char translateEnterEscapeKeyPress(char originalKeyPress) {
    switch(originalKeyPress) {
        case 0x0b:        // 11 - # key on most keypads
            return 0x0d;  // 13 or ASCII ENTER

        case 0x0a:        // 10 - * key on most keypads
            return 0x1b;  // 27 or ASCII ESCAPE

        default:
            return originalKeyPress;
    }
}

bool WIEGAND::DoWiegandConversion ()
{
	unsigned long cardID;
	unsigned long sysTick = millis();
	
	if ((sysTick - _lastWiegand) > 25)								// if no more signal coming through after 25ms
	{
		if (_noisyFrame)			// bits arrived faster than a real reader sends them - discard as noise
		{
			_noisyFrame = false;
			_noiseFrameCount++;
			_lastWiegand = sysTick;
			_bitCount = 0;
			_cardTemp = 0;
			_cardTempHigh = 0;
			return false;
		}
		if ((_bitCount==26) || (_bitCount==34) || (_bitCount==8) || (_bitCount==4)) 	// bitCount for keypress=4 or 8, Wiegand 26=26, Wiegand 34=34
		{
			_cardTemp >>= 1;			// shift right 1 bit to get back the real value - interrupt done 1 left shift in advance
			if (_bitCount>32)			// bit count more than 32 bits, shift high bits right to make adjustment
				_cardTempHigh >>= 1;	

			if((_bitCount==26) || (_bitCount==34))		// wiegand 26 or wiegand 34
			{
				cardID = GetCardId (&_cardTempHigh, &_cardTemp, _bitCount);
				_wiegandType=_bitCount;
				_bitCount=0;
				_cardTemp=0;
				_cardTempHigh=0;
				_code=cardID;
				return true;				
			}
			else if (_bitCount==8)		// keypress wiegand with integrity
			{
				// 8-bit Wiegand keyboard data, high nibble is the "NOT" of low nibble
				// eg if key 1 pressed, data=E1 in binary 11100001 , high nibble=1110 , low nibble = 0001 
				char highNibble = (_cardTemp & 0xf0) >>4;
				char lowNibble = (_cardTemp & 0x0f);
				_wiegandType=_bitCount;					
				_bitCount=0;
				_cardTemp=0;
				_cardTempHigh=0;
				
				if (lowNibble == (~highNibble & 0x0f))		// check if low nibble matches the "NOT" of high nibble.
                {
                    _code = (int)translateEnterEscapeKeyPress(lowNibble);
					return true;
				}

                // TODO: Handle validation failure case!
			}
            else if (4 == _bitCount) {
                // 4-bit Wiegand codes have no data integrity check so we just
                // read the LOW nibble.
                _code = (int)translateEnterEscapeKeyPress(_cardTemp & 0x0000000F);

                _wiegandType = _bitCount;
                _bitCount = 0;
                _cardTemp = 0;
                _cardTempHigh = 0;

                return true;
            }
		}
		else
		{
			// well time over 25 ms and bitCount !=8 , !=26, !=34 , must be noise or nothing then.
			_lastWiegand=sysTick;
			_bitCount=0;			
			_cardTemp=0;
			_cardTempHigh=0;
			return false;
		}	
	}
	else
		return false;
  return false;
}
// END WIEGAND IMPORTED CODE LIBRARY -----------------------------------------------------------------------------------------------------------------
WIEGAND wg;

//keypad code buffer - holds last 4 digits, published when # is pressed
#define KEYPAD_BUF_LEN 4
//# key value after translateEnterEscapeKeyPress(): raw 0x0B -> 13 (ENTER).
//(* key is raw 0x0A -> 27 and is ignored.)
#define KEYPAD_SUBMIT_KEY 13
#define KEYPAD_IGNORE_KEY 27
char keypadBuf[KEYPAD_BUF_LEN + 1] = "";
int keypadLen = 0;
//keypad noise diagnostics, summarised in the 5 minute heartbeat as "keypad_noise"
unsigned long keypadUnknownCount = 0; //non-digit, non-#, non-* key values this interval
unsigned long keypadUnknownLast = 0; //most recent such value
unsigned long lastGlitchCount = 0; //glitch total at last heartbeat
unsigned long lastNoiseFrameCount = 0; //noise frame total at last heartbeat
unsigned long lastStormCount = 0; //storm total at last heartbeat
unsigned long lastEdgeCount = 0; //edge total at last heartbeat

//reset diagnostics: kept in retained RAM, which survives a panic reset (not a power loss),
//so after a panic the device can report what the keypad lines were doing just before it
#define DIAG_MAGIC 0x4B505244
retained uint32_t diagMagic; //DIAG_MAGIC when the values below are valid
retained uint32_t diagEdges; //keypad edges since the last heartbeat
retained uint32_t diagStorms; //keypad storms since the last heartbeat
retained uint32_t diagSuspended; //1 if keypad interrupts were suspended
retained uint32_t diagUptimeSec; //uptime at the last loop() pass

//record the current keypad state in retained RAM (called every loop pass)
void updateResetDiag() {
  diagEdges = wg.getEdgeCount() - lastEdgeCount;
  diagStorms = wg.getStormCount() - lastStormCount;
  diagSuspended = wg.isSuspended() ? 1 : 0;
  diagUptimeSec = millis() / 1000;
  diagMagic = DIAG_MAGIC;
}

//after a panic reset, publish what the keypad lines were doing before it
void publishResetDiag() {
  if (diagMagic == DIAG_MAGIC && System.resetReason() == RESET_REASON_PANIC) {
    Particle.publish("reset_diag", String::format("panic=%lu edges=%lu storms=%lu suspended=%lu uptime=%lu",
      (unsigned long)System.resetReasonData(), (unsigned long)diagEdges, (unsigned long)diagStorms,
      (unsigned long)diagSuspended, (unsigned long)diagUptimeSec));
  }
  diagMagic = 0;
}

//rate limit for "keypad" publishes: at most KEYPAD_PUB_LIMIT in any rolling hour
#define KEYPAD_PUB_LIMIT 6
#define KEYPAD_PUB_WINDOW_MS (60UL*60*1000)
unsigned long keypadPubTimes[KEYPAD_PUB_LIMIT]; //ms of recent keypad publishes (ring buffer)
int keypadPubFilled = 0; //slots used so far (until the buffer is full)
int keypadPubNext = 0; //next slot to write; once full this is the oldest publish
unsigned long keypadDroppedCount = 0; //keypad publishes dropped by the limit this interval

//publish a keypad event unless KEYPAD_PUB_LIMIT have already been sent in the last hour
bool publishKeypad(const char* data) {
  unsigned long now = millis();
  if (keypadPubFilled == KEYPAD_PUB_LIMIT && now - keypadPubTimes[keypadPubNext] < KEYPAD_PUB_WINDOW_MS) {
    keypadDroppedCount++;
    return false;
  }
  keypadPubTimes[keypadPubNext] = now;
  keypadPubNext = (keypadPubNext + 1) % KEYPAD_PUB_LIMIT;
  if (keypadPubFilled < KEYPAD_PUB_LIMIT) keypadPubFilled++;
  Particle.publish("keypad", data);
  return true;
}

//beaconscanner items
//unsigned long scannedTime = 0;
unsigned long lastpub_pkg = millis(); //ms of last package box publish
String pkgboxstatus = "Unknown";
BleAddress pkgboxbeacon("DD:88:00:00:0B:3B", BleAddressType::PUBLIC);

//base gate code items
String gatepos = "unknown"; //gate position as text (open/closed/unknown)
bool prevpos = true; //previous gate position to detect a change
String command = ""; //used for gate command function
int gatebool = true; //gate position as 0/1 (0=closed, 1=open)
int alarmstate = 0; //state of alarm on last run
int held_open = 0; //stores whether gate open button is being held down;
int return_code;
//all times are unsigned ms from millis(); always compare as (now - start) >= interval
//so comparisons stay correct when millis() wraps (~49.7 days)
unsigned long curtime; //current time in ms
unsigned long lastpub = millis(); //ms of last scheduled publish
unsigned long holdstart = 0; //ms when gate hold-open began
unsigned long holdduration = 0; //ms to hold gate open

//begin holding the gate open for the given duration
void startHoldOpen(unsigned long durationMs) {
  digitalWrite(7,HIGH);
  held_open = 1;
  holdstart = millis();
  holdduration = durationMs;
}

//remote reset code
#define DELAY_BEFORE_REBOOT 2000
unsigned int rebootDelayMillis = DELAY_BEFORE_REBOOT;
unsigned long rebootSync = millis();
bool resetFlag = false;

//handle cloud requests
int gate_command(String rec_command)
{
  command = rec_command;
  return_code = 9;
  //regular open
  if (command == "open") {
      digitalWrite(7,HIGH);
      delay(500);
      digitalWrite(7,LOW);
      return_code = 1;
  }
  //hold open commands of different lengths
  if (command == "hold_open_30m") {
      startHoldOpen(30UL*60*1000);
      return_code = 2;
  } //30 minutes
  if (command == "hold_open_1hr") {
      startHoldOpen(60UL*60*1000);
      return_code = 2;
  } //1 hour
  if (command == "hold_open_4hr") {
      startHoldOpen(4UL*60*60*1000);
      return_code = 2;
  } //4 hours
  if (command == "hold_open_8hr") {
      startHoldOpen(8UL*60*60*1000);
      return_code = 2;
  } //8 hours
  //close immediately
  if (command == "close") {
      if (held_open == 1) {
          digitalWrite(7,LOW);
          held_open = 0;
          Particle.publish("hgholdremain","0");
          delay(1000);
      }
      digitalWrite(5,HIGH);
      delay(500);
      digitalWrite(5,LOW);
      return_code = 0;
  }
return return_code;
}
//  Remote Reset Function
int cloudResetFunction(String command) {
  resetFlag = true;
  rebootSync = millis();
  return 0;
}

// setup() runs once, when the device is first turned on.
void setup() {
    // delay(5000); // Wait for serial to connect if you are watching
    //Comment this cell troubleshooting off later
    // Log.info("Turning modem radio OFF...");
    // Cellular.command("AT+CFUN=0\r\n");
    // delay(2000);

    // Log.info("Setting correct MNO Profile 201...");
    // Cellular.command("AT+UMNOPROF=201\r\n");
    // delay(2000);

    // Log.info("Resetting Modem NVRAM and rebooting cellular module...");
    // Cellular.command("AT+CFUN=15\r\n");
    // delay(5000);
    
    // Log.info("Modem configured! Re-enabling normal operations.");

    // Put initialization like pinMode and begin functions here.
    pinMode(5,OUTPUT); //close relay
    pinMode(7,OUTPUT); //open relay
    pinMode(15,INPUT_PULLDOWN); //alarm input - pull down (hot=on) | A4 | middle two terminals on board
    pinMode(17,INPUT); //keypad input Weigand DO | A2 | bottom two terminals on board
    pinMode(18,INPUT); //keypad input Weigand D1 | A2 | bottom two terminals on board
    pinMode(16,INPUT_PULLUP); //position input - pull up (closed=high) | A3 | top two terminals on board
    pinSetDriveStrength(5,DriveStrength::HIGH);
    pinSetDriveStrength(7,DriveStrength::HIGH);
    Particle.function("gate_command", gate_command);
    Particle.function("reset", cloudResetFunction);
    Particle.publish("hgalarm","0"); //set initial alarm condition
    publishResetDiag(); //report keypad state before a panic reset, if there was one
    wg.begin(D17,D17,D18,D18); //start weigand reading
    //BLE and Beacon setup
    BLE.on();
    Scanner.startContinuous(SCAN_IBEACON);
}

// loop() runs over and over again, as quickly as it can execute.
void loop() {
  // The core of your code will likely live here.
  curtime = millis();
  updateResetDiag();

  // handling open/closed indication
  prevpos = gatebool;
  
  //manage held open gate
  if (held_open == 1 && gatebool) {
    //gate is in held open mode and gate is open (true)
    if (curtime - holdstart >= holdduration) {
      //close da gate!
      int autoclose = gate_command("close");
    }
  }
  //check inputs
  if (digitalRead(16)==1) {
    //pull-up resistor is reading, contact is open; gate is closed
    gatebool = false;
    gatepos = "closed";
  } 
  if(digitalRead(16)==0) {
    //shorted to com by gate dry contact, gate is open
    gatebool = true;
    gatepos = "open";
  }
  
  if (prevpos!=gatebool) {
    //the position has been changed, send a publish immediately to cloud
    Particle.publish("hgpos",gatepos);
    //Particle.publish("Debug", "Gate position changed", 300, PRIVATE);
  }
  
  //handling alarm indication
  //publish only on a change of alarm state
  if (digitalRead(15)==1 && alarmstate==0) {
      //hard shutdown of main board
      Particle.publish("hgalarm","1");
      alarmstate = 1;
  }
  if (digitalRead(15)==0 && alarmstate==1) {
      //clear alarm
      Particle.publish("hgalarm","0");
      alarmstate = 0;
  }

  //scheduled publishes
  if (curtime - lastpub >= 5UL*60*1000) {
    //time based publish (heartbeat)
    Particle.publish("hgpos",gatepos);
    //publish remaining hold time in minutes
    if (held_open == 1) {
      unsigned long elapsed = curtime - holdstart;
      unsigned long remaining = (elapsed < holdduration) ? (holdduration - elapsed) : 0;
      Particle.publish("hgholdremain",String(remaining/(60UL*1000)));
    }
    //package box status when clear
    Particle.publish("packagebox",pkgboxstatus);
    pkgboxstatus = "Unknown"; //set to unknown after publish
    //keypad noise summary for the last interval - only sent if something was seen
    unsigned long glitches = wg.getGlitchCount();
    unsigned long noiseFrames = wg.getNoiseFrameCount();
    unsigned long newGlitches = glitches - lastGlitchCount;
    unsigned long newNoiseFrames = noiseFrames - lastNoiseFrameCount;
    unsigned long storms = wg.getStormCount();
    unsigned long newStorms = storms - lastStormCount;
    if (newGlitches > 0 || newNoiseFrames > 0 || keypadUnknownCount > 0 || keypadDroppedCount > 0 || newStorms > 0) {
      Particle.publish("keypad_noise", String::format("glitches=%lu frames=%lu unknown=%lu last=%lu dropped=%lu storms=%lu",
        newGlitches, newNoiseFrames, keypadUnknownCount, keypadUnknownLast, keypadDroppedCount, newStorms));
    }
    lastStormCount = storms;
    lastEdgeCount = wg.getEdgeCount();
    keypadDroppedCount = 0;
    lastGlitchCount = glitches;
    lastNoiseFrameCount = noiseFrames;
    keypadUnknownCount = 0;
    lastpub = curtime;
  }
  
    //  Remote Reset Function
  if ((resetFlag) && (millis() - rebootSync >=  rebootDelayMillis)) {
    // do things here  before reset and then push the button
    Particle.publish("Debug", "Remote Reset Initiated");
    System.reset();
  }
  //wiegand read - pass for records
  if(wg.available())
  {
      unsigned long code = wg.getCode();
      int wgType = wg.getWiegandType();
      Log.trace("Wiegand code=%lu type=W%d", code, wgType);

      if (wgType == 4 || wgType == 8) {
        //single keypress from keypad
        if (code <= 9) {
          //digit: append to rolling buffer, dropping the oldest digit when full
          if (keypadLen < KEYPAD_BUF_LEN) {
            keypadBuf[keypadLen++] = '0' + code;
          } else {
            memmove(keypadBuf, keypadBuf + 1, KEYPAD_BUF_LEN - 1);
            keypadBuf[KEYPAD_BUF_LEN - 1] = '0' + code;
          }
          keypadBuf[keypadLen] = '\0';
        } else if (code == KEYPAD_SUBMIT_KEY) {
          //# pressed: send buffered code only if it is a full 4 digits, then clear buffer
          if (keypadLen == KEYPAD_BUF_LEN) {
            publishKeypad(keypadBuf);
          }
          keypadLen = 0;
          keypadBuf[0] = '\0';
        } else if (code != KEYPAD_IGNORE_KEY) {
          //unexpected key value (noise that got past the filters) - count it and
          //report in the 5 minute heartbeat instead of publishing every one
          keypadUnknownCount++;
          keypadUnknownLast = code;
        }
        //* key is ignored
      } else {
        //26/34-bit card read: publish full card ID immediately
        publishKeypad(String(code).c_str());
      }
  }
  //BLE beacon scan
  Scanner.loop();
  Vector<iBeaconScan> beacons = Scanner.getiBeacons();
    while(!beacons.isEmpty())
    {
      iBeaconScan beacon = beacons.takeFirst();
      //Log.info("Address: %s, major: %u, minor: %u", beacon.getAddress().toString().c_str(), beacon.getMajor(), beacon.getMinor());
      if (strcmp(beacon.getAddress().toString(),pkgboxbeacon.toString()) == 0) {
        //found the intended beacon
        if (strcmp(beacon.getUuid(),"7777772E-6B6B-6D63-6E2E-636F6D000002") == 0) {
          //found the motion UUID
          pkgboxstatus = "Detected";
          if (millis() - lastpub_pkg >= 60UL*1000) {
            Particle.publish("packagebox",pkgboxstatus);
            lastpub_pkg = millis();
          }
        } else if (strcmp(beacon.getUuid(),"426C7565-4368-6172-6D42-6561636F6E73") == 0) {
          //found standard state, wait on scheduled publish interval
          pkgboxstatus = "Clear";
        }
      }
    } //end while beacons
} //endloop