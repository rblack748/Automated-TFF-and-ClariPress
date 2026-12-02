#include <HX711.h> 
#include <AccelStepper.h>
#include <ModbusMaster.h>

#define pSensor1 A0
#define pSensor2 A1

const int bpValve_stepPin = 11;
const int bpValve_dirPin = 10;
const int inletValve_stepPin = 9;
const int inletValve_dirPin = 8;
const int motorInterfaceType = 1;

const int buffer_SCKPin = 7;
const int buffer_DTPin = 6;
const int sample_SCKPin = 5;
const int sample_DTPin = 4;
const int waste_SCKPin = 3;
const int waste_DTPin = 2;

const int bpButton_Pin = 22;
const int inletBufferButton_Pin = 24;
const int inletSampleButton_Pin = 26;

const float waste_cal = 400.35f; // Calibration factor for the waste scale adjust as needed
const float sample_cal = 423.84f; // Calibration factor for the sample scale adjust as needed
const float buffer_cal = 422.56f; // Calibration factor for the buffer scale adjust as needed

static float wasteFiltered;
static float bufferFiltered;
static float sampleFiltered;
static float sampleAdded;
static float rawSample;

// Specific RS485 commands for Golander Pump BT100S
const uint16_t CONTROL_MODE = 0x0C20; // 3104
const uint16_t START_STOP = 0x0C1E;
const uint16_t PUMP_DIR = 0x0C1D;
const uint16_t PUMP_SPEED = 0x0C1C;

int cycle = -1;

static const size_t SERIAL_FRAME_CAPACITY = 128;
static const uint16_t SERIAL_FRAME_TIMEOUT_MS = 250;

static bool stopCheck = false;
static bool gatekeeper = false;
static bool inFrame = false;
static bool overflow = false;
static bool TMP = false;
static bool screen_ready = false;

static bool manualMode = false;

enum PumpState {OFF, ON, ERR};
PumpState pumpState = ERR;

enum PopupResponse {NONE, OK, CANCEL, CONTINUE, YES, NO};
PopupResponse popupCheck = NONE;

static char displayBuffer[SERIAL_FRAME_CAPACITY];
int displayIndex = 0;

unsigned long lastStatus = 0;
unsigned long lastMessage = 0;

HX711 waste;
HX711 sample;
HX711 buffer;
AccelStepper bpValve = AccelStepper(motorInterfaceType, bpValve_stepPin, bpValve_dirPin);
AccelStepper inletValve = AccelStepper(motorInterfaceType, inletValve_stepPin, inletValve_dirPin);
ModbusMaster pump;

// Forward Declarations
void SendUpdate(const char *update);
void HandleCommand(const char *command);
void UserCheckpoint(bool &gatekeeper);
bool UserIntervention();
bool FramedMsgCheck(char out[SERIAL_FRAME_CAPACITY]);
void MessageHandler();

PumpState CheckPumpState();
PumpState ChangePumpState();
void PumpOff();
void PumpOn();
void PumpSpeed(int rpm);

float WeightCheck(HX711 &scale, const char *id);
void TareScale(HX711 &scale, const char *id);

void OpenValve(AccelStepper &valve);
void ValveToFilter(AccelStepper &valve);
void TMP_Feedback();
float PressureCheck(int sensor);
void SampleOnly(AccelStepper &valve);
void BufferOnly(AccelStepper &valve);
void SampleAndBuffer(AccelStepper &valve);
void HomeBP();
void HomeInlet();

void BufferEmpty();
void WasteFull();
void SampleFull();
void AddBuffer(float target);
void PrimeSystem(int opSpeed = 50);
void Filter();
void Concentrate();
void PreProgram();


// Function to send updates to the touchscreen display
void SendUpdate(const char *update) {
  Serial2.print(update);
  Serial2.print('\n');
  Serial.print("Sent to display: ");
  Serial.println(update);
}

// Function to handle commands from the touchscreen display
void HandleCommand(const char *command) {
  Serial.println("Received command: ");
  Serial.println(command);

  // Main Button Commands
  if (strcasecmp(command, "START_PUMP") == 0) {
    Serial.println("Starting pump...");
    manualMode = true;
    PumpOn();
    pumpState = CheckPumpState();
    SendUpdate("PUMP:Started"); // Change to fit the communication parsing setup for the display
  } else if (strcasecmp(command, "STOP_PUMP") == 0) {
    Serial.println("Stopping pump...");
    manualMode = false;
    PumpOff();
    pumpState = CheckPumpState();
    SendUpdate("PUMP:Stopped");
  } else if (strcasecmp(command, "START_FILTER") == 0) {
    Serial.println("Running Filtration Protocol");
    manualMode = false;
    PreProgram();
    //SendUpdate("SYSTEM:Running");
  } else if (strcasecmp(command, "STOP_FILTER") == 0) {
    Serial.println("Stopping Filtration Protocol");
    stopCheck = true;
    PumpOff();
    pumpState = CheckPumpState();
    SendUpdate("SYSTEM:Stopped");
  } /*else {
    Serial.println("Unknown command!");
    Serial2.println()
  }*/

  // Scale Tare Buttons
  if (strcasecmp(command, "WASTE_TARE") == 0) {
    Serial.println("Taring waste scale");
    TareScale(waste, "WASTE");
    //SendUpdate("WASTE:");
  } else if (strcasecmp(command, "SAMPLE_TARE") == 0) {
    Serial.println("Taring sample scale");
    TareScale(sample, "SAMPLE");
    //SendUpdate("SAMPLE:");
  } else if (strcasecmp(command, "BUFFER_TARE") == 0) {
    Serial.println("Taring buffer scale");
    TareScale(buffer, "BUFFER");
    //SendUpdate("BUFFER");
  } 

  // BP Valve Control Button
  if (strcasecmp(command, "OpenValve") == 0) {
    Serial.println("Opening BP Valve");
    OpenValve(bpValve);
    SendUpdate("BPVLV:Open");
  } else if (strcasecmp(command, "ValveToFilter") == 0) {
    Serial.println("Creating Backpressure");
    ValveToFilter(bpValve);
    SendUpdate("BPVLV:Filtering");
  }

  // Inlet Valve Control Button
  if (strcasecmp(command, "BufferOnly") == 0) {
    Serial.println("Pinching Sample line");
    BufferOnly(inletValve);
    SendUpdate("NLTVLV:Buffer");
  } else if (strcasecmp(command, "SampleOnly") == 0) {
    Serial.println("Pinching Buffer line");
    SampleOnly(inletValve);
    SendUpdate("NLTVLV:Sample");
  } else if (strcasecmp(command, "SampleAndBuffer") == 0) {
    Serial.println("Opening both lines");
    SampleAndBuffer(inletValve);
    SendUpdate("NLTVLV:Open");
  }

  // System Stage/cycle
  if (strcasecmp(command, "Idle") == 0) {
    Serial.println("Waiting -- Cycle = -1");
    cycle = -1;
    SendUpdate("STAGE:Idle");
  } else if (strcasecmp(command, "Prime") == 0) {
    Serial.println("Prime Time -- Cycle = 0");
    cycle = 0;
    SendUpdate("STAGE:Prime");
    //SendUpdate("STAGE:Prime");
  } else if (strcasecmp(command, "Cycle: 1") == 0) {
    Serial.println("Filtering Sample -- Cycle = 1");
    cycle = 1;
    SendUpdate("STAGE:Sample");
    //SendUpdate("STAGE:Sample");
  } else if (strcasecmp(command, "Cycle: 2") == 0) {
    Serial.println("1st Wash -- Cycle = 2");
    cycle = 2;
    SendUpdate("STAGE:Wash 1");
    //SendUpdate("STAGE:Wash 1");
  } else if (strcasecmp(command, "Cycle: 3") == 0) {
    Serial.println("2nd Wash -- Cycle = 3");
    cycle = 3;
    SendUpdate("STAGE:Wash 2");
    //SendUpdate("STAGE:Wash 2");
  } else if (strcasecmp(command, "Cycle: 4") == 0) {
    Serial.println("3rd Wash -- Cycle = 4");
    cycle = 4;
    SendUpdate("STAGE:Wash 3");
    //SendUpdate("STAGE:WASH3");
  } 

  // Manual Mode TMP check
  if (strcasecmp(command, "TMP") == 0) {
    Serial.println("Checking TMP");
    TMP = true;
  } else if (strcasecmp(command, "TMPOFF") == 0) {
    TMP = false;
  }

  if (strcasecmp(command, "POPUP:YES") == 0) {
    popupCheck = YES;
  } else if (strcasecmp(command, "POPUP:NO") == 0) {
    popupCheck = NO;
  } else if (strcasecmp(command, "POPUP:OK") == 0) {
    popupCheck = OK;
    Serial.print("popupCheck = ");
    Serial.print(popupCheck);
  } else if (strcasecmp(command, "POPUP:CANCEL") == 0) {
    popupCheck = CANCEL;
  } else if (strcasecmp(command, "POPUP:Continue") == 0) {
    popupCheck = CONTINUE;
  }

  if (strcasecmp(command, "COMM:READY") == 0) {
    screen_ready = true;
  }
} 

// Function for handling popup box checkpoints
void UserCheckpoint(bool &gatekeeper) {

  MessageHandler();
  
  if (popupCheck == OK) {
    //cycle = 0;
    gatekeeper = true;
    return;
  } else if (popupCheck == CONTINUE) {
    gatekeeper = true;
    return;
  } else if (popupCheck == CANCEL) {
    gatekeeper = false;
    return;
  } 
}

// Function to check if message is formatted correctly
bool FramedMsgCheck(char out[SERIAL_FRAME_CAPACITY]) {
  const uint32_t now = millis();

  // Timeout 
  if (inFrame && (uint32_t)(now - lastMessage) > SERIAL_FRAME_TIMEOUT_MS) {
    inFrame = false;
    displayIndex = 0;
    overflow = false;
  }

  while (Serial2.available() > 0) {
    char c = (char)Serial2.read();
    lastMessage = now;

    if (!inFrame) {
      if (c == '<') {
        inFrame = true;
        displayIndex = 0;
        overflow = false;
      }
      // ignore everything until '<'
      continue;
    } else if (c == '>') {
      // End of frame
      if (!overflow) {
        displayBuffer[displayIndex] = '\0';  // terminate
       
        // Copy to output and reset state
        strncpy(out, displayBuffer, SERIAL_FRAME_CAPACITY);
        out[SERIAL_FRAME_CAPACITY - 1] = '\0';
      }
      // Reset for next frame
      inFrame = false;
      displayIndex = 0;
      const bool delivered = !overflow;    // only deliver if we didn't overflow
      overflow = false;
      if (delivered) return true;      // one full message per call
      continue;
    } else if (c == '\r' || c == '\n') {
      continue;
    } else if ((uint8_t)c < 32 || (uint8_t)c > 126) {
      // skip weird control characters
      // Keep only printable ASCII + space
      continue;
    } else if (displayIndex < SERIAL_FRAME_CAPACITY - 1) {
      // Accumulate with overflow guard
      displayBuffer[displayIndex++] = c;
    } else {
      // Overflow: keep reading until '>' but do not deliver this frame
      overflow = true;
    }
  }

  return false; // no complete frame this call
}

// Handler for incoming messages
void MessageHandler() {
  char message[SERIAL_FRAME_CAPACITY] = {0};

  if (!FramedMsgCheck(message)) return;

  HandleCommand(message);
}

// Function to confirm touchscreen is communicating properly (used on startup)
void ScreenReady() {

  float time[3];
  time[0] = millis();

  while (!screen_ready) {
    time[1] = millis();
    time[2] = time[1] - time[0];
    if (time[2] > 1000) {
      SendUpdate("COMM:CHECK");
      time[0] = millis();
    }
    MessageHandler();
    
   
  }
  Serial.println("Screen Ready");
}

// Function to check if the pump is on or off
PumpState CheckPumpState() {
  uint16_t value;
  uint8_t result;

  pump.clearResponseBuffer(); // Clear stale buffer values
  result = pump.readHoldingRegisters(START_STOP, 1); // Reads state of the Start/Stop register
  delay(200);

  // Check if pump is properly transmitting
  if (result == pump.ku8MBSuccess) {
    value = pump.getResponseBuffer(0);
  } else {
    Serial.println("Bad Read - Code: ");
    Serial.print(result);
    return ERR;
  }

  // Return false if pump off; true if pump on
  if (value == 0) {
    Serial.println("Pump State (0): ");
    Serial.print(value);
    return OFF;
  } else if (value == 1) {
    Serial.println("Pump State (1): ");
    Serial.print(value);
    return ON;
  } else {
    Serial.println("Pump State Unknown - Error: ");
    Serial.print(value);
    return ERR;
    // Add Pump Shutoff HERE
    // OR retry loop?
  }

}

// Function monitoring for manual interruptions during operation
bool UserIntervention() {
  bool intervene = false;
  PumpState state = CheckPumpState();

  if (state == OFF) {
    intervene = true;
  } else if (state == ON) {
    intervene = false;
  } else if (state == ERR) {
    intervene = false;
  }

  return intervene;
}

// Function to change the pump from on <--> off 
PumpState ChangePumpState() {
  PumpState state = CheckPumpState();

  // Change pump state from on --> off
  if (state == ON) {
    pump.clearTransmitBuffer(); // Clear stale transmission request
    pump.writeSingleRegister(START_STOP, 0); // Stops pump
    delay(200);
    state = CheckPumpState();

    // If pump state is still on, try 5 times to change state
    int i = 0;
    while (state == ON) {
      if (i >= 4) {
        Serial.println("Pump not responding to Stop command!");
        return state;
      }
      pump.clearTransmitBuffer();
      pump.writeSingleRegister(START_STOP, 0); // Stops pump
      delay(200);
      state = CheckPumpState();
      i++;
      delay(5);
    }
    return state;
  } else if (state == OFF) {
    pump.clearTransmitBuffer();
    pump.writeSingleRegister(START_STOP, 1); // Starts pump
    delay(200);
    state = CheckPumpState();

    // If pump state is still off, try 5 times to change state
    int i = 0;
    while (state == OFF) {
      if (i >= 4) {
        Serial.println("Pump not responding to Stop command!");
        return state;
      } 
      pump.clearTransmitBuffer();
      pump.writeSingleRegister(START_STOP, 1); //Starts pump
      delay(200);
      state = CheckPumpState();
      i++;
      delay(5);
    } 
    return state;
  } else if (state == ERR) {
    int count = 0;
      while (state == ERR && count < 5) {
        state = CheckPumpState();
        count += 1;
      }
      
      return state;
  }

  return ERR;
}

// Function to explicitly shut off pump
void PumpOff() {
  pump.clearTransmitBuffer();
  pump.writeSingleRegister(START_STOP, 0);
  delay(200);
}

// Function to explicity turn on pump
void PumpOn() {
  pump.clearTransmitBuffer();
  pump.writeSingleRegister(START_STOP, 1);
  delay(200);
}

// Function to change the speed of the pump
void PumpSpeed(int rpm) {
  int speed = rpm * 10; // Units --> 0.1 RPM
  speed = constrain(speed, 0, 1500);
  pump.clearTransmitBuffer();
  uint8_t result = pump.writeSingleRegister(PUMP_SPEED, speed);
  delay(200);

  while (result != pump.ku8MBSuccess) {
    pump.clearTransmitBuffer();
    result = pump.writeSingleRegister(PUMP_SPEED, speed);
    delay(200);
  }
  return;
}
  
// Function to check the weight on a scale
float WeightCheck(HX711 &scale, const char *id) {
  int i = 0;
  int count = 0;
  float weight;
  const float alpha = 0.6f; // Filter coefficient (adjustable)

  char msg[64];
  char weightStr[12];

  while (!scale.is_ready()) {
    if (i >= 250) {
      if (strcasecmp(id, "SAMPLE") == 0) {
        return sampleFiltered;
      } else if (strcasecmp(id, "WASTE") == 0) {
        return wasteFiltered;
      } else if (strcasecmp(id, "BUFFER") == 0) {
        return bufferFiltered;
      }
    }
    i++;
    delay(2);
  }

  weight = scale.get_units(1);

  // Checks that a valid weight is returned during operation;
  if (weight < -1) {
    while (weight < -1) {
      if (count >= 5){
        if (strcasecmp(id, "SAMPLE") == 0) {
          return sampleFiltered;
        } else if (strcasecmp(id, "WASTE") == 0) {
          return wasteFiltered;
        } else if (strcasecmp(id, "BUFFER") == 0) {
          return bufferFiltered;
        }
      }
      weight = scale.get_units(1);
      count++;
    }
  } else if (weight < 0 && weight > -1) {
    weight = 0;
  }

  // Calculates the new filtered scale weight
  if (strcasecmp(id, "WASTE") == 0) {
    if (wasteFiltered == 0) {
      wasteFiltered = weight;
    } else {
      wasteFiltered = alpha * weight + (1-alpha) * wasteFiltered;
      weight = wasteFiltered;
    }
  } else if (strcasecmp(id, "BUFFER") == 0) {
    if (bufferFiltered == 0) {
      bufferFiltered = weight;
    } else {
      bufferFiltered = alpha * weight + (1-alpha) * bufferFiltered;
      weight = bufferFiltered;
    }
  } else if (strcasecmp(id, "SAMPLE") == 0) {
    if (sampleFiltered == 0) {
      sampleFiltered = weight;
    } else if (cycle == 1 && sampleAdded == 0) {
      rawSample = weight;
      sampleFiltered = weight;
    } else {
      sampleFiltered = alpha * weight + (1-alpha) * sampleFiltered;
      weight = sampleFiltered;
    }
  }

  // Sends updated scale weights to the screen and filtering functions
  dtostrf(weight, 6, 2, weightStr);
  snprintf(msg, sizeof(msg), "%s:%s", id, weightStr);
  SendUpdate(msg);
  return weight;
}

// Scale Taring Helper Function
void TareScale(HX711 &scale, const char *id) {
  scale.tare(10);
  WeightCheck(scale, id);
}

// Function to open pinch valve 
void OpenValve(AccelStepper &valve) {
  long target = 0;
  valve.moveTo(target);

  while (valve.distanceToGo() != 0) {
    valve.run();
  }
  SendUpdate("BPVLV:Open");
}

// Function to create backpressure through bpvalve
void ValveToFilter(AccelStepper &valve) {
  // Positive distances move CCW per current setup (current wiring)
  long target = 580;
  valve.moveTo(target);

  while (valve.distanceToGo() != 0) {
    valve.run();
  }
  SendUpdate("BPVLV:Filtering");
}

// Function to control the transmembrane pressure of the TFF
void TMP_Feedback() {
  float p1, p2;
  float TMP;
  static int sensor1 = 1;
  static int sensor2 = 2;

  p1 = PressureCheck(sensor1);
  p2 = PressureCheck(sensor2);
  TMP = abs((p1 + p2) / 2) - 14.7; // Assumes outlet is at 1 atm (14.7 psia)

  if (TMP <= 10) {
    bpValve.move(4);
    while (bpValve.distanceToGo() != 0) {
      bpValve.run();
    }
  } else if (TMP >= 15) {
    bpValve.move(-4);
    while (bpValve.distanceToGo() != 0) {
      bpValve.run();
    }
  } else {
    return;
  }

}

// Function to monitor pressure from pressure sensors
float PressureCheck(int sensor) {
  if (sensor == 1) {
    float p = (analogRead(pSensor1) * 50.0 - 5100)/819;
    Serial.print("Pressure Sensor 1: ");
    Serial.print(p);
    Serial.println(" psia");
    return p;
  } else if (sensor == 2) {
    float p = (analogRead(pSensor2) * 50.0 - 5100)/819;
    Serial.print("Pressure Sensor 2: ");
    Serial.print(p);
    Serial.print(" psia");
    return p;
  } else {
    Serial.print("Sensor ");
    Serial.print(sensor);
    Serial.println(" does not exist");
    return 0;
  }
}

// Close buffer line (flow only through sample)
void SampleOnly(AccelStepper &valve) {
  long target = 800;
  valve.moveTo(target);

  while (valve.distanceToGo() != 0) {
    valve.run();
  }
  SendUpdate("NLTVLV:Sample");
}

// Close sample line (flow only through buffer)
void BufferOnly(AccelStepper &valve) {
  long target = -800;
  valve.moveTo(target);

  while(valve.distanceToGo() != 0){
    valve.run();
  }
  SendUpdate("NLTVLV:Buffer");
}

// Open both sample and buffer lines (pulls from both)
void SampleAndBuffer(AccelStepper &valve) {
  long target = 0;
  valve.moveTo(target);

  while(valve.distanceToGo() != 0) {
    valve.run();
  }
  SendUpdate("NLTVLV:Open");
}

// Uses limit switches to initialize home of bpValve
void HomeBP() {
  int microstepping_factor = 16;
  long target = 50 * microstepping_factor;
  int bpButton = LOW;
  int count = 0;

  while (bpButton != HIGH) {
    bpValve.move(2000);
    while (digitalRead(bpButton_Pin) != HIGH && bpValve.distanceToGo() != 0) {
      bpValve.runSpeed();
      Serial.print("BP Search in progress");
    }
    if (digitalRead(bpButton_Pin) != HIGH && bpValve.distanceToGo() == 0) {
      Serial.println("Backpressure Valve Homing Failed");
      return;
    }
    bpButton = digitalRead(bpButton_Pin);
  }
  bpValve.setCurrentPosition(target);
  OpenValve(bpValve);
}

// Uses limit switches to initialize home of inletValve
void HomeInlet() {
  int microstepping_factor = 16; 
  long targetSample = 50 * 16; // Moves valve to closed buffer line position/open sample line
  long targetBuffer = -50 * 16; // Moves valve to closed sample line postion/open buffer line
  float step_tol = 240;
  float bfr_pos;
  float smpl_pos;

  int count = 0;

  bool homeCheck = false;
  bool bfr = false;
  bool smpl = false;

  while (!homeCheck) {
    while (!bfr) {
      inletValve.move((-3000));
      while (digitalRead(inletBufferButton_Pin) != HIGH && inletValve.distanceToGo() != 0) {
        inletValve.runSpeed();
        Serial.println("Inlet Searching for Buffer");
      }
      if (digitalRead(inletBufferButton_Pin) != HIGH && inletValve.distanceToGo() == 0) {
        Serial.println("Inlet Valve - Buffer - Homing Failed");
        return;
      }
      inletValve.setCurrentPosition(targetBuffer);
      bfr_pos = inletValve.currentPosition();
      bfr = true;
    }

    while (!smpl) {
      inletValve.move(3000);
      while (digitalRead(inletSampleButton_Pin) != HIGH && inletValve.distanceToGo() != 0) {
        inletValve.runSpeed();
        Serial.println("Inlet Searching for Sample");
      }
      if (digitalRead(inletSampleButton_Pin) != HIGH && inletValve.distanceToGo() == 0) {
        Serial.println("Inlet Valve - Sample - Homing Failed");
        return;
      }
      smpl_pos = inletValve.currentPosition();
      float dist_moved = abs(bfr_pos) + abs(smpl_pos);
      float exp_dist = abs(targetBuffer) + abs(targetSample);
      float min_dist = exp_dist - step_tol;
      float max_dist = exp_dist + step_tol;
      if (dist_moved != exp_dist && (dist_moved > max_dist || dist_moved < min_dist)) {
        Serial.println("Inlet Valve Homing out of tolerance retrying...");
        HomeInlet();
        return;
      }
      inletValve.setCurrentPosition(targetSample);
      smpl = true;
    }
    if (bfr && smpl) {
      homeCheck = true;
    }

  }
}

// Alerts the user to refill the Buffer reservoir and waits for the reservoir to be filled
void BufferEmpty() {
  SendUpdate("USER_INPUT:FILL_BUFFER");
  popupCheck = NONE;
  while (popupCheck == NONE) {
    UserCheckpoint(gatekeeper);
  }
  if (popupCheck == CANCEL) {
    return;
  } else if (popupCheck == CONTINUE) {
    popupCheck = NONE;
    return;
  }
}

// Alerts the user to empty the Waste reservoir and waits for the reservoir to be emptied
void WasteFull() {
  PumpOff();
  pumpState = CheckPumpState();
  SendUpdate("USER_INPUT:EMPTY_WASTE");
  popupCheck = NONE;
  while (popupCheck == NONE) {
    UserCheckpoint(gatekeeper);
  }
  if (popupCheck == CANCEL) {
    return;
  } else if (popupCheck == CONTINUE) {
    popupCheck = NONE;
    PumpOn();
    pumpState = CheckPumpState();
    return;
  }
}

// Alerts user to the rare case that the Sample reservoir has reached max capacity and stops the system to prevent overflow
void SampleFull() {
  PumpOff();
  pumpState = CheckPumpState();
  SendUpdate("USER_INPUT:SAMPLE_FULL");
  popupCheck = NONE;
  while (popupCheck == NONE) {
    UserCheckpoint(gatekeeper);
  }
  if (popupCheck == OK) {
    popupCheck = NONE;
    return;
  }
}

// Adds buffer to the sample container
void AddBuffer(float target = 250) {
    float sampleInitial = WeightCheck(sample, "SAMPLE");
    float currentWeight = sampleInitial;
    float bufferAdded = 0.0f;
    float bufferWeight = WeightCheck(buffer, "BUFFER");
    WeightCheck(waste, "WASTE");

    bool bufferEmpty = false;
    stopCheck = false;

    unsigned long mccStart = millis();
    unsigned long mccClock;
    unsigned long weightStart = mccStart;
    unsigned long weightClock;
    unsigned long currentTime;
    unsigned long refillClock;
    unsigned long refillStart;

    if (target < 50) {
      target = 50;
    }

    pumpState = CheckPumpState();

    if (pumpState == ON) {
      PumpOff();
      pumpState = CheckPumpState();
    }

    OpenValve(bpValve); // Open backpressure valve to stop filtering
  
    BufferOnly(inletValve); // Switch inlet valve to only allow flow through buffer line
    PumpSpeed(150); // Set pump speed to max
    pumpState = ChangePumpState(); // Turn on pump

    while (pumpState == ON) {
      currentTime = millis();
      mccClock = currentTime - mccStart;
      weightClock = currentTime - weightStart;

      UserCheckpoint(gatekeeper);
      if (stopCheck) {
        return;
      }
      
      if (mccClock >= 5000) {
        mccStart = millis();
      }

      if (weightClock >= 1000) {
        
        currentWeight = WeightCheck(sample, "SAMPLE");
        bufferAdded = currentWeight - sampleInitial;

        bufferWeight = WeightCheck(buffer, "BUFFER");
        if (bufferWeight <= 25) {
          bufferEmpty = true;
        }
        WeightCheck(waste, "WASTE");
        weightStart = millis();
      }

      if (bufferAdded >= target) {
        pumpState = ChangePumpState();
        PumpSpeed(50);
        return;
      } else if (bufferEmpty) {
        pumpState = ChangePumpState();
        BufferEmpty();
        if (popupCheck == NONE) {
          bufferEmpty = false;
          pumpState = ChangePumpState();
          bufferWeight = WeightCheck(buffer, "BUFFER");
        } else {
          return;
        }
      }
    }
}

// Run the system at full speed for 30 seconds to wet the system/remove air from the system
void PrimeSystem(int opSpeed) {
  unsigned long runTime;
  unsigned long timeCheck;
  unsigned long clock;
  unsigned long clockStart = millis();
  unsigned long startTime = clockStart;
  unsigned long primeTime = 10000;
  stopCheck = false;

  OpenValve(bpValve);
  SampleOnly(inletValve);
  PumpSpeed(150); // Set pump to max speed 150 RPM
  pumpState = CheckPumpState();
  
  if (pumpState == OFF) {
    pumpState = ChangePumpState();
  } else if (pumpState == ERR) {
    int count = 0;
    while (pumpState == ERR && count < 5) {
      pumpState = CheckPumpState();
      count += 1;
    }

    if (pumpState == ERR) {
      Serial.println("Pump not responding properly");
      stopCheck = true;
      return;
    } else if (pumpState == OFF) {
      pumpState = ChangePumpState();
    }
    
  }

  SendUpdate("STAGE:Prime");

  while (pumpState == ON) {
    timeCheck = millis();
    runTime = timeCheck - startTime;
    clock = timeCheck - clockStart;

    UserCheckpoint(gatekeeper);
    if (stopCheck) {
      return;
    }

    // Check if user stopped pump manually every 5 seconds or at the very end
    if (clock >= 5000) {
      stopCheck = UserIntervention();
      clockStart = millis();
    } else if (runTime >= primeTime) {
      stopCheck = UserIntervention();
    }
        
    // If user control detected, exit function
    // If 30 seconds of priming elapsed, continue on
    if (stopCheck) {
      PumpSpeed(opSpeed);
      return;
    } else if (runTime >= primeTime) {
      pumpState = ChangePumpState();
      PumpSpeed(opSpeed);
      return;
    }
    delay(5);
  }

}

// Filters/concentrates the sample down to ~50 g
void Filter() {
  unsigned long startTime = millis(); // Time filter process starts
  unsigned long mccClockStart = millis(); // Start time for manual control check
  unsigned long weightClockStart = millis(); // Start time for checking the weight on scales
  unsigned long timeCheck;
  unsigned long mccClock = 0;
  unsigned long weightClock = 0;
  unsigned long runTime;
  unsigned long wasteCheck;
  unsigned long wasteClock;

  float wasteWeight = WeightCheck(waste, "WASTE");
  float sampleWeight = WeightCheck(sample, "SAMPLE");
  float initialWeight = sampleWeight;
  WeightCheck(buffer, "BUFFER");
  float targetWeight = 50;

  int opSpeed = 50;
  
  // Pinch bpValve to enable filtering
  ValveToFilter(bpValve);
  SampleOnly(inletValve);
  PumpSpeed(opSpeed);
  popupCheck = NONE;
  gatekeeper = false;
  stopCheck = false;

  Serial.print("Filter Cycle: ");
  Serial.println(cycle);

  if (cycle == 1) {
    SendUpdate("USER_INPUT:ADD_SAMPLE");
    while (popupCheck == NONE) {
      UserCheckpoint(gatekeeper);
      if (popupCheck == CONTINUE) {
        WeightCheck(sample, "SAMPLE");
        sampleAdded = rawSample - initialWeight;
      }
    }
    if (popupCheck == CANCEL) {
      return;
    } else {
      popupCheck = NONE;
    }
      
  } else {
    gatekeeper = true;
  }

  pumpState = CheckPumpState();
  
  if (gatekeeper && (pumpState == OFF)) {
    pumpState = ChangePumpState();
  } else if (gatekeeper && (pumpState == ERR)) {
    int count = 0;
    while (pumpState == ERR && count < 5) {
      pumpState = CheckPumpState();
      count += 1;
    }

    if (pumpState == ERR) {
      Serial.println("Pump not responding properly");
      stopCheck = true;
      return;
    } else if (pumpState == OFF) {
      pumpState = ChangePumpState();
    }
    
  }

  // Starts monitoring the weights of each container
  while (gatekeeper) {
    timeCheck = millis();
    mccClock = timeCheck - mccClockStart;
    weightClock = timeCheck - weightClockStart;

    UserCheckpoint(gatekeeper);
    if (stopCheck) {
      return;
    }
    
    // Checks if pump was manually shut off every 5 seconds
    if (mccClock >= 5000) {
      stopCheck = UserIntervention();
      mccClockStart = millis();
    }

    if (stopCheck) {
      return;
    }

    // Checks the weight on the scales every second
    if (weightClock >= 1000) {
      sampleWeight = WeightCheck(sample, "SAMPLE");
      wasteWeight = WeightCheck(waste, "WASTE");
      WeightCheck(buffer, "BUFFER");
      weightClockStart = millis();
      TMP_Feedback();
    }

    // Once the sample container weight reaches ~50 g, stop filtering
    // If the waste container fills to ~400 g, stop filtering until container emptied and replaced
    if (sampleWeight <= targetWeight) {
      pumpState = ChangePumpState();
      return;
    } else if (wasteWeight >= 1000) {
      pumpState = ChangePumpState(); // Stops filtering the system
      WasteFull();
      
      if (popupCheck == CANCEL) {
        return;
      }
  
      weightClockStart = millis();
      wasteWeight = WeightCheck(waste, "WASTE");
      pumpState = CheckPumpState();
    }

  }
  
}

// Final filtration step to concentrate the retentate (~5 mL final vol)
void Concentrate() {
  unsigned long startTime = millis(); // Time filter process starts
  unsigned long mccClockStart = millis(); // Start time for manual control check
  unsigned long weightClockStart = millis(); // Start time for checking the weight on scales
  unsigned long timeCheck;
  unsigned long mccClock = 0;
  unsigned long weightClock = 0;
  unsigned long runTime;
  unsigned long wasteCheck;
  unsigned long wasteClock;

  int opSpeed = 50;

  float wasteWeight = WeightCheck(waste, "WASTE");
  float sampleWeight = WeightCheck(sample, "SAMPLE");
  WeightCheck(buffer, "BUFFER");
  
  // Pinch bpValve to enable filtering
  ValveToFilter(bpValve);
  SampleOnly(inletValve);
  PumpSpeed(opSpeed);
  popupCheck = NONE;
  gatekeeper = true;
  stopCheck = false;


  pumpState = ChangePumpState();

  // Starts monitoring the weights of each container
  while (gatekeeper) {
    timeCheck = millis();
    mccClock = timeCheck - mccClockStart;
    weightClock = timeCheck - weightClockStart;

    UserCheckpoint(gatekeeper);
    if (stopCheck) {
      return;
    }
    
    // Checks if pump was manually shut off every 5 seconds
    if (mccClock >= 5000) {
      stopCheck = UserIntervention();
      mccClockStart = millis();
      if (stopCheck) {
        return;
      }
    }

    // Checks the weight on the scales every second
    if (weightClock >= 1000) {
      sampleWeight = WeightCheck(sample, "SAMPLE");
      wasteWeight = WeightCheck(waste, "WASTE");
      WeightCheck(buffer, "BUFFER");
      weightClockStart = millis();
      TMP_Feedback();
    }

    // Once the sample container weight reaches ~2 g, stop filtering
    // If the waste container fills to ~1000 g, stop filtering until container emptied and replaced
    if (sampleWeight <= 5) {
      pumpState = ChangePumpState();
      return;
    } else if (wasteWeight >= 1000) {
      pumpState = ChangePumpState(); // Stops filtering the system
      WasteFull();
      
      weightClockStart = millis();
      wasteWeight = WeightCheck(waste, "WASTE");
      pumpState = CheckPumpState();
      
    }

  }
}

// Pre-programmed filtering protocol
void PreProgram() {
  gatekeeper = false;
  bufferFiltered = 0;
  sampleFiltered = 0;
  wasteFiltered = 0;
  sampleAdded = 0;

  if (cycle > -1 && cycle <5 ) {
    gatekeeper = true;
  }

  while (cycle == -1) {
    UserCheckpoint(gatekeeper);
    if (popupCheck == OK) {
      cycle = 0;
      popupCheck = NONE;
    } else if (popupCheck == CANCEL) {
      popupCheck = NONE;
      return;
    }
  } 

  if (gatekeeper) {    

    while (cycle <= 4 && cycle >= 0) {

      switch (cycle) {
        case 0:
          SendUpdate("SYSTEM:Running");

          AddBuffer(50);
          if (stopCheck) break;

          PrimeSystem();
          if (stopCheck) break;
          cycle = 1;
          break;

        case 1:
          SendUpdate("STAGE:Sample");
          //Serial.println("Filtering: Sample");
          Filter();
          if (stopCheck) break;
          //Serial.println("1st Filter: Complete");
          //Serial.println("Adding buffer");
          if (sampleAdded < 1) {
            AddBuffer(200);
          } else {
            float remaining_buffer = sampleAdded - 50;
            AddBuffer(remaining_buffer);
          }

          if (stopCheck) break;
          //Serial.println("Buffer added -- Next Cycle");
          cycle = 2;
          //Serial.print("Cycle: ");
          //Serial.println(cycle);
          break;
        case 2:
          SendUpdate("STAGE:Wash 1");
          Filter();
          if (stopCheck) break;
          //Serial.println("1st Wash complete");
          //Serial.println("Adding buffer");
          if (sampleAdded < 1) {
            AddBuffer();
          } else {
            AddBuffer(sampleAdded);
          }

          if (stopCheck) break;
          //Serial.println("Buffer added -- Next Cycle");
          cycle = 3;
          //Serial.print("Cycle: ");
          //Serial.println(cycle);
          break;
        case 3:
          SendUpdate("STAGE:Wash 2");
          Filter();
          if (stopCheck) break;
          //Serial.println("2nd Wash complete");
          //Serial.print("Adding buffer");
          if (sampleAdded < 1) {
            AddBuffer();
          } else {
            AddBuffer(sampleAdded);
          }
          
          if (stopCheck) break;
          //Serial.println("Buffer added -- Next Cycle");
          cycle = 4;
          //Serial.print("Cycle: ");
          //Serial.println(cycle);
          break;
        case 4:
          SendUpdate("STAGE:Wash 3");
          Concentrate();
          if (stopCheck) break;
          //Serial.println("Concentration complete");
          SendUpdate("USER_INPUT:CONCENTRATED");
          cycle = -1;
          SendUpdate("STAGE:IDLE");
          //Serial.print("Cycle: ");
          //Serial.println(cycle);
          break;

      }

      if (stopCheck) {
        pumpState = CheckPumpState();
        if (pumpState == ON) {
          PumpOff();
          pumpState = CheckPumpState();
        }
        SendUpdate("USER_INPUT:STOP_PROGRAM");
        stopCheck = false;
        return;
      } else if (popupCheck == CANCEL) {
        popupCheck = NONE;
        PumpOff();
        pumpState = CheckPumpState();
        OpenValve(bpValve);
        return;
      }
    }
    
  }

 cycle = -1;
 OpenValve(bpValve);
 SampleAndBuffer(inletValve);
 return;

}

void setup() {
  Serial.begin(9600);

  // Initialize Peristaltic Pump
  int pump_baud = 9600;
  Serial1.begin(pump_baud, SERIAL_8E1); 
  pump.begin(1, Serial1);

  // Initialize Communications with Touchscreen
  int screen_baud = 9600;
  Serial2.begin(screen_baud, SERIAL_8N1);

  ScreenReady();

  pump.writeSingleRegister(CONTROL_MODE, 0); // Sets communication control mode
  delay(100);
  pump.writeSingleRegister(START_STOP, 0); // Ensure pump is off
  delay(100);
  pump.writeSingleRegister(PUMP_DIR, 1); // Set pump direction CCW
  delay(100);
  pump.writeSingleRegister(PUMP_SPEED, 500); // Set pump speed to 50 RPM
  delay(100);

  // Initialize Backpressure Pinch Valve
  bpValve.setMaxSpeed(5000); // Sets the maximum speed to 5000 steps/second
  bpValve.setAcceleration(1000); // Sets acceleration to 1000 steps/s/s

  // Initialize 3-Way Inlet Pinch Valve
  inletValve.setMaxSpeed(5000); // Sets the maximum speed to 5000 steps/second
  inletValve.setAcceleration(1000); // Sets acceleration to 1000 steps/s/s

  //Initialize Homing Buttons
  pinMode(bpButton_Pin, INPUT);
  pinMode(inletBufferButton_Pin, INPUT);
  pinMode(inletSampleButton_Pin, INPUT);

  // Initialize Waste Scale
  waste.begin(waste_DTPin, waste_SCKPin);
  waste.tare(10);
  waste.set_scale(waste_cal);
  WeightCheck(waste, "WASTE");

  // Initialize Sample Scale
  sample.begin(sample_DTPin, sample_SCKPin);
  sample.tare(10);
  sample.set_scale(sample_cal);
  WeightCheck(sample, "SAMPLE");

  // Initialize Buffer Scale
  buffer.begin(buffer_DTPin, buffer_SCKPin);
  buffer.tare(10);
  buffer.set_scale(buffer_cal);
  WeightCheck(buffer, "BUFFER");

  // Initialize pressure sensors
  pinMode(pSensor1, INPUT);
  pinMode(pSensor2, INPUT);

  HomeBP();
  HomeInlet();

}

void loop() {
  static unsigned long manualClock;
  static unsigned long startClock = millis();
  static float loopBuffer = 0;
  static float loopWaste = 0;
  static float loopSample = 0;
  float analog1, analog2;
  float voltage1, voltage2;
  float pressure1, pressure2;
  int minP_analog = 102;
  int maxP_analog = 921;
  
  UserCheckpoint(gatekeeper);

  if (manualMode) {
    manualClock = millis() - startClock;

    if (manualClock >= 1000) {
      loopWaste = WeightCheck(waste, "WASTE");
      loopSample = WeightCheck(sample, "SAMPLE");
      loopBuffer = WeightCheck(buffer, "BUFFER");
      
      //Pressure sensor pressure readings for Honeywell MIPAN2XX050PAAAX
      pressure1 = (analogRead(pSensor1)*50.0-5100)/819;
      pressure2 = (analogRead(pSensor2)*50.0-5100)/819;

      Serial.print("Pressure output (P1): ");
      Serial.print(pressure1);
      Serial.println(" psia");
      Serial.print("Pressure output (P2): ");
      Serial.print(pressure2);
      Serial.println(" psia");

      startClock = millis();
    }

    SendUpdate("UPDATE:BPVLV");
    delay(100);
    MessageHandler();

    if (TMP) {
      TMP_Feedback();
    }
    

    if (loopWaste >= 1000) {
      WasteFull();
      loopWaste = WeightCheck(waste, "WASTE");
    } else if (loopSample >= 490) {
      SampleFull();
      loopSample = WeightCheck(sample, "SAMPLE");
    }
    
  }
}
