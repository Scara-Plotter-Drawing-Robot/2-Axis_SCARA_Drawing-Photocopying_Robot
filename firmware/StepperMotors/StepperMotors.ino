#include <FastAccelStepper.h> //better to use than the AccelStepper library for projects that need real time calculations, will help prevent motor stutters

FastAccelStepperEngine engine = FastAccelStepperEngine(); //initializing engine object for stepper controls

//Nema 17 Stepper takes 200 full steps per revolution with a 1.8 degree step angle
//STEP when this pin is flicked on the motor takes step
//DIR an output of HIGH spins it in one direction and LOW in the opposite direction
//EN turns the motor's magnetic hold on or off
//The TMC2209 divides each full step into 8 microsteps
//Speed=steps/sec, Acceleration=steps/sec^
// pointer operator (->) tells the code to follow the pointer's address to the actual motor object and call the function on it.

int EN = 17; //Setting Enable pin for both motors

//Shoulder Stepper
int STEP1 = 4;
int DIR1 = 5;

//Elbow Stepper
int STEP2 = 6;
int DIR2 = 7;

//setting pin used for setting the current on each driver
int UART_TX
//setting pin used for recieveing signals from the driver
int UART_RX

//using nullptr to prevent ESP32 from crashing if motor initialization fails (if motor object fails to connect to chosen ESP32 pins)
FastAccelStepper *Stepper1 = nullptr; 
FastAccelStepper *Stepper2 = nullptr;

void setup() {

  engine.init(); //Initializes the stepper ques and begins the background timer on the ESP32

  //Initializing stepper variables and connecting them to chosen pins for STEP on the esp32
  Stepper1 = engine.stepperConnectToPin(STEP1); 
  Stepper2 = engine.stepperConnectToPin(STEP2);

  //Setting DIR pins and EN pin for each motor
  if (Stepper1) {Stepper1->setDirectionPin(DIR1);
  Stepper1->setEnablePin(EN);
  //energizing motor coils, holding torque prevents motor being turned by hand
  Stepper1->enableOutputs();
  //setting speed to 500 steps per second
  Stepper1->setSpeedInHz(1700);
  //setting acceleration to 200 steps per second^2
  Stepper1->setAcceleration(1000);}

  if (Stepper2) 
  {Stepper2->setDirectionPin(DIR2);
  Stepper2->setEnablePin(EN);
  //energizing motor coils
  Stepper2->enableOutputs();
  //setting speed to 500 steps per second
  Stepper2->setSpeedInHz(1700);
  //setting acceleration to 200 steps per second^2
  Stepper2->setAcceleration(1000);}

}

void loop() {

//move(steps) moves motor from its current position a specified number of steps, positive = forward, negative = backwards
//moveTo(position) moves the motor to an exact position
//runForward() spins the motor continiously forward at a given speed
//runBackward() spins the motor continiously in the reverse direction at a given speed
//keepRunning() spins motor continously in the direction its currently going
//stopMove() Decelerates motor to a complete stop while keeping track of step position
//forceStop Cuts off step pulses for an emergency stop can cause skipped steps

  //using if statement to check whether motor is already moving before sending another command to move, ! is the NOT operator so this if statement checks if stepper 1 isnt already running
  if (!Stepper1-> isRunning())
  //tells motor to move counterclockwise for 200 steps which is one full revolution
  {Stepper1->runForward();}

  if (!Stepper2-> isRunning())
  //tells motor to move continuously clockwise for 200 steps which is one full revolution
  {Stepper2->runForward();}

  //delay(1000); //pauses for one second

}
