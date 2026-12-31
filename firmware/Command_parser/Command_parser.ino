#include <ESP32Servo.h>

int servoPin=16;
int initialPos=90;
int finalPos=60;

Servo penServo;
int currentPos = initialPos;

#include <FastAccelStepper.h>
FastAccelStepperEngine engine = FastAccelStepperEngine();

int EN = 15; //Setting Enable pin for both motors

//Shoulder Stepper
int STEP1 = 4;
int DIR1 = 5;

//Elbow Stepper
int STEP2 = 6;
int DIR2 = 7;

//STEP_PER_DEG = (200 * 8 * 3)/360.0
//200 steps for one full revolution
//3:1 gear ratio for pulley
//(1/8) microstepping 
float STEP_PER_DEG = (200 * 8 * 3) / 360.0;

//Homing pins
int HOM1 = 10;
int HOM2 = 11;

//Parking angles, update after assembly and testing
float parkq1 = 0.00;
float parkq2 = 0.00;

//max/min angles, update after assembly and testing
float q1max = 180.00;
float q2max = 180.00;
float q1min = 0.00;
float q2min = 0.00;

//Error LED pin
int errorLED = 2;

//using nullptr to prevent ESP32 from crashing if motor initialization fails (if motor object fails to connect to chosen ESP32 pins)
FastAccelStepper *Stepper1 = nullptr; 
FastAccelStepper *Stepper2 = nullptr;

//homing function
void homeMotors()
{//Slow down speed for Homing so it damage anything on hardstop
    Stepper1->setSpeedInHz(500);
    Stepper2->setSpeedInHz(500);

    //Homing
    Stepper1->runBackward();
    Stepper2->runBackward();
    while (Stepper1->isRunning() || Stepper2->isRunning())
    {
    if (digitalRead(HOM1) == LOW && Stepper1->isRunning())
    {Stepper1->forceStop();
    Stepper1->setCurrentPosition(0);}
    
    if (digitalRead(HOM2) == LOW && Stepper2->isRunning())
    {Stepper2->forceStop();
    Stepper2->setCurrentPosition(0);}
    delay(1);}
}

void setup() {

  Serial.begin(115200); //begins communication at 115200

  //Serial.available(); checks if any commands had been sent from the laptop
  penServo.setPeriodHertz(50);//sets how often the ESP32 sends a pulse to the servo, 50 times per second
  //1000/50 = 20, so one pulse every 20 miliseconds
  penServo.attach(servoPin, 500, 2400); //attaches servo to pin 16 and sets the pulse width to between 0.5 ms (500 microseconds) and 2.4 ms (2400 microseconds)
  //specifically 0.5 ms and 2.4 ms to match servos expected pulse range
  engine.init(); //Initializes the stepper ques and begins the background timer on the ESP32

  //Initializing stepper variables and connecting them to chosen pins for STEP on the esp32
  Stepper1 = engine.stepperConnectToPin(STEP1); 
  Stepper2 = engine.stepperConnectToPin(STEP2);

  //Setting DIR pins and EN pin for each motor
  if (Stepper1) {Stepper1->setDirectionPin(DIR1);
  Stepper1->setEnablePin(EN);
  //energizing motor coils, holding torque prevents motor being turned by hand
  Stepper1->enableOutputs();
  //setting speed to 1700 steps per second
  Stepper1->setSpeedInHz(1700);
  //setting acceleration to 1000 steps per second^2
  Stepper1->setAcceleration(1000);}

  if (Stepper2) 
  {Stepper2->setDirectionPin(DIR2);
  Stepper2->setEnablePin(EN);
  //energizing motor coils
  Stepper2->enableOutputs();
  //setting speed to 1700 steps per second
  Stepper2->setSpeedInHz(1700);
  //setting acceleration to 1000 steps per second^2
  Stepper2->setAcceleration(1000);}

  //Homing, Tells ESP32 to read input voltages from these pins and uses an internal pull up resistor to prevent floating inputs, HIGH by default or LOW when incoming voltage drops enough
  pinMode(HOM1, INPUT_PULLUP);
  pinMode(HOM2, INPUT_PULLUP);

  //error LED
  pinMode(errorLED, OUTPUT);

  Serial.println("Ready");

  //call homing function so home motors so S command can work properly
  homeMotors();
}

void loop() {
  //exit loop if no commands have been sent
  if (!Serial.available()) return;

  String command = Serial.readStringUntil('\n');
  command.trim(); //removing \n and \r and blank spaces before and after line

  if (command.length() == 0) return; //If line is blank exit loop
  
  //Pen up command to initial position, 90 degrees up
  if (command == "P 0")
  {penServo.write(initialPos);
  //Communicates to the laptop that pen has been moved
  Serial.println("ok");
  //Keeping track of position for S command
  currentPos = initialPos;}

  //Pen down command to final position, 60 degrees down
  else if (command == "P 1")
  {penServo.write(finalPos);
  //Communicates to the laptop that pen has been moved
  Serial.println("ok");
  //Keeping track of position for S command
  currentPos = finalPos;}

  //M is the command to move, q1 is target shoulder joint angle in degrees, q2 is target elbow joint angle in degrees
  else if (command.startsWith("M "))
  { float q1 = 0, q2 = 0; //initializing q1 and q2 at zero
    //sscanf() is stribg scan formatted
    //sscanf() takes the angle values and matches it to the format we gave it "M %f %f" then it assigns those values for q1 and q2
    //& gives the memory adress operator, this allows sscanf() to assign the angle values to the memory adresses of q1 and q2
    //c_str() removes the trim() and startsWith() from the text to make it compatible with the sscanf() function
    //if statement makes it so that it will only run if both angle values have been assigned to q1 and q2
    if (sscanf(command.c_str(), "M %f %f", &q1, &q2) == 2)

    //lround rounds to the nearest step
    {if (!Stepper1->isRunning())
    {
    if (q1 > q1max || q1 < q1min)
    {//printing error message
    Serial.println("err angle out of range");
    //error LED
    digitalWrite(errorLED, HIGH);
    delay(1000);
    digitalWrite(errorLED, LOW);
    delay(500);
    //exiting loop
    return;
    }
    
    else if (q1 <= q1max && q1 >= q1min)
    {Stepper1->moveTo(lround(q1 * STEP_PER_DEG));}}


    if (!Stepper2->isRunning())
    { if (q2 > q2max || q2 < q2min)
      {//printing error message
      Serial.println("err angle out of range");
      Serial.println("err angle out of range");
      //error LED
      digitalWrite(errorLED, HIGH);
      delay(1000);
      digitalWrite(errorLED, LOW);
      delay(500);
      //exiting loop
      return;}

      else if (q2 <= q2max && q2 >= q2min)
      {Stepper2->moveTo(lround(q2 * STEP_PER_DEG));}
    }
    }

    Serial.println("ok");}

    // || is or
    else if (command == "H")

    {penServo.write(initialPos);
     //updating pen position
     currentPos = initialPos;
    //use delay so pen can move all the way up before motors start moving arms
    delay(500);

    //Slow down speed for Homing so it damage anything on hardstop
    Stepper1->setSpeedInHz(500);
    Stepper2->setSpeedInHz(500);

    //Homing
    Stepper1->runBackward();
    Stepper2->runBackward();
    while (Stepper1->isRunning() || Stepper2->isRunning())
    {
    if (digitalRead(HOM1) == LOW && Stepper1->isRunning())
    {Stepper1->forceStop();
    Stepper1->setCurrentPosition(0);}
    
    if (digitalRead(HOM2) == LOW && Stepper2->isRunning())
    {Stepper2->forceStop();
    Stepper2->setCurrentPosition(0);}
    delay(1);}

    //returning motors back to operational speed
    Stepper1->setSpeedInHz(1700);
    Stepper2->setSpeedInHz(1700);
    
    Serial.println("ok");
    }

    //getCurrentPosition() returns the current position of stepper motors in steps
    else if (command == "S")
    {float q1 = (Stepper1->getCurrentPosition() / STEP_PER_DEG);
    float q2 = (Stepper2->getCurrentPosition() / STEP_PER_DEG);

    //printing the angles to two decimal places and the pen servos position
    Serial.printf("%.2f %.2f %d\n", q1, q2, currentPos);

    Serial.println("ok");}

    else if (command == "K")
    {Stepper1->moveTo(lround(parkq1 * STEP_PER_DEG));
    Stepper2->moveTo(lround(parkq2 * STEP_PER_DEG));
    Serial.println("ok");}
    
    else 
    {Serial.println("err unknown command");
    digitalWrite(errorLED, HIGH);
    delay(1000);
    digitalWrite(errorLED, LOW);
    delay(500);}
    } 
    
    

