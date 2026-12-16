#include <Servo.h>
#include <math.h>

Servo servoPitch; 
Servo servoYaw;

int centerPosPitch = 90;
int centerPosYaw = 82;
int sweepRadius = 25;  // Radius of the circle in degrees
float currentAngle = 0.0; // Angle in radians
bool isRunning = false; 

void setup() {
  Serial.begin(9600);
  servoPitch.attach(7); 
  servoYaw.attach(6);
  delay(5000);
  
  // Center immediately on boot
  servoPitch.write(centerPosPitch);
  servoYaw.write(centerPosYaw);
  
  Serial.println("System Ready. Servos centered at 90.");
  Serial.println("Type 'r' to RUN the circular sweep.");
  Serial.println("Type 's' to STOP and return to center.");
}

void loop() {
  if (Serial.available() > 0) {
    char command = Serial.read();
    
    if (command == 'r') {
      Serial.println("Running circular gimbal sweep...");
      isRunning = true;
    } 
    else if (command == 's') {
      Serial.println("Stopping and centering...");
      isRunning = false; 
      
      // Reset variables and servos to center
      currentAngle = 0.0;
      servoPitch.write(centerPosPitch);
      servoYaw.write(centerPosYaw);
    }
  }

  if (isRunning) {
    // Calculate the offsets using sine and cosine
    int pitchOffset = round(sweepRadius * cos(currentAngle));
    int yawOffset = round(sweepRadius * sin(currentAngle));
    
    // Apply the offsets to the center position
    servoPitch.write(centerPosPitch + pitchOffset);
    servoYaw.write(centerPosYaw + yawOffset);
    
    // Increment the angle by a small amount
    currentAngle += 0.05; 
    
    // Reset the angle after a full circle (2*PI radians) to prevent overflow
    if (currentAngle >= 2 * PI) {
      currentAngle = 0.0;
    }
    
    // Delay sets the overall speed of the circular motion
    delay(10); 
  }
}