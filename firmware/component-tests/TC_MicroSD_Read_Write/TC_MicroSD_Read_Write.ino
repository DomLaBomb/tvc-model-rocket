#include <SD.h>
#include <SPI.h>

// Define Chip Select Pins
const int SD_CS = 9;
const int FLASH_CS = 10;

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 3000); // Wait for native USB
  
  Serial.println("--- MicroSD Card SPI Test ---");
  
  // CRITICAL: Disable the Flash chip so it doesn't interrupt the SD card
  pinMode(FLASH_CS, OUTPUT);
  digitalWrite(FLASH_CS, HIGH);
  
  Serial.println("Initializing SD card on SPI Bus...");
  
  // Initialize the SD card using Pin 9 for CS
  if (!SD.begin(SD_CS)) {
    Serial.println("Initialization failed! Check wiring and ensure a FAT32 formatted SD card is inserted.");
    while (1); // Halt if failed
  }
  Serial.println("Initialization done.");
  
  // Test 1: Write to a file
  File testFile = SD.open("testlog.txt", FILE_WRITE);
  if (testFile) {
    Serial.println("Writing data to testlog.txt...");
    testFile.println("Teensy 4.0 SPI SD Card Test Successful!");
    testFile.println("Sensors are ready for logging.");
    testFile.close();
    Serial.println("Write complete.");
  } else {
    Serial.println("Error: Could not open testlog.txt for writing.");
  }
  
  // Test 2: Read it back
  testFile = SD.open("testlog.txt");
  if (testFile) {
    Serial.println("Reading from testlog.txt:");
    Serial.println("-------------------------");
    while (testFile.available()) {
      Serial.write(testFile.read());
    }
    Serial.println("-------------------------");
    testFile.close();
  } else {
    Serial.println("Error: Could not open testlog.txt for reading.");
  }
}

void loop() {
  // Empty - the test only needs to run once on boot
}