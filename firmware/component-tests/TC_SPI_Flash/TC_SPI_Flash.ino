#include <SPI.h>
#include <Adafruit_SPIFlash.h>

// Define Chip Select Pins for the shared bus
const int SD_CS = 9;
const int FLASH_CS = 10;

// Set up the Flash transport on the hardware SPI bus
Adafruit_FlashTransport_SPI flashTransport(FLASH_CS, SPI);
Adafruit_SPIFlash flash(&flashTransport);

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 3000); 

  Serial.println("--- GD25Q16 SPI Flash Hardware Test ---");

  // CRITICAL: Disable the MicroSD card so it doesn't hijack the bus
  pinMode(SD_CS, OUTPUT);
  digitalWrite(SD_CS, HIGH);

  // Initialize the Flash Chip
  if (!flash.begin()) {
    Serial.println("Error: Flash chip not found! Check wiring and pull-up resistors.");
    while (1); // Halt execution
  }

  // Request the manufacturer ID
  Serial.print("Success! Flash initialized. JEDEC ID: 0x");
  Serial.println(flash.getJEDECID(), HEX);
  
  // Calculate and print the storage size
  Serial.print("Flash size detected: ");
  Serial.print(flash.size() / 1024);
  Serial.println(" KB");
}

void loop() {
  // Empty - Test runs once on boot
}