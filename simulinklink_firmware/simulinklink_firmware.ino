//#include <Wire.h>

//#include "adc_dac.h"

// #define DEBUG

uint8_t incomingByte = 0; // for incoming serial data

#define BAUD_RATE 115200

#define INTERVAL_MS 1 // how often to relay information
#define CURRENT_CYCLE (millis() / INTERVAL_MS)
#define SEND_AFTER_RECEIVE true // whether input data should only be sent after receiving output data.

#define OUT_PIN 0
#define CHANNEL_COUNT 8

uint16_t outChannels[CHANNEL_COUNT];
uint16_t inChannels[CHANNEL_COUNT];

bool outChannelsUpdate[CHANNEL_COUNT];

#ifdef DEBUG
uint16_t maxInput[CHANNEL_COUNT];
uint16_t minInput[CHANNEL_COUNT];

#endif

void setup() {
  // put your setup code here, to run once:
  for (uint8_t i = 0; i < CHANNEL_COUNT; i++) {
    outChannels[i] = 0;
    inChannels[i] = 0;
    outChannelsUpdate[i] = false;
  }

  #ifdef DEBUG
  for (uint8_t i = 0; i < CHANNEL_COUNT; i++) {
    maxInput[i] = 32768;
    minInput[i] = 32768;
  }
  #endif

  adcdac_setup();
  
  Serial.begin(BAUD_RATE);

//  pinMode(OUT_PIN,OUTPUT);

//  digitalWrite(OUT_PIN,HIGH);

//  Wire.begin(); // join i2c bus (address optional for master)
}

bool out = false;

uint32_t cycle = 0;


#ifdef DEBUG
uint32_t prevtime = millis();
#endif

void loop() {
  // wait
  #ifdef DEBUG
  int reads = 0;
  #endif
  bool receivedPacket = false;
  do {
    // read serial
    while (Serial.available() >= 4) {

      // read channel & value
      uint8_t outChannel = Serial.read();
      uint16_t value = Serial.read();
      value += Serial.read() << 8;

      Serial.read(); // clear stop byte

      if (outChannel == 0xFF) { // realign request. send as many packets as needs to be realigned.
        if (value == 0)
          continue;
        for (uint16_t i = value; i < 18; i++) 
          Serial.write(0xFF);
        continue;
      }
      if (outChannel >= CHANNEL_COUNT) continue; // invalid channel address. skip.
  
      outChannelsUpdate[outChannel] = true;
      receivedPacket = true;
      
      // read 16bit val
      outChannels[outChannel] = value;
      
      #ifdef DEBUG
      reads++;
      #endif
    }
    // write dac
    for (uint8_t i = 0; i < CHANNEL_COUNT; i++) {
      if (!outChannelsUpdate[i]) continue;
      outChannelsUpdate[i] = false;
      dacSetCode(i, outChannels[i]);
    }
  } while (
      CURRENT_CYCLE == cycle ||
      SEND_AFTER_RECEIVE ? 
        !receivedPacket : false
  );
  cycle = CURRENT_CYCLE;
  // read adc

  for (uint8_t i = 0; i < CHANNEL_COUNT; i++) {
    inChannels[i] = adcReadRaw(i);
  }

  #ifdef DEBUG

  inChannels[6] = millis() - prevtime;
  inChannels[7] = reads;
  prevtime = millis();

  #endif

  // write serial
  Serial.write(0);
  for (uint8_t i = 0; i < CHANNEL_COUNT; i++) {
    Serial.write(inChannels[i] & 0xFF);
    Serial.write(inChannels[i] >> 8);
  }
  Serial.write('\n');
  
  //Serial.flush();  
}
