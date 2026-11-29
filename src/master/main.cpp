#include <Arduino.h>
#include <SPI.h>

#define SPI_SCK_PIN 17
#define SPI_MOSI_PIN 18
#define SPI_MISO_PIN 8
#define CS1 4
#define CS2 5
#define CS3 6
#define CS4 7
#define CS5 15
#define CS6 16


static uint8_t bootReply;

void setup(){
    Serial.begin(9600);
    pinMode(CS1, OUTPUT);
    digitalWrite(CS1, HIGH);

    SPI.begin(SPI_SCK_PIN, SPI_MISO_PIN, SPI_MOSI_PIN);
    SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE3));
    digitalWrite(CS1, LOW);
    bootReply = SPI.transfer(0xFF);
    digitalWrite(CS1, HIGH);
    SPI.endTransaction();
}

void loop(){
    delay(1000);
}
