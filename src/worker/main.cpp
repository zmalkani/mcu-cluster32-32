#include <Arduino.h>
#include <ch32v00x_gpio.h>
#include <ch32v00x_rcc.h>
#include <ch32v00x_spi.h>

#define STATUS PD4
#define USER PD5

#define SCK PC5
#define MOSI PC6
#define MISO PC7
#define CS PC1

uint8_t ack = 0xA5;

void setup(){
    pinMode(STATUS, OUTPUT);
    
    pinMode(SCK, INPUT);
    pinMode(MOSI, INPUT);
    pinMode(MISO, OUTPUT);
    pinMode(CS, INPUT_PULLUP);

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_SPI1, ENABLE);
    GPIO_InitTypeDef miso = {GPIO_Pin_7, GPIO_Speed_10MHz, GPIO_Mode_AF_PP};
    GPIO_Init(GPIOC, &miso);
    SPI_InitTypeDef spi; //creates new variable to hold spi settings
    SPI_StructInit(&spi); //fills spi variable with default settings
    spi.SPI_Mode = SPI_Mode_Slave; //Makes ch32 slave in spi setup
    spi.SPI_NSS = SPI_NSS_Hard; //makes ch32 slave use hardware nss (cs) pin
    spi.SPI_CPOL = SPI_CPOL_High; //makes ch32 cs pin active low (high when idle) as configed in esp32 master
    spi.SPI_CPHA = SPI_CPHA_2Edge; //makes ch32 start read on 2nd clock edge (part of spi mode 3)
    SPI_Init(SPI1, &spi); //apply said settings to SPI1
    SPI_Cmd(SPI1, ENABLE); //enable SPI1 
    SPI_I2S_SendData(SPI1, ack); //loads ack byte before esp32 starts transfer - ch32 i2s and spi share same data register
}

void loop(){
     if (SPI_I2S_GetFlagStatus(SPI1, SPI_I2S_FLAG_RXNE) == SET) { //checks if data received via RXNE flag
        uint8_t received = SPI_I2S_ReceiveData(SPI1); //takes from buffer and saves to received variable
        SPI_I2S_SendData(SPI1, ack); //loads another ack
        if (received == 0xFF) { // checks if received byte is 0xFF, if so toggles status pin
            digitalToggle(STATUS); // toggles status pin
        }
    }
}