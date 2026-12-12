#include "motion.h"
#include <Wire.h>
#include <mbed.h>

#define IMU_ADDR 0x6A

static bool writeRegister(uint8_t reg, uint8_t value) {
    Wire1.beginTransmission(IMU_ADDR);
    Wire1.write(reg);
    Wire1.write(value);
    return Wire1.endTransmission() == 0;
}

static bool readRegisters(uint8_t reg, uint8_t *data, uint8_t length) {
    Wire1.beginTransmission(IMU_ADDR);
    Wire1.write(reg);

    if (Wire1.endTransmission(false) != 0) {
        return false;
    }

    if (Wire1.requestFrom(IMU_ADDR, length) != length) {
        return false;
    }

    for (uint8_t i = 0; i < length; i++) {
        data[i] = Wire1.read();
    }

    return true;
}

static int16_t decodeAxis(const uint8_t *data) {
    return (int16_t)(((uint16_t)data[1] << 8) | data[0]);
}


bool initIMU() {
    //configure imu power pin
    pinMode(PIN_LSM6DS3TR_C_POWER, OUTPUT);

    //enable high-drive gpio mode
    NRF_P1->PIN_CNF[8] =
        (GPIO_PIN_CNF_DIR_Output << GPIO_PIN_CNF_DIR_Pos) |
        (GPIO_PIN_CNF_INPUT_Disconnect << GPIO_PIN_CNF_INPUT_Pos) |
        (GPIO_PIN_CNF_PULL_Disabled << GPIO_PIN_CNF_PULL_Pos) |
        (GPIO_PIN_CNF_DRIVE_H0H1 << GPIO_PIN_CNF_DRIVE_Pos) |
        (GPIO_PIN_CNF_SENSE_Disabled << GPIO_PIN_CNF_SENSE_Pos);

    //power on the imu
    digitalWrite(PIN_LSM6DS3TR_C_POWER, HIGH);
    delay(100);

    //initialize internal i2c bus
    Wire1.begin();
    Wire1.setClock(100000);
    delay(100);

    Serial.println("Scanning internal I2C bus...");

    //scan for connected devices
    for (uint8_t addr = 1; addr < 127; addr++) {
        Wire1.beginTransmission(addr);

        if (Wire1.endTransmission() == 0) {
            Serial.print("Device found at 0x");
            Serial.println(addr, HEX);
        }
    }

    //verify sensor identity
    uint8_t id = 0;

    if (!readRegisters(0x0F, &id, 1)) {
        Serial.println("WHO_AM_I register read failed");
        return false;
    }

    Serial.print("WHO_AM_I: 0x");
    Serial.println(id, HEX);

    if (id != 0x6A) {
        Serial.println("Unexpected IMU identity");
        return false;
    }

    //enable block data update and auto increment
    if (!writeRegister(0x12, 0x44)) {
        Serial.println("CTRL3_C write failed");
        return false;
    }

    //configure accelerometer
    if (!writeRegister(0x10, 0x4C)) {
        Serial.println("Accelerometer configuration failed");
        return false;
    }

    //configure gyroscope
    if (!writeRegister(0x11, 0x48)) {
        Serial.println("Gyroscope configuration failed");
        return false;
    }

    delay(50);
    return true;
}


bool readIMU(IMUSample &sample) {
    uint8_t data[12];

    //read all six axes in one i2c transaction
    if (!readRegisters(0x22, data, 12)) {
        return false;
    }

    sample.timestamp = millis();

    //convert gyroscope readings to degrees per second
    sample.gx = decodeAxis(&data[0]) * 0.035f;
    sample.gy = decodeAxis(&data[2]) * 0.035f;
    sample.gz = decodeAxis(&data[4]) * 0.035f;

    //convert accelerometer readings to g
    sample.ax = decodeAxis(&data[6]) * 0.000244f;
    sample.ay = decodeAxis(&data[8]) * 0.000244f;
    sample.az = decodeAxis(&data[10]) * 0.000244f;

    return true;
}
