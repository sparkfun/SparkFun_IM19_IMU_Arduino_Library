/*
  Read the raw accelerometer, gyro and magnetometer readings from the IM19
  By: Nathan Seidle
  SparkFun Electronics
  Date: December 18th, 2026
  License: MIT. Please see LICENSE.md for more information.

  The IM19 outputs raw MEMS readings at 100Hz once AT+MEMS_OUTPUT is turned on. No GNSS fix is needed.
  Accelerometer is in g, gyro in rad/s, magnetometer in uT (uncalibrated).

  This example assumes the IM19 UART1 is connected to Serial1 at 115200bps.
*/

#include <SparkFun_IM19_IMU_Arduino_Library.h> //Click here to get the library: http://librarymanager/All#SparkFun_IM19_IMU

IM19 myIMU;

#define pin_RX 16 // Change to match your hardware
#define pin_TX 17

unsigned long lastPrint = 0;

void setup()
{
    Serial.begin(115200);
    delay(250);
    Serial.println("IM19 raw MEMS example");

    Serial1.begin(115200, SERIAL_8N1, pin_RX, pin_TX);

    if (myIMU.begin(Serial1) == false)
    {
        Serial.println("IM19 failed to respond. Check wiring. Freezing...");
        while (true)
            ;
    }

    if (myIMU.enableMemsUART1() == false)
        Serial.println("Failed to enable MEMS output");
}

void loop()
{
    myIMU.update(); // Parse all incoming frames

    if (millis() - lastPrint > 200)
    {
        lastPrint = millis();

        IM19_MEMS_data_t mems;
        if (myIMU.getMems(mems) == false)
        {
            Serial.println("No MEMS data yet");
            return;
        }

        Serial.printf("Accel (g): %0.4f %0.4f %0.4f  Gyro (rad/s): %0.4f %0.4f %0.4f  Mag (uT): %0.2f %0.2f %0.2f\r\n",
                      mems.accelX, mems.accelY, mems.accelZ, mems.gyroX, mems.gyroY, mems.gyroZ, mems.magX,
                      mems.magY, mems.magZ);
    }
}
