/*
  This is a library to control IM19 GNSS tilt compensation sensors.

  https://github.com/sparkfun/SparkFun_IM19_IMU_Arduino_Library
  Best used with the UM980 Breakout: https://www.sparkfun.com/products/23286

  Development environment specifics:
  Arduino IDE 1.8.x

  This library is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; without even the implied warranty of
  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
  Lesser General Public License for more details.

*/

#ifndef _SPARKFUN_IM19_IMU_ARDUINO_LIBRARY_H
#define _SPARKFUN_IM19_IMU_ARDUINO_LIBRARY_H

#include "Arduino.h"

#define IM19_CHECK_POINTER_BOOL(packetPointer, initPointer)                                                                 \
    {                                                                                                                  \
        if (packetPointer == nullptr)                                                                                  \
            initPointer();                                                                                             \
        if (packetPointer == nullptr)                                                                                  \
            return false;                                                                                              \
    }

#define IM19_CHECK_POINTER_VOID(packetPointer, initPointer)                                                                 \
    {                                                                                                                  \
        if (packetPointer == nullptr)                                                                                  \
            initPointer();                                                                                             \
        if (packetPointer == nullptr)                                                                                  \
            return;                                                                                                    \
    }


typedef enum
{
    IM19_RESULT_OK = 0,
    IM19_RESULT_SAVING,
    IM19_RESULT_TIMEOUT_START_BYTE,
    IM19_RESULT_TIMEOUT_DATA_BYTE,
    IM19_RESULT_TIMEOUT_FRAME_LENGTH,
    IM19_RESULT_WRONG_DATA_TYPE,
    IM19_RESULT_COMMAND_ERROR,
    IM19_RESULT_BAD_START_BYTE,
    IM19_RESULT_BAD_CHECKSUM,
    IM19_RESULT_BAD_CRC,
    IM19_RESULT_TIMEOUT,
    IM19_RESULT_TIMEOUT_END_BYTE,
    IM19_RESULT_RESPONSE_OVERFLOW,
    IM19_RESULT_ERROR,
} Im19Result;

enum
{
    IM19_PARSE_STATE_WAITING_FOR_SYNC1 = 0,
    IM19_PARSE_STATE_SYNC2,
    IM19_PARSE_STATE_SYNC3,
    IM19_PARSE_STATE_FRAME,
    IM19_PARSE_STATE_DATA,
    IM19_PARSE_STATE_CHECKSUM,
    IM19_PARSE_STATE_SYNC4,
    IM19_PARSE_STATE_SYNC5,
};

#define IM19_PARSE_BUFFER_LENGTH 110 // FMIN = 100 bytes

typedef struct _IM19_PARSE_STATE
{
    uint8_t state;
    uint8_t buffer[IM19_PARSE_BUFFER_LENGTH]; // Buffer containing the message
    uint16_t length;
    uint8_t messageType;                 // FMIN, FMIG, FMIM
    uint16_t bytesRemaining;
    uint16_t checksum;
    uint16_t statedChecksum;
} IM19_PARSE_STATE;

typedef struct
{
    double timestamp = 0;
    double latitude = 0;
    double longitude = 0;
    double altitude = 0;
    float rollAngle = 0;
    float pitchAngle = 0;
    float heading = 0;
    float positionAccuracy = 0;
    float accelZeroBiasX = 0;
    float accelZeroBiasY = 0;
    float accelZeroBiasZ = 0;
    float gyroZeroBiasX = 0;
    float gyroZeroBiasY = 0;
    float gyroZeroBiasZ = 0;
    float temperature = 0;
    uint32_t status = 0;
} IM19_NAVI_data_t;

typedef struct
{
    IM19_NAVI_data_t data;
    //void (*callbackPointerPtr)(IM19_NAVI_data_t *);
    //IM19_NAVI_data_t *callbackData;
} IM19_NAVI_t;

typedef struct
{
    double timestamp = 0;
    double latitude = 0;
    double longitude = 0;
    double altitude = 0;
    float northboundSpeed = 0;
    float eastboundSpeed = 0;
    float downwardSpeed = 0;
    float northernPositionVariance = 0;
    float easternPositionVariance = 0;
    float elevationVariance = 0;
    float HRMS = 0;
    float VRMS = 0;
    float HDOP = 0;
    float VDOP = 0;
    uint8_t satellitesInView = 0;
    uint8_t solutionState = 0;
    uint8_t differentialAge = 0;
} IM19_GNSS_data_t;

typedef struct
{
    IM19_GNSS_data_t data;
    //void (*callbackPointerPtr)(IM19_GNSS_data_t *);
    //IM19_GNSS_data_t *callbackData;
} IM19_GNSS_t;

// Raw sensor readings from the MEMS message, output at 100Hz when enabled with AT+MEMS_OUTPUT
typedef struct
{
    double timestamp = 0; // hhmmss.ss
    float accelX = 0;     // g
    float accelY = 0;
    float accelZ = 0;
    float gyroX = 0; // rad/s
    float gyroY = 0;
    float gyroZ = 0;
    float magX = 0; // uT. Listed as reserved in the v1.4.1 integration guide, magnetometer in the v1.1 manual
    float magY = 0;
    float magZ = 0;
} IM19_MEMS_data_t;

typedef struct
{
    IM19_MEMS_data_t data;
} IM19_MEMS_t;

const uint8_t im19Sync1 = 'f';
const uint8_t im19Sync2 = 'm';
const uint8_t im19Sync3 = 'i';
const uint8_t im19Sync4 = 'e';
const uint8_t im19Sync5 = 'd';
const uint8_t im19ResponseStart = '\r'; // Command responses are \r\nOK\r\n\r\n or ERROR
const uint8_t im19MessageTypeNavi = 'n';
const uint8_t im19MessageTypeGnss = 'g';
const uint8_t im19MessageTypeMems = 'm';

const uint8_t offsetSyncA = 0; //'f'
const uint8_t offsetSyncB = 1; //'m'
const uint8_t offsetSyncC = 2; //'i'
const uint8_t offsetDataType = 3;

const uint8_t offsetNaviTimestamp = 4;
const uint8_t offsetNaviLatitude = 12;
const uint8_t offsetNaviLongitude = 20;
const uint8_t offsetNaviAltitude = 28;
const uint8_t offsetNaviNorthboundSpeed = 36;
const uint8_t offsetNaviEastboundSpeed = 40;
const uint8_t offsetNaviDownwardSpeed = 44;
const uint8_t offsetNaviRollAngle = 48;
const uint8_t offsetNaviPitchAngle = 52;
const uint8_t offsetNaviHeading = 56;
const uint8_t offsetNaviPositionAccuracy = 60;
const uint8_t offsetNaviAccelZeroBiasX = 64;
const uint8_t offsetNaviAccelZeroBiasY = 68;
const uint8_t offsetNaviAccelZeroBiasZ = 72;
const uint8_t offsetNaviGyroZeroBiasX = 76;
const uint8_t offsetNaviGyroZeroBiasY = 80;
const uint8_t offsetNaviGyroZeroBiasZ = 84;
const uint8_t offsetNaviTemperature = 88;
const uint8_t offsetNaviStatus = 92;
const uint8_t offsetNaviCheckSum = 96;
const uint8_t im19NaviLength = 96;

const uint8_t offsetGnssTimestamp = 4;
const uint8_t offsetGnssLatitude = 12;
const uint8_t offsetGnssLongitude = 20;
const uint8_t offsetGnssAltitude = 28;
const uint8_t offsetGnssNorthboundSpeed = 36;
const uint8_t offsetGnssEastboundSpeed = 40;
const uint8_t offsetGnssDownwardSpeed = 44;
const uint8_t offsetGnssNorthernPositionVariance = 48;
const uint8_t offsetGnssEasternPositionVariance = 52;
const uint8_t offsetGnssElevationVariance = 56;
const uint8_t offsetGnssHRMS = 72;
const uint8_t offsetGnssVRMS = 76;
const uint8_t offsetGnssHDOP = 80;
const uint8_t offsetGnssVDOP = 84;
const uint8_t offsetGnssSatellitesInView = 88;
const uint8_t offsetGnssSolutionState = 89;
const uint8_t offsetGnssDifferentialAge = 90;
const uint8_t offsetGnssCheckSum = 91;
const uint8_t im19GnssLength = 91;

const uint8_t offsetMemsTimestamp = 4;
const uint8_t offsetMemsAccelX = 12;
const uint8_t offsetMemsAccelY = 16;
const uint8_t offsetMemsAccelZ = 20;
const uint8_t offsetMemsGyroX = 24;
const uint8_t offsetMemsGyroY = 28;
const uint8_t offsetMemsGyroZ = 32;
const uint8_t offsetMemsMagX = 36;
const uint8_t offsetMemsMagY = 40;
const uint8_t offsetMemsMagZ = 44;
const uint8_t offsetMemsCheckSum = 48;
const uint8_t im19MemsLength = 48;

class IM19
{
  private:
    unsigned long lastUpdateNavi = 0;
    unsigned long lastUpdateGnss = 0;
    unsigned long lastUpdateMems = 0;

    // void sendSerialHw(uint8_t commandLength);
    // void sendSerialSw(uint8_t commandLength);

    Print *_debugPort = nullptr; // The stream to send debug messages to if enabled. Usually Serial.

    void debugPrintf(const char *format, ...);

  protected:
    HardwareSerial *_hwSerialPort = nullptr;

  public:
    ~IM19();

    bool begin(HardwareSerial &serialPort);
    bool isConnected();

    void enableDebugging(Print &debugPort = Serial);
    void disableDebugging();

    Im19Result getFrame(uint8_t frameType, uint8_t *response, uint8_t *maxResponseLength, uint16_t maxWaitMs = 500);
    Im19Result scanForStart(uint8_t characterToFind, uint16_t maxWaitMs);
    Im19Result sendString(const char *command, uint16_t maxWaitMs = 500);
    bool sendCommand(const char *command, uint16_t maxWaitMs = 500);

    uint16_t serialAvailable();
    uint8_t serialRead();
    uint8_t serialPeek();
    void serialPrintln(const char *command);
    void clearBuffer();

    bool update();
    bool updateOnce();
    void waitForSync1(IM19_PARSE_STATE *parse, uint8_t data);
    void parseSync2(IM19_PARSE_STATE *parse, uint8_t data);
    void parseSync3(IM19_PARSE_STATE *parse, uint8_t data);
    void parseType(IM19_PARSE_STATE *parse, uint8_t data);
    void parseData(IM19_PARSE_STATE *parse, uint8_t data);
    void parseChecksum(IM19_PARSE_STATE *parse, uint8_t data);
    void parseSync4(IM19_PARSE_STATE *parse, uint8_t data);
    void parseSync5(IM19_PARSE_STATE *parse, uint8_t data);
    void eomHandler(IM19_PARSE_STATE *parse);

    bool initNavi(uint8_t rate = 5);
    IM19_NAVI_t *packetNavi = nullptr;

    bool initGnss(uint8_t rate = 5);
    IM19_GNSS_t *packetGnss = nullptr;

    // MEMS frames are stored as they arrive. Unlike NAVI and GNSS, reading them never sends a command:
    // turn the output on with enableMemsUART1().
    IM19_MEMS_t *packetMems = nullptr;

    static const size_t maxResponseLen = 128;
    char *gVersionResponse = nullptr;
    bool queryVersionResponse(char *printableResponse, size_t responseCapacity);
    void releaseVersionResponse();

    bool getHardwareVersion(int &hardwareVersion);
    bool getBootVersion(int &bootVersion);
    bool getAppVersion(int &appVersion);
    bool getVersion(char *versionString, size_t versionStringCapacity);

    uint16_t getNaviFreshLimitMs();
    void setNaviFreshLimitMs(uint16_t staleAmountMs);
    uint32_t getNaviAge();
    uint16_t getGnssFreshLimitMs();
    void setGnssFreshLimitMs(uint16_t staleAmountMs);
    uint32_t getGnssAge();
    uint32_t getMemsAge(); // Milliseconds since the last MEMS frame, or since boot if none has arrived

    bool factoryReset();
    bool saveConfiguration();

    // Main helper functions
    bool setNavi(const char *port, const char *setting);
    bool setGnss(const char *port, const char *setting);
    bool setMems(const char *port, const char *setting);

    bool enableNaviUART1();
    bool disableNaviUART1();
    bool enableGnssUART1();
    bool disableGnssUART1();
    bool enableMemsUART1();
    bool disableMemsUART1();

    bool enableNaviUART3();
    bool disableNaviUART3();

    double getNaviTimestamp();
    double getNaviLatitude();
    double getNaviLongitude();
    double getNaviAltitude();
    float getNaviRollAngle();
    float getNaviPitchAngle();
    float getNaviHeading();
    float getNaviPositionAccuracy();
    float getNaviAccelZeroBiasX();
    float getNaviAccelZeroBiasY();
    float getNaviAccelZeroBiasZ();
    float getNaviGyroZeroBiasX();
    float getNaviGyroZeroBiasY();
    float getNaviGyroZeroBiasZ();
    float getNaviTemperature();
    uint32_t getNaviStatus();

    double getGnssTimestamp();
    double getGnssLatitude();
    double getGnssLongitude();
    double getGnssAltitude();
    float getGnssNorthboundSpeed();
    float getGnssEastboundSpeed();
    float getGnssDownwardSpeed();
    float getGnssNorthernPositionVariance();
    float getGnssEasternPositionVariance();
    float getGnssElevationVariance();
    float getGnssHRMS();
    float getGnssVRMS();
    float getGnssHDOP();
    float getGnssVDOP();
    uint8_t getGnssSatellitesInView();
    uint8_t getGnssSolutionState();
    uint8_t getGnssDifferentialAge();

    // Raw MEMS readings. Return 0 (or false) until the first MEMS frame arrives.
    bool getMems(IM19_MEMS_data_t &memsData); // Copy of the most recent frame
    double getMemsTimestamp();
    float getMemsAccelX();
    float getMemsAccelY();
    float getMemsAccelZ();
    float getMemsGyroX();
    float getMemsGyroY();
    float getMemsGyroZ();
    float getMemsMagX();
    float getMemsMagY();
    float getMemsMagZ();

    bool isRtkFixed(); //Check is GNSS is reporting as fixed. Requires "GNSS_OUTPUT=UART1,ON" during config.
    bool isReady(); //IMU is online and ready for a shake
    bool isInitialized(); //IMU has been shaken, but is not yet outputting modified lat/lon/alt
    bool isCorrecting(); //IMU has been shaken and is outputting modified lat/lon/alt
    bool isCorrectingAnyFix(); //As isCorrecting() but without requiring RTK Fix: the host decides which fix types to accept
    bool isHeadingValid(); //Filter initialized: yaw is valid. Before that, roll and pitch only (yaw reads 10 rad)
    //bool isTiltError(); //Returns true when 
};

#endif //_SPARKFUN_IM19_IMU_ARDUINO_LIBRARY_H
