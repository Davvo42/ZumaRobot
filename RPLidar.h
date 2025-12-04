#pragma once

#include <Arduino.h>
#include "inc/rptypes.h"
#include "inc/rplidar_cmd.h"
#include <Zumo32U4.h>

struct RPLidarMeasurement
{
    float distance;
    float angle;
    uint8_t quality;
    bool  startBit;
};

class RPLidar
{
public:
    enum {
          RPLIDAR_SERIAL_BAUDRATE = 115200,  
          RPLIDAR_DEFAULT_TIMEOUT = 500,
         };
    
    RPLidar();  
    ~RPLidar();

    // open the given serial interface and try to connect to the RPLIDAR
    //bool begin(HardwareSerial &serialobj);
    bool begin(Stream &serialobj);


    // FUNCTIONS THAT I WROTE  
    
    float GetMedia(const float* muestras, int N_MUESTRAS);

    void FilterErrors(float* muestras, int N_MUESTRAS, float distance);

    void GoBack(int VELOCIDAD, Zumo32U4Motors &motors);

    void GoForward(int VELOCIDAD, Zumo32U4Motors &motors);
    
    void RPLidar::GoForwardHighSpeed(int VELOCIDAD, Zumo32U4Motors &motors);

    void TurnLeft(int VELOCIDAD, Zumo32U4Motors &motors);

    void TurnRight(int VELOCIDAD, Zumo32U4Motors &motors);

    // END OF MINE FUNCTIONS
    
    // close the currently opened serial interface
    void end();
  
    // check whether the serial interface is opened
    bool isOpen(); 

    // ask the RPLIDAR for its health info
    u_result getHealth(rplidar_response_device_health_t & healthinfo, _u32 timeout = RPLIDAR_DEFAULT_TIMEOUT);
    
    // ask the RPLIDAR for its device info like the serial number
    u_result getDeviceInfo(rplidar_response_device_info_t & info, _u32 timeout = RPLIDAR_DEFAULT_TIMEOUT);

    // stop the measurement operation
    u_result stop();

    // start the measurement operation
    u_result startScan(bool force = false, _u32 timeout = RPLIDAR_DEFAULT_TIMEOUT*2);

    // wait for one sample point to arrive
    u_result waitPoint(_u32 timeout = RPLIDAR_DEFAULT_TIMEOUT);
    
    // retrieve currently received sample point
    
    const RPLidarMeasurement & getCurrentPoint()
    {
        return _currentMeasurement;
    }

protected:
    u_result _sendCommand(_u8 cmd, const void * payload, size_t payloadsize);
    u_result _waitResponseHeader(rplidar_ans_header_t * header, _u32 timeout);

protected:
    HardwareSerial * _bined_serialdev;  
    RPLidarMeasurement _currentMeasurement;
};
