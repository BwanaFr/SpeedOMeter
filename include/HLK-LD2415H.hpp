#ifndef _HLK_LD2415HN_HPP__
#define _HLK_LD2415HN_HPP__

#include <Arduino.h>
#include <string>

class HLK_LD2415H
{
public:
    struct RadarSettings{
        uint8_t lowerSpeedRange;
        uint8_t angleCompensation;
        uint8_t sensitivity;
        enum TargetDetection {
            BOTH = 0,
            COMING,
            GOING            
        }targetDetection;
        uint8_t speedPerSecond;
        enum SpeedUnit {
            KPH = 0,
            MPH,
            MPS
        }speedUnit;
        uint8_t vibrationAntiInt;
        uint8_t outputPickupTime;
        uint8_t outputMinSpeed;
        uint8_t protocolMode;

        bool lowerSpeedRangeSet;
        bool angleCompensationSet;
        bool sensitivitySet;
        bool targetDetectionSet;
        bool speedPerSecondSet;
        bool speedUnitSet;
        bool vibrationAntiIntSet;
        bool outputPickupTimeSet;
        bool outputMinSpeedSet;
        bool protocolModeSet;

        /**
         * Constructor, set to default settings
         */
        RadarSettings() : lowerSpeedRange(0x1), angleCompensation(0x0),
        sensitivity(0x5), targetDetection(BOTH), speedPerSecond(0x0),
        speedUnit(KPH), vibrationAntiInt(0x0), outputPickupTime(0x0), 
        outputMinSpeed(0x0), protocolMode(0x2),
        lowerSpeedRangeSet(false), angleCompensationSet(false),
        sensitivitySet(false), targetDetectionSet(false),
        speedPerSecondSet(false), speedUnitSet(false),
        vibrationAntiIntSet(false), outputPickupTimeSet(false),
        outputMinSpeedSet(false), protocolModeSet(false)
        {}

        //Check if all are set
        inline operator bool() {
            return lowerSpeedRangeSet && angleCompensationSet &&
            sensitivitySet && targetDetectionSet &&
            speedPerSecondSet && speedUnitSet &&
            vibrationAntiIntSet && outputPickupTimeSet &&
            outputMinSpeedSet && protocolModeSet;
        };

        inline void reset(){
            lowerSpeedRangeSet = false;
            angleCompensationSet = false;
            sensitivitySet = false;
            targetDetectionSet = false;
            speedPerSecondSet = false;
            speedUnitSet = false;
            vibrationAntiIntSet = false;
            outputPickupTimeSet = false;
            outputMinSpeedSet = false;
            protocolModeSet = false;
        }

        inline void setLowerSpeedRange(uint8_t value) {
            lowerSpeedRange = value;
            lowerSpeedRangeSet = true;
        }

        inline void setAngleCompensation(uint8_t value) {
            angleCompensation = value;
            angleCompensationSet = true;
        }
        
        inline void setSensitivity(uint8_t value) { 
            sensitivity = value;
            sensitivitySet = true;
        }

        inline void setTargetDetection(TargetDetection value) {
            targetDetection = value;
            targetDetectionSet = true;
        }

        inline void setSpeedPerSecond(uint8_t value) {
            speedPerSecond = value;
            speedPerSecondSet = true;
        }

        inline void setSpeedUnit(SpeedUnit value) {
            speedUnit = value;
            speedUnitSet = true;
        }

        inline void setVibrationAntiInt(uint8_t value) { 
            vibrationAntiInt = value;
            vibrationAntiIntSet = true;
        }

        inline void setOutputPickupTime(uint8_t value) {
            outputPickupTime = value;
            outputPickupTimeSet = true;
        }

        inline void setOutputMinSpeed(uint8_t value) {
            outputMinSpeed = value;
            outputMinSpeedSet = true;
        }

        inline void setProtocolMode(uint8_t value) {
            protocolMode = value;
            protocolModeSet = true;
        }

        /**
         * Print debug
         */
        void print();
    };

    /**
     * Default constructor
     */
    HLK_LD2415H();
    virtual ~HLK_LD2415H() = default;

    /**
     * Begin, initialize com port
     * @param txPin Pin for UART TX
     * @param rxPin Pin for UART RX
     * @param serial HardwareSerial object
     * @param pulsePin Pin for warning (optionnal)
     */
    void begin(uint8_t txPin, uint8_t rxPin, HardwareSerial* serial=&Serial2, int8_t pulsePin = -1);

    /**
     * Sends a read parameter request
     */
    void readParameters();
    
private:
    double lastSpeed_;                              //Last measured speed
    unsigned long lastSpeedTime_;                   //Millis() since last speed
    RadarSettings settings_;                        //Actual radar settings
    RadarSettings newSettings_;                     //New settings to set
        
    HardwareSerial* serial_;                        //UART reference
    static constexpr size_t BUFFER_SIZE = 64;       //Receive buffer max size
    char buffer_[BUFFER_SIZE];                      //Receive buffer
    size_t bufferPos_;                              //Actual buffer position
    std::string firmwareVersion_;                   //Firmware version
    SemaphoreHandle_t mutex_;                       //Mutex to protect access

    /**
     * FreeRTOS task
     */
    static void task(void* obj);

    /**
     * Loop task
     */
    void loop();

    /**
     * Append data to the buffer
     * @return true if end of line found or if buffer is full
     */
    bool appendToBuffer(char c);

    /**
     * Parse what we received
     */
    void parseBuffer();

    /**
     * Parse firmware version in the buffer
     */
    void parseFirmware();

    /**
     * Parses configuration in the buffer
     */
    void parseConfig();

    /**
     * Parse speed in the buffer
     */
    void parseSpeed();

    /**
     * Parse hex char
     */
    static uint8_t parseHex(char c);

    /**
     * Sets lower limit value, angle compensation
     * and sensisity settings
     */
    void sendLowerSpeedAngleCompSensivity();

    /**
     * Sets coming/going target detection output
     * measurable speed output times per second
     * speed unit
     */
    void sendTargetDetectionUnit();

    /**
     * Sets the anti-interference
     * coefficient of vibration 
     * interference
     */
    void sendAntiInterference();

    /**
     * Sets the output parameters
     */
    void sendOutputParameters();

    /**
     * Sets protocol version
     */
    void sendProtocol();

    /**
     * Sets read parameters command
     */
    void sendReadParameters();

};
#endif