#include "HLK-LD2415H.hpp"


#define LD2415H_LOGE(format, ...)  ESP_LOGE("HLK_LD2415H", format, ##__VA_ARGS__)
#define LD2415H_LOGW(format, ...)  ESP_LOGW("HLK_LD2415H", format, ##__VA_ARGS__)
#define LD2415H_LOGD(format, ...)  ESP_LOGD("HLK_LD2415H", format, ##__VA_ARGS__)

HLK_LD2415H::HLK_LD2415H() : lastSpeed_(0), lastSpeedTime_(0),
    serial_(nullptr), buffer_{0}, bufferPos_(0)
{
}

void HLK_LD2415H::begin(uint8_t txPin, uint8_t rxPin, HardwareSerial* serial, int8_t pulsePin)
{
    serial_ = serial;
    serial_->begin(9600, SERIAL_8N1, rxPin, txPin);  //Doc is telling baud rate 
                                                    //9600bps, 9 bytes per frame data packet
    if(pulsePin > -1){
        pinMode(pulsePin, INPUT_PULLUP);
        //TODO: Attach interrupt?
    }

    mutex_ = xSemaphoreCreateMutex();
    if(mutex_ == NULL){
        LD2415H_LOGE("Unable to create mutext");
        return;
    }

    //Starts a FreeRTOS to read sensor
    xTaskCreate(HLK_LD2415H::task, "RadarReader", configMINIMAL_STACK_SIZE * 4, (void*)this, 1, NULL);
}


void HLK_LD2415H::readParameters()
{
    if(xSemaphoreTake(mutex_, portMAX_DELAY) == pdTRUE){
        LD2415H_LOGD("Reading parameters");
        settings_.reset();
        xSemaphoreGive(mutex_);
    }
}

void HLK_LD2415H::task(void* obj)
{
    HLK_LD2415H* objPtr = static_cast<HLK_LD2415H*>(obj);
    objPtr->loop();
}

void HLK_LD2415H::loop()
{
    while(true){
        //RX
        while(serial_->available()){
            bool needParse = appendToBuffer(serial_->read());
            if(needParse){
                parseBuffer();
            }
        }
        if(xSemaphoreTake(mutex_, ( TickType_t ) 0) == pdTRUE){
            if(!settings_){
                sendReadParameters();
            }else if (newSettings_.lowerSpeedRangeSet || newSettings_.angleCompensationSet || newSettings_.sensitivitySet){
                sendLowerSpeedAngleCompSensivity();
            }else if(newSettings_.targetDetectionSet || newSettings_.speedUnitSet){
                sendTargetDetectionUnit();
            }else if(newSettings_.vibrationAntiIntSet){
                sendAntiInterference();
            }else if(newSettings_.outputPickupTimeSet || newSettings_.outputMinSpeedSet){
                sendOutputParameters();
            }            
            xSemaphoreGive(mutex_);
        }
    }
}

bool HLK_LD2415H::appendToBuffer(char c)
{
    bool ret = false;
    switch(c){
        case 0x0:
        case 0xFF:
        case '\r':
            break;
        case '\n':
            //End of response
            buffer_[bufferPos_++] = 0x0;
            ret = (bufferPos_ > 1);
            bufferPos_ = 0;
            return ret;
        default:
            buffer_[bufferPos_++] = c;
            if(bufferPos_ >= BUFFER_SIZE){
                buffer_[BUFFER_SIZE - 1] = 0x0;
                LD2415H_LOGE("Buffer full!");
                //End of buffer reached
                bufferPos_ = 0;
                return true;
            }
    }
    return false;
}

void HLK_LD2415H::parseBuffer()
{
    char c = buffer_[0];
    switch(c){
        case 'N':
            //Firmware version (response of 0x43+0x46+0x07 command)
            parseFirmware();
            break;
        case 'X':
            //Set parameters  (response of 0x43+0x46+0x07 command)
            parseConfig();
            break;
        case 'V':
            //Speed
            parseSpeed();
            break;
        default:
            LD2415H_LOGW("Bad response (%s)", buffer_);
    }
}

void HLK_LD2415H::parseFirmware()
{
    const char* sep = strchr(buffer_, ':');
    if(sep){
        if(xSemaphoreTake(mutex_, portMAX_DELAY) == pdTRUE){
            firmwareVersion_ = ++sep;
            xSemaphoreGive(mutex_);
        }
        LD2415H_LOGD("Firmware version : %s", firmwareVersion_.c_str());
    } else{
        LD2415H_LOGE("Invalid firmware (%s)", buffer_);
    }
}

void HLK_LD2415H::parseConfig()
{
    const char* v = buffer_ + 1;
    if(xSemaphoreTake(mutex_, portMAX_DELAY) == pdTRUE){
        while(*v != 0x0){
            if(*v == ' '){
                int8_t index = *(v-4) - '0';
                uint8_t value = (parseHex(*(v-2)) << 4) | parseHex(*(v-1));
                //TODO: Lock mutex
                switch(index){
                    case 1:
                        settings_.lowerSpeedRange = value;
                        break;
                    case 2:
                        settings_.angleCompensation = value;
                        break;
                    case 3:
                        settings_.sensitivity = value;
                        break;
                    case 4:
                        settings_.targetDetection = static_cast<RadarSettings::TargetDetection>(value);
                        break;                    
                    case 5:
                        settings_.speedPerSecond = value;
                        break;
                    case 6:
                        settings_.speedUnit = static_cast<RadarSettings::SpeedUnit>(value);
                        break;
                    case 7:
                        settings_.vibrationAntiInt = value;
                        break;
                    case 8:
                        settings_.outputPickupTime = value;
                        break;
                    case 9:
                        settings_.outputMinSpeed = value;
                        break;
                    case 0:
                        settings_.protocolMode = value;
                        break;
                }
            }
            ++v;
        }
        xSemaphoreGive(mutex_);
    }
    settings_.print();
}

void HLK_LD2415H::parseSpeed()
{
    if(xSemaphoreTake(mutex_, portMAX_DELAY) == pdTRUE){
        lastSpeed_ = atof(buffer_+1);
        lastSpeedTime_ = millis();
        xSemaphoreGive(mutex_);
    }
    LD2415H_LOGD("Got speed %f", lastSpeed_);
}

uint8_t HLK_LD2415H::parseHex(char c)
{
    uint8_t ret = 0x0;
    if(c >= '0' && c <='9'){
        ret = c - '0';
    }else if(c >= 'A' && c <='F'){
        ret = c - 'A' + 10;
    }else if(c >= 'a' && c <='f'){
        ret = c - 'f' + 10;
    }
    return ret;
}

void HLK_LD2415H::sendLowerSpeedAngleCompSensivity()
{
    if(settings_.lowerSpeedRangeSet && settings_.angleCompensationSet && settings_.sensitivitySet){
        uint8_t lowerSpeed = newSettings_.lowerSpeedRangeSet ? newSettings_.lowerSpeedRange : settings_.lowerSpeedRange;
        uint8_t angleComp = newSettings_.angleCompensationSet ? newSettings_.angleCompensation : settings_.angleCompensation;
        uint8_t sensitivity = newSettings_.sensitivitySet ? newSettings_.sensitivity : settings_.sensitivity;
        uint8_t cmd[] = {0x43, 0x46, 0x01, lowerSpeed, angleComp, sensitivity, 0x0d, 0x0a};
        LD2415H_LOGD("Sending request");
        serial_->write(cmd, sizeof(cmd)/sizeof(int8_t));
    }else{
        LD2415H_LOGW("Setting not read, skipping");
    }
}

void HLK_LD2415H::sendTargetDetectionUnit()
{
    if(settings_.targetDetectionSet && settings_.speedUnitSet){
        uint8_t targDetec = newSettings_.targetDetectionSet ? newSettings_.targetDetection : settings_.targetDetection;
        uint8_t speedUnit = newSettings_.speedUnitSet ? newSettings_.speedUnit : settings_.speedUnit;
        uint8_t cmd[] = {0x43, 0x46, 0x01, targDetec, speedUnit, 0x0d, 0x0a};
        LD2415H_LOGD("Sending request");
        serial_->write(cmd, sizeof(cmd)/sizeof(int8_t));
    }else{
        LD2415H_LOGW("Setting not read, skipping");
    }
}

void HLK_LD2415H::sendAntiInterference()
{

}

void HLK_LD2415H::sendOutputParameters()
{

}

void HLK_LD2415H::sendProtocol()
{

}

void HLK_LD2415H::sendReadParameters()
{
    const uint8_t cmd[] = {0x43, 0x46, 0x07, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    LD2415H_LOGD("Sending read request");
    serial_->write(cmd, sizeof(cmd)/sizeof(int8_t));
}


void HLK_LD2415H::RadarSettings::print()
{
    LD2415H_LOGD("Lower speed range : %u", lowerSpeedRange);
    LD2415H_LOGD("Angle compensation : %u", angleCompensation);
    LD2415H_LOGD("Sensitivity : %u", sensitivity);
    switch(targetDetection){
        case BOTH:
            LD2415H_LOGD("Detection : BOTH");
            break;
        case COMING:
            LD2415H_LOGD("Detection : COMING");
            break;
        case GOING:
            LD2415H_LOGD("Detection : GOING");
            break;
    }
    LD2415H_LOGD("Meas/s : %u", 22/(speedPerSecond+1));
    switch(speedUnit){
        case KPH:
            LD2415H_LOGD("Speed unit : km/h");
            break;
        case MPH:
            LD2415H_LOGD("Speed unit : miles/h");
            break;
        case MPS:
            LD2415H_LOGD("Speed unit : m/s");
            break;
    }
    LD2415H_LOGD("Vibration anti-interference : %u", vibrationAntiInt);
    LD2415H_LOGD("Output time : %u", outputPickupTime);
    LD2415H_LOGD("Output min. speed : %u", outputMinSpeed);
    LD2415H_LOGD("Protocol mode : %u", protocolMode);
}