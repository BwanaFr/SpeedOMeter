#include <Arduino.h>
#include <ESPEasyCfg.h>
#include <Update.h>
#include <Camera.hpp>
#ifndef ARDUINO_XIAO_ESP32S3
#include <UserLed.hpp>
#endif
#include <PinsConfiguration.hpp>
#include <HLK-LD2415H.hpp>


//ESPEasyCfg objects
AsyncWebServer server(80);
// ESPEasyCfg captivePortal(&server, "SpeedOMeter");
// ESPCamera cam(&server);

#ifndef ARDUINO_XIAO_ESP32S3
static UserLed userLed;
#endif

static HLK_LD2415H radar;

void setup()
{
    
    Serial.begin(115200);
    Serial.setDebugOutput(true);  // Optional, doesn't help
    esp_log_level_set("TEST", ESP_LOG_VERBOSE);  // Optional, doesn't help
#ifndef ARDUINO_XIAO_ESP32S3    
    userLed.begin();
#endif    
    // cam.begin();
    //Starts the captive portal
    // captivePortal.begin();
    WiFi.begin("CERN");
    // WiFi.setSleep(false);
    server.begin();

    radar.begin(RADAR_TX_PIN, RADAR_RX_PIN);
}

unsigned long start = 0;
unsigned long lastCall = 0;
float hue = 0.0f;

void loop()
{
#ifndef ARDUINO_XIAO_ESP32S3
    unsigned long now = millis();
    userLed.loop();
    if((now - start) > 10000){
        radar.readParameters();
        start = now;
    }
    if((now - lastCall) >= 100){
        userLed.customHSV(hue, 1.0, 0.2);
        hue += 10;
        if(hue > 360){
          hue = 0;
        }
        lastCall = now;
    }
    delay(10);
#else
    vTaskDelete(NULL);
#endif
}