#ifndef _PIN_CONFIGURATION_HPP__
#define _PIN_CONFIGURATION_HPP__

#ifndef ARDUINO_XIAO_ESP32S3

//RGB LED pin
#ifndef RGB_LED_PIN
#define RGB_LED_PIN 48
#endif

//Camera sensor pins
#define CAM_SIOD_PIN 4
#define CAM_SIOC_PIN 5
#define CAM_VSYNC_PIN 6
#define CAM_HREF_PIN 7
#define CAM_XCLCK_PIN 15
#define CAM_Y9_PIN 16
#define CAM_Y8_PIN 17
#define CAM_Y7_PIN 18
#define CAM_Y4_PIN 8
#define CAM_Y3_PIN 9
#define CAM_Y5_PIN 10
#define CAM_Y2_PIN 11
#define CAM_Y6_PIN 12
#define CAM_PCLK_PIN 13
#define CAM_PWDN_PIN -1
#define CAM_RESET_PIN -1

//Radar TX/RX pin
#define RADAR_TX_PIN 47
#define RADAR_RX_PIN 21

#else

//Camera sensor pins
#define CAM_SIOD_PIN 40
#define CAM_SIOC_PIN 39
#define CAM_VSYNC_PIN 38
#define CAM_HREF_PIN 47
#define CAM_XCLCK_PIN 10
#define CAM_Y9_PIN 48
#define CAM_Y8_PIN 11
#define CAM_Y7_PIN 12
#define CAM_Y5_PIN 16
#define CAM_Y6_PIN 14
#define CAM_Y4_PIN 18
#define CAM_Y3_PIN 17
#define CAM_Y2_PIN 15
#define CAM_PCLK_PIN 13
#define CAM_PWDN_PIN -1
#define CAM_RESET_PIN -1


#endif

#endif
