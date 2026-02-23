#ifndef _CAMERA_HPP__
#define _CAMERA_HPP__
#include <FreeRTOS.h>
#include <esp_camera.h>
#include <ESPAsyncWebServer.h>

class ESPCamera {
public:
    ESPCamera(AsyncWebServer* server);
    virtual ~ESPCamera() = default;
    void begin();
private:
    AsyncWebServer* _server;
    camera_fb_t* _fb;
    esp_err_t camera_init();
    SemaphoreHandle_t _mutex;
    void installHandlers();
    void captureLoop();
    static void cameraTask(void* params);
};

#endif