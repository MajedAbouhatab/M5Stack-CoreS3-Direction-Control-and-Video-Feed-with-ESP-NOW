#include <Arduino.h>
struct struct_message
{
    bool R;
    bool B;
    bool L;
    bool F;
};
struct_message DirData;
volatile unsigned long TimeStamp;
uint8_t MotorAddress[] = {0x02, 0x11, 0x11, 0x11, 0x11, 0x01}, DisplayAddress[] = {0x02, 0x11, 0x11, 0x11, 0x11, 0x02};

#if defined(esp32doit_espduino)

#include <WiFi.h>
#include <esp_now.h>
#include <esp_mac.h>

// From https://github.com/adafruit/Adafruit_Motor-Shield-v1/blob/master/mshieldv12schem.png
// #define MOTOR2_PWM  D3
#define MOTORCLK D4
#define MOTOR3_PWM D5
#define MOTOR4_PWM D6
#define MOTORENABLE D7
#define MOTORDATA D8
// #define SERVO2_PIN  D9
// #define SERVO1_PIN  D10
// #define MOTOR1_PWM  D11
#define MOTORLATCH D12

uint8_t latch_state = 0, MotorMinMax;

void OnDataRecv(const uint8_t *mac, const uint8_t *data, int len)
{
    TimeStamp = millis();
    memcpy(&DirData, data, sizeof(DirData));
}

void MotorDir(uint8_t Motor, int Dir)
{
    bitWrite(latch_state, 5 * (3 - Motor), (Dir > 0) ? HIGH : LOW);
    bitWrite(latch_state, 7 - (Motor - 2), (Dir < 0) ? HIGH : LOW);
    digitalWrite(MOTORLATCH, LOW);
    shiftOut(MOTORDATA, MOTORCLK, MSBFIRST, latch_state);
    digitalWrite(MOTORLATCH, HIGH);
}

void motorTask(void *pvParameters)
{
    TickType_t xLastWakeTime = xTaskGetTickCount();
    while (true)
    {
        if (millis() - TimeStamp > 200)
        {
            DirData = struct_message{0, 0, 0, 0};
            digitalWrite(MOTORENABLE, HIGH);
        }
        else if (DirData.R || DirData.B || DirData.L || DirData.F)
        {
            digitalWrite(MOTORENABLE, LOW);
            MotorMinMax = 0xFF * ((DirData.L || DirData.R) ? .7 : .5);
            analogWrite(MOTOR3_PWM, MotorMinMax);
            analogWrite(MOTOR4_PWM, MotorMinMax);
            MotorDir(2, constrain(255 * (DirData.F - DirData.B + DirData.R - DirData.L), -1 * MotorMinMax, MotorMinMax));
            MotorDir(3, constrain(255 * (DirData.F - DirData.B - DirData.R + DirData.L), -1 * MotorMinMax, MotorMinMax));
        }
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(2));
    }
}

void setup(void)
{
    esp_base_mac_addr_set(MotorAddress);
    WiFi.mode(WIFI_STA);
    esp_now_init();
    esp_now_register_recv_cb(esp_now_recv_cb_t(OnDataRecv));
    pinMode(MOTORLATCH, OUTPUT);
    pinMode(MOTORCLK, OUTPUT);
    pinMode(MOTORDATA, OUTPUT);
    pinMode(MOTOR3_PWM, OUTPUT);
    pinMode(MOTOR4_PWM, OUTPUT);
    pinMode(MOTORENABLE, OUTPUT);
    digitalWrite(MOTORENABLE, HIGH);
    xTaskCreatePinnedToCore(motorTask, "MotorTask", 2048, NULL, 1, NULL, 1);
}

void loop(void)
{
    vTaskDelay(pdMS_TO_TICKS(1000));
}

#elif defined(m5stack_cores3)

#include <M5Unified.h>
#include <ESPNowCam.h>
#include <esp_mac.h>

ESPNowCam radio;
uint8_t *cam_fb = nullptr;
static constexpr size_t CAM_FB_SIZE = 32768;

void setup()
{
    M5.begin(M5.config());
    esp_base_mac_addr_set(DisplayAddress);
    WiFi.mode(WIFI_STA);
    analogReadResolution(5);
    cam_fb = static_cast<uint8_t *>(ps_malloc(CAM_FB_SIZE));
    if (cam_fb == nullptr)
        cam_fb = static_cast<uint8_t *>(malloc(CAM_FB_SIZE));
    radio.setRecvBuffer(cam_fb);
    radio.setRecvCallback([](uint32_t length)
                          {if (cam_fb && length > 0 && length <= CAM_FB_SIZE) M5.Display.drawJpg(cam_fb, length, 0, 0, M5.Display.width(), M5.Display.height()); });
    radio.init();
    esp_now_peer_info_t peerInfo = {};
    memcpy(peerInfo.peer_addr, MotorAddress, 6);
    peerInfo.encrypt = false;
    esp_now_add_peer(&peerInfo);
}

void loop()
{
    M5.update();
    auto touch = M5.Touch.getDetail();
    if (touch.isPressed())
    {
        bool BF = touch.x > 107 && touch.x < 214, RL = touch.y > 80 && touch.y < 160;
        DirData = struct_message{touch.x > 214 && RL, touch.y > 160 && BF, touch.x < 107 && RL, touch.y < 80 && BF};
    }
    else
        DirData = struct_message{analogRead(8) > 20, analogRead(9) > 20, analogRead(8) < 10, analogRead(9) < 10};
    if (DirData.R || DirData.B || DirData.L || DirData.F)
        esp_now_send(MotorAddress, (uint8_t *)&DirData, sizeof(DirData));
    yield();
}

#elif defined(esp32cam)

#include "ESPNowCam.h"
#include <drivers/CamAIThinker.h>

ESPNowCam radio;
CamAIThinker Camera;

void setup()
{
    radio.setTarget(DisplayAddress);
    radio.init();
    Camera.begin();
}

void loop()
{
    if (Camera.get())
    {
        uint8_t *out_jpg = NULL;
        size_t out_jpg_len = 0;
        frame2jpg(Camera.fb, 12, &out_jpg, &out_jpg_len);
        radio.sendData(out_jpg, out_jpg_len);
        free(out_jpg);
        Camera.free();
    }
    yield();
}

#elif defined(d1_mini)

#include <ESP8266WiFi.h>
#include <espnow.h>

#define IRPin D5

volatile unsigned long BitPattern = 0;

void IRAM_ATTR handleSignalEdge()
{
    if (micros() - TimeStamp > 40)
        if (micros() - TimeStamp > 35000UL)
            BitPattern = 0;
        else
            BitPattern = (BitPattern << 1) | (micros() - TimeStamp < 1250);
    TimeStamp = micros();
}

void setup()
{
    pinMode(IRPin, INPUT_PULLUP);
    WiFi.mode(WIFI_STA);
    esp_now_init();
    esp_now_set_self_role(ESP_NOW_ROLE_CONTROLLER);
    esp_now_add_peer(MotorAddress, ESP_NOW_ROLE_SLAVE, 1, NULL, 0);
    attachInterrupt(digitalPinToInterrupt(IRPin), handleSignalEdge, FALLING);
}

void loop()
{
    if (BitPattern & (1UL << 11))
    {
        DirData = struct_message{BitPattern == 0xD04, BitPattern == 0xD08, BitPattern == 0xD10, BitPattern == 0xD20};
        esp_now_send(MotorAddress, (uint8_t *)&DirData, sizeof(DirData));
        BitPattern = 0;
    }
    yield();
}

#else
#error Unsupported board selection.
#endif
