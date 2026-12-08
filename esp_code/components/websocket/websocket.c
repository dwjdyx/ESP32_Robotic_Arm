#include "websocket.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_log.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_http_server.h"

#define WIFI_AP_SSID       "Robot_Arm_AP"   // ESP32 创建的热点名称
#define WIFI_AP_PASSWORD   "12345678"       // ESP32 创建的热点密码
#define WIFI_AP_MAX_CONN   4                // ESP32 创建的热点最大连接数

#define WS_PUSH_PERIOD_MS  100              // WebSocket 推送周期，单位毫秒
#define WS_RX_MAX_LEN      256              // WebSocket 接收缓冲区最大长度，单位字节
#define SERVO_COUNT        6                // 舵机数量

#define WS_LOG_MAX_COUNT  32                // WebSocket 日志缓存最大条数
#define WS_LOG_MAX_LEN    128               // WebSocket 日志缓存每条最大长度

/* ESP32 系统日志缓存 */
static char s_log_buffer[WS_LOG_MAX_COUNT][WS_LOG_MAX_LEN];     // WebSocket 日志缓存
static char s_local_logs[WS_LOG_MAX_COUNT][WS_LOG_MAX_LEN];     // 本地日志缓存，用于发送给网页
static uint32_t s_log_seq = 0;              // 日志序列号，用于区分不同的日志条目

static const char *TAG = "websocket_server";

static httpd_handle_t s_server = NULL;
static int s_client_fd = -1;

/* 软件中的目标角度，不是舵机实际反馈角度 */
static float servo_angles[SERVO_COUNT] = {0};
static uint16_t run_time = 0; // 运行时间，单位毫秒
static uint32_t runtime_seq = 0; // 运行时间序列号，用于区分不同的运行周期

/* 保护客户端 FD 和目标角度数组 */
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;

/* 保存 ESP32 日志 */
void ws_log(const char *format, ...)
{
    char message[WS_LOG_MAX_LEN];

    va_list args;
    va_start(args, format);
    vsnprintf(message, sizeof(message), format, args);
    va_end(args);

    portENTER_CRITICAL(&s_lock);

    uint32_t index = s_log_seq % WS_LOG_MAX_COUNT;

    memcpy(s_log_buffer[index], message, sizeof(message));

    s_log_seq++;

    portEXIT_CRITICAL(&s_lock);
}

/* 更新网页要显示的目标角度 */
void ws_set_servo_angles(const float *angles, const uint16_t runtime)
{
    if (angles == NULL) {
        return;
    }

    portENTER_CRITICAL(&s_lock);
    memcpy(servo_angles, angles, sizeof(float) * SERVO_COUNT);
    run_time = runtime; 
    runtime_seq ++;
    portEXIT_CRITICAL(&s_lock);
}

/* WebSocket 请求处理 */
static esp_err_t ws_handler(httpd_req_t *req)
{
    /* WebSocket 握手请求 */
    if (req->method == HTTP_GET) {
        int fd = httpd_req_to_sockfd(req);

        portENTER_CRITICAL(&s_lock);
        s_client_fd = fd;
        portEXIT_CRITICAL(&s_lock);

        ESP_LOGI(TAG, "WebSocket connected, fd=%d", fd);
        return ESP_OK;
    }

    /* 接收并忽略网页发送的数据 */
    httpd_ws_frame_t pkt = {0};

    esp_err_t err = httpd_ws_recv_frame(req, &pkt, 0);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Get frame length failed: %s",
                 esp_err_to_name(err));
        return err;
    }

    if (pkt.len > WS_RX_MAX_LEN) {
        ESP_LOGW(TAG, "WebSocket frame too large");
        return ESP_FAIL;
    }

    if (pkt.len > 0) {
        uint8_t *payload = calloc(1, pkt.len + 1);

        if (payload == NULL) {
            return ESP_ERR_NO_MEM;
        }

        pkt.payload = payload;
        err = httpd_ws_recv_frame(req, &pkt, pkt.len);

        free(payload);

        if (err != ESP_OK) {
            ESP_LOGW(TAG, "Receive frame failed: %s",
                     esp_err_to_name(err));
            return err;
        }
    }

    return ESP_OK;
}


/* 注册 WebSocket 接口 */
static const httpd_uri_t s_ws_uri = {
    .uri          = "/ws",
    .method       = HTTP_GET,
    .handler      = ws_handler,
    .user_ctx     = NULL,
    .is_websocket = true
};


/* 启动 HTTP/WebSocket 服务 */
static esp_err_t start_webserver(void)
{
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.server_port = 80;

    esp_err_t err = httpd_start(&s_server, &config);

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "HTTP server start failed: %s",
                 esp_err_to_name(err));
        s_server = NULL;
        return err;
    }

    err = httpd_register_uri_handler(s_server, &s_ws_uri);

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Register WebSocket URI failed: %s",
                 esp_err_to_name(err));

        httpd_stop(s_server);
        s_server = NULL;
        return err;
    }

    ESP_LOGI(TAG, "WebSocket: ws://192.168.4.1/ws");

    return ESP_OK;
}

/* 发送一条系统日志 */
static esp_err_t ws_send_log(
    httpd_handle_t server,
    int fd,
    const char *message)
{
    char json[WS_LOG_MAX_LEN * 2 + 64];

    /* JSON 字符串转义 */
    char escaped[WS_LOG_MAX_LEN * 2];
    size_t j = 0;

    for (size_t i = 0; message[i] != '\0'; i++) {
        unsigned char c = (unsigned char)message[i];

        if (c == '"' || c == '\\') {
            escaped[j++] = '\\';
            escaped[j++] = c;
        } else if (c >= 0x20) {
            escaped[j++] = c;
        }

        if (j >= sizeof(escaped) - 2) {
            break;
        }
    }

    escaped[j] = '\0';

    int len = snprintf(
        json,
        sizeof(json),
        "{\"type\":\"log\",\"message\":\"%s\"}",
        escaped
    );

    if (len < 0 || (size_t)len >= sizeof(json)) {
        return ESP_FAIL;
    }

    httpd_ws_frame_t pkt = {0};

    pkt.type = HTTPD_WS_TYPE_TEXT;
    pkt.payload = (uint8_t *)json;
    pkt.len = len;

    return httpd_ws_send_frame_async(server, fd, &pkt);
}

// WebSocket 广播任务
static void ws_broadcast_task(void *arg)
{
    httpd_handle_t server = (httpd_handle_t)arg;
    TickType_t last_wake = xTaskGetTickCount();

    int last_fd = -1;
    uint32_t last_log_seq = 0;

    while (1) {

        vTaskDelayUntil(
            &last_wake,
            pdMS_TO_TICKS(WS_PUSH_PERIOD_MS)
        );

        int fd;
        float angles[SERVO_COUNT];
        uint16_t local_runtime;
        uint32_t local_runtime_seq;
        uint32_t current_log_seq;

        /* 获取数据快照 */
        portENTER_CRITICAL(&s_lock);

        fd = s_client_fd;

        memcpy(
            angles,
            servo_angles,
            sizeof(float) * SERVO_COUNT
        );

        local_runtime = run_time;
        local_runtime_seq = runtime_seq;

        current_log_seq = s_log_seq;

        memcpy(
            s_local_logs,
            s_log_buffer,
            sizeof(s_local_logs)
        );

        portEXIT_CRITICAL(&s_lock);

        if (fd < 0) {
            last_fd = -1;
            continue;
        }

        /* ==================== ESP32 系统日志 ==================== */

        uint32_t start_seq;

        if (fd != last_fd) {
            /*
             * 新客户端连接：
             * 发送缓存中的历史日志
             */
            last_fd = fd;

            if (current_log_seq > WS_LOG_MAX_COUNT) {
                start_seq = current_log_seq - WS_LOG_MAX_COUNT;
            } else {
                start_seq = 0;
            }

            last_log_seq = start_seq;
        } else {
            start_seq = last_log_seq;
        }

        while (last_log_seq < current_log_seq) {

            uint32_t seq = last_log_seq;

            uint32_t index = seq % WS_LOG_MAX_COUNT;

            esp_err_t err = ws_send_log(
                server,
                fd,
                s_local_logs[index]
            );

            if (err != ESP_OK) {
                ESP_LOGW(TAG, "Log send failed: %s",
                         esp_err_to_name(err));
                goto send_failed;
            }

            last_log_seq++;
        }

        /* ==================== 舵机角度和运行时间 ==================== */

        char json[256];

        int len = snprintf(
            json,
            sizeof(json),
            "{\"j1\":%.1f,\"j2\":%.1f,\"j3\":%.1f,"
            "\"j4\":%.1f,\"j5\":%.1f,\"j6\":%.1f,"
            "\"runtime\":%u,\"runtime_seq\":%lu}",
            (double)angles[0],
            (double)angles[1],
            (double)angles[2],
            (double)angles[3],
            (double)angles[4],
            (double)angles[5],
            (unsigned int)local_runtime,
            (unsigned long)local_runtime_seq
        );

        if (len < 0 || (size_t)len >= sizeof(json)) {
            ESP_LOGW(TAG, "JSON buffer too small");
            continue;
        }

        httpd_ws_frame_t pkt = {0};

        pkt.type = HTTPD_WS_TYPE_TEXT;
        pkt.payload = (uint8_t *)json;
        pkt.len = (size_t)len;

        esp_err_t err =
            httpd_ws_send_frame_async(server, fd, &pkt);

        if (err != ESP_OK) {
            ESP_LOGW(TAG, "Send failed: %s",
                     esp_err_to_name(err));

            goto send_failed;
        }

        continue;

send_failed:

        portENTER_CRITICAL(&s_lock);

        if (s_client_fd == fd) {
            s_client_fd = -1;
        }

        portEXIT_CRITICAL(&s_lock);

        last_fd = -1;
    }
}

/* 初始化 Wi-Fi AP */
static esp_err_t wifi_init_softap(void)
{
    esp_err_t err = esp_netif_init();

    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        return err;
    }

    err = esp_event_loop_create_default();

    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        return err;
    }

    if (esp_netif_create_default_wifi_ap() == NULL) {
        ESP_LOGE(TAG, "Create AP netif failed");
        return ESP_FAIL;
    }

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();

    err = esp_wifi_init(&cfg);
    if (err != ESP_OK) {
        return err;
    }

    wifi_config_t wifi_config = {0};

    memcpy(
        wifi_config.ap.ssid,
        WIFI_AP_SSID,
        strlen(WIFI_AP_SSID)
    );

    wifi_config.ap.ssid_len = strlen(WIFI_AP_SSID);

    memcpy(
        wifi_config.ap.password,
        WIFI_AP_PASSWORD,
        strlen(WIFI_AP_PASSWORD)
    );

    wifi_config.ap.channel = 1;
    wifi_config.ap.max_connection = WIFI_AP_MAX_CONN;
    wifi_config.ap.authmode = WIFI_AUTH_WPA2_PSK;

    err = esp_wifi_set_mode(WIFI_MODE_AP);
    if (err != ESP_OK) {
        return err;
    }

    err = esp_wifi_set_config(WIFI_IF_AP, &wifi_config);
    if (err != ESP_OK) {
        return err;
    }

    err = esp_wifi_start();
    if (err != ESP_OK) {
        return err;
    }

    ESP_LOGI(TAG, "Wi-Fi AP started: %s", WIFI_AP_SSID);

    return ESP_OK;
}

esp_err_t websocket_server_init(void)
{
    if (s_server != NULL) {
        return ESP_OK;
    }

    esp_err_t err = wifi_init_softap();

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Wi-Fi initialization failed: %s",
                 esp_err_to_name(err));
        return err;
    }

    err = start_webserver();

    if (err != ESP_OK) {
        return err;
    }

    BaseType_t ret = xTaskCreatePinnedToCore(
        ws_broadcast_task,
        "ws_broadcast",
        4096,
        (void *)s_server,
        1,
        NULL,
        0
    );

    if (ret != pdPASS) {
        httpd_stop(s_server);
        s_server = NULL;
        return ESP_ERR_NO_MEM;
    }

    return ESP_OK;
}
