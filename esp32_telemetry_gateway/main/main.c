#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/event_groups.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "nvs_flash.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "secrets.h"

static const char *TAG = "TELEM_GW";


#define WIFI_CONNECTED_BIT  BIT0

// --- UART2 Pinout & Protocol Constants ---
#define TELEM_UART_NUM      UART_NUM_2
#define TELEM_TX_PIN        GPIO_NUM_17
#define TELEM_RX_PIN        GPIO_NUM_16
#define TELEM_BAUD_RATE     115200
#define UART_RX_BUF_SIZE    1024

#define FRAME_SOF_1         0xAA
#define FRAME_SOF_2         0x55
#define FRAME_TYPE_TELEM    0x01
#define FRAME_TYPE_ALERT    0x02
#define FRAME_TYPE_CMD      0x10
#define FRAME_TYPE_ACK      0x11

#define CMD_SET_RATE        0x01
#define CMD_SET_ARM         0x02
#define CMD_CALIBRATE       0x03

#define STATUS_ACK          0x06
#define STATUS_NACK         0x15

// MPU-6050 Complementary Filter Constants
#define GYRO_LSB_PER_DPS    131.0f
#define RAD_TO_DEG          57.2957795f
#define COMP_ALPHA          0.98f

typedef struct __attribute__((packed)) {
    uint8_t  sof1;
    uint8_t  sof2;
    uint8_t  msg_type;
    uint8_t  payload_len;
    uint32_t timestamp_ms;
    int16_t  accel[3];
    int16_t  gyro[3];
    uint16_t pot[2];
    uint16_t crc16;
} TelemetryFrame_t;

typedef struct __attribute__((packed)) {
    uint8_t  sof1;
    uint8_t  sof2;
    uint8_t  msg_type;
    uint8_t  code;
    uint16_t param;
    uint16_t crc16;
} ControlFrame_t;

_Static_assert(sizeof(TelemetryFrame_t) == 26, "TelemetryFrame_t must be 26 bytes");
_Static_assert(sizeof(ControlFrame_t) == 8, "ControlFrame_t must be 8 bytes");

typedef enum {
    PARSER_WAIT_SOF1 = 0,
    PARSER_WAIT_SOF2,
    PARSER_READ_TYPE,
    PARSER_COLLECT_BODY
} ParserState_t;

static QueueHandle_t      telemetry_queue = NULL;
static EventGroupHandle_t wifi_event_group = NULL;
static httpd_handle_t     web_server = NULL;
static volatile int       active_ws_fd = -1;

static volatile uint32_t valid_frames  = 0;
static volatile uint32_t alert_frames  = 0;
static volatile uint32_t crc_errors    = 0;
static volatile uint32_t sync_drops    = 0;
static volatile uint8_t  last_ack_code = 0;
static volatile uint8_t  last_ack_cmd  = 0;

static volatile float    est_roll_deg  = 0.0f;
static volatile float    est_pitch_deg = 0.0f;
static uint32_t          prev_ts_ms    = 0;
static bool              filter_seeded = false;

static char              ws_json_buf[320];

// Single-page dashboard with Complementary Filter Roll/Pitch + Dual Scrolling Canvas Plots
static const char INDEX_HTML[] =
"<!DOCTYPE html><html><head><meta charset='utf-8'><meta name='viewport' content='width=device-width,initial-scale=1'>"
"<title>STM32-ESP32 Telemetry & Attitude</title><style>"
"body{font-family:system-ui,sans-serif;background:#0f172a;color:#e2e8f0;margin:16px;}"
".card{background:#1e293b;border-radius:10px;padding:14px;margin-bottom:12px;border:1px solid #334155;}"
".alert{background:#7f1d1d;border-color:#ef4444;}"
"button{background:#2563eb;color:#fff;border:none;padding:9px 13px;border-radius:6px;margin:3px;cursor:pointer;font-weight:600;}"
"button:hover{background:#1d4ed8;} .btn-warn{background:#dc2626;} .btn-ok{background:#16a34a;}"
".grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(165px,1fr));gap:10px;}"
".charts{display:grid;grid-template-columns:repeat(auto-fit,minmax(300px,1fr));gap:12px;margin-top:12px;}"
".val{font-size:1.2rem;font-weight:700;color:#38bdf8;}"
"canvas{width:100%;height:170px;background:#0b1120;border-radius:6px;display:block;margin-top:8px;}"
".leg{font-size:0.85rem;margin-top:4px;}"
"</style></head><body>"
"<h2>Dual-MCU Telemetry, Attitude & Security Gateway</h2>"
"<div id='banner' class='card'>Status: <b id='status'>Connecting...</b> | ACK: <b id='ack'>--</b></div>"
"<div class='card'>"
"<button onclick=\"sendCmd('rate',100)\">100 Hz</button>"
"<button onclick=\"sendCmd('rate',50)\">50 Hz</button>"
"<button onclick=\"sendCmd('rate',10)\">10 Hz</button>"
"<button class='btn-ok' onclick=\"sendCmd('arm',1)\">Arm Node</button>"
"<button class='btn-warn' onclick=\"sendCmd('arm',0)\">Disarm Node</button>"
"<button onclick=\"sendCmd('cal',0)\">Calibrate IMU</button>"
"</div>"
"<div class='grid'>"
"<div class='card'>Roll / Pitch<div class='val' id='att'>0.0&deg;, 0.0&deg;</div></div>"
"<div class='card'>Valid / Alerts<div class='val' id='ok'>0 / 0</div></div>"
"<div class='card'>CRC Errors<div class='val' id='crc'>0</div></div>"
"<div class='card'>Accel (X,Y,Z)<div class='val' id='acc'>0, 0, 0</div></div>"
"<div class='card'>Gyro (X,Y,Z)<div class='val' id='gyr'>0, 0, 0</div></div>"
"<div class='card'>Pots (CH0,CH1)<div class='val' id='pot'>0, 0</div></div>"
"</div>"
"<div class='charts'>"
"<div class='card'><b>Attitude Fusion (&plusmn;90&deg;)</b>"
"<div class='leg'><span style='color:#38bdf8'>&#9632; Roll</span> &nbsp; <span style='color:#f59e0b'>&#9632; Pitch</span></div>"
"<canvas id='cAtt' width='420' height='170'></canvas></div>"
"<div class='card'><b>Potentiometer Channels (0&ndash;4095)</b>"
"<div class='leg'><span style='color:#22c55e'>&#9632; Pot 0</span> &nbsp; <span style='color:#e879f9'>&#9632; Pot 1</span></div>"
"<canvas id='cPot' width='420' height='170'></canvas></div>"
"</div><script>"
"const N=120,rH=[],pH=[],aH=[],bH=[];"
"function push(arr,v){arr.push(v);if(arr.length>N)arr.shift();}"
"function draw(id,s1,s2,c1,c2,minV,maxV){"
"const cv=document.getElementById(id),ctx=cv.getContext('2d'),w=cv.width,h=cv.height;"
"ctx.clearRect(0,0,w,h);ctx.strokeStyle='#1e293b';ctx.lineWidth=1;"
"for(let g=1;g<4;g++){let y=h*g/4;ctx.beginPath();ctx.moveTo(0,y);ctx.lineTo(w,y);ctx.stroke();}"
"[[s1,c1],[s2,c2]].forEach(([arr,col])=>{if(arr.length<2)return;ctx.strokeStyle=col;ctx.lineWidth=2;ctx.beginPath();"
"arr.forEach((v,i)=>{let x=i*(w/(N-1)),y=h-((v-minV)/(maxV-minV))*h;y=Math.max(2,Math.min(h-2,y));i?ctx.lineTo(x,y):ctx.moveTo(x,y);});ctx.stroke();});}"
"let ws=new WebSocket('ws://'+location.host+'/ws');"
"ws.onopen=()=>{document.getElementById('status').textContent='LIVE (10Hz WS)';ws.send('{\"cmd\":\"hello\"}');};"
"ws.onmessage=(e)=>{let d=JSON.parse(e.data);"
"document.getElementById('att').textContent=d.roll.toFixed(1)+'\u00B0, '+d.pitch.toFixed(1)+'\u00B0';"
"document.getElementById('ok').textContent=d.ok+' / '+d.alerts;"
"document.getElementById('crc').textContent=d.crc;"
"document.getElementById('acc').textContent=d.acc.join(', ');"
"document.getElementById('gyr').textContent=d.gyr.join(', ');"
"document.getElementById('pot').textContent=d.pot.join(', ');"
"document.getElementById('ack').textContent=d.ack;"
"push(rH,d.roll);push(pH,d.pitch);push(aH,d.pot[0]);push(bH,d.pot[1]);"
"draw('cAtt',rH,pH,'#38bdf8','#f59e0b',-90,90);draw('cPot',aH,bH,'#22c55e','#e879f9',0,4095);"
"let b=document.getElementById('banner');"
"if(d.tamper){b.classList.add('alert');document.getElementById('status').textContent='TAMPER ALERT!';}"
"else{b.classList.remove('alert');document.getElementById('status').textContent='ARMED / NORMAL';}};"
"function sendCmd(c,v){if(ws.readyState===1)ws.send(JSON.stringify({cmd:c,val:v}));}"
"</script></body></html>";

static uint16_t crc16_compute(const uint8_t *data, uint16_t len) {
    uint16_t crc = 0xFFFF;
    for (uint16_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (uint8_t b = 0; b < 8; b++) {
            crc = (crc & 0x0001) ? ((crc >> 1) ^ 0xA001) : (crc >> 1);
        }
    }
    return crc;
}

static void update_attitude_filter(const TelemetryFrame_t *f) {
    float ax = (float)f->accel[0];
    float ay = (float)f->accel[1];
    float az = (float)f->accel[2];

    float acc_roll  = atan2f(ay, az) * RAD_TO_DEG;
    float acc_pitch = atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG;

    if (!filter_seeded || f->timestamp_ms <= prev_ts_ms) {
        est_roll_deg  = acc_roll;
        est_pitch_deg = acc_pitch;
        prev_ts_ms    = f->timestamp_ms;
        filter_seeded = true;
        return;
    }

    float dt = (float)(f->timestamp_ms - prev_ts_ms) * 0.001f;
    prev_ts_ms = f->timestamp_ms;
    if (dt > 0.25f) {
        dt = 0.01f; // Guard against large gap after rate change or reset
    }

    float gx_dps = (float)f->gyro[0] / GYRO_LSB_PER_DPS;
    float gy_dps = (float)f->gyro[1] / GYRO_LSB_PER_DPS;

    est_roll_deg  = COMP_ALPHA * (est_roll_deg  + gx_dps * dt) + (1.0f - COMP_ALPHA) * acc_roll;
    est_pitch_deg = COMP_ALPHA * (est_pitch_deg + gy_dps * dt) + (1.0f - COMP_ALPHA) * acc_pitch;
}

static void uart_telem_init(void) {
    const uart_config_t uart_cfg = {
        .baud_rate  = TELEM_BAUD_RATE,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    ESP_ERROR_CHECK(uart_param_config(TELEM_UART_NUM, &uart_cfg));
    ESP_ERROR_CHECK(uart_set_pin(TELEM_UART_NUM, TELEM_TX_PIN, TELEM_RX_PIN,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    ESP_ERROR_CHECK(uart_driver_install(TELEM_UART_NUM, UART_RX_BUF_SIZE, 256, 0, NULL, 0));
    uart_flush_input(TELEM_UART_NUM);
}

static void send_stm32_command(uint8_t cmd_id, uint16_t param) {
    ControlFrame_t cmd = {
        .sof1     = FRAME_SOF_1,
        .sof2     = FRAME_SOF_2,
        .msg_type = FRAME_TYPE_CMD,
        .code     = cmd_id,
        .param    = param,
        .crc16    = 0
    };
    cmd.crc16 = crc16_compute((uint8_t *)&cmd, sizeof(ControlFrame_t) - 2);
    uart_write_bytes(TELEM_UART_NUM, (const char *)&cmd, sizeof(ControlFrame_t));
    ESP_LOGI(TAG, "TX CMD -> STM32: cmd=0x%02X param=%u", cmd_id, param);
}

static void uart_rx_parser_task(void *arg) {
    uint8_t rx_chunk[128];
    uint8_t frame_buf[sizeof(TelemetryFrame_t)];
    ParserState_t state = PARSER_WAIT_SOF1;
    uint8_t idx = 0;
    uint8_t expected_len = 0;

    while (1) {
        int len = uart_read_bytes(TELEM_UART_NUM, rx_chunk, sizeof(rx_chunk), pdMS_TO_TICKS(10));
        for (int i = 0; i < len; i++) {
            uint8_t byte = rx_chunk[i];

            switch (state) {
                case PARSER_WAIT_SOF1:
                    if (byte == FRAME_SOF_1) {
                        frame_buf[0] = byte;
                        state = PARSER_WAIT_SOF2;
                    } else {
                        sync_drops++;
                    }
                    break;

                case PARSER_WAIT_SOF2:
                    if (byte == FRAME_SOF_2) {
                        frame_buf[1] = byte;
                        state = PARSER_READ_TYPE;
                    } else if (byte == FRAME_SOF_1) {
                        frame_buf[0] = byte;
                    } else {
                        sync_drops++;
                        state = PARSER_WAIT_SOF1;
                    }
                    break;

                case PARSER_READ_TYPE:
                    frame_buf[2] = byte;
                    idx = 3;
                    if (byte == FRAME_TYPE_TELEM || byte == FRAME_TYPE_ALERT) {
                        expected_len = sizeof(TelemetryFrame_t);
                        state = PARSER_COLLECT_BODY;
                    } else if (byte == FRAME_TYPE_ACK) {
                        expected_len = sizeof(ControlFrame_t);
                        state = PARSER_COLLECT_BODY;
                    } else {
                        sync_drops++;
                        state = PARSER_WAIT_SOF1;
                    }
                    break;

                case PARSER_COLLECT_BODY:
                    frame_buf[idx++] = byte;
                    if (idx == expected_len) {
                        uint16_t rx_crc   = (uint16_t)(frame_buf[expected_len - 2] | (frame_buf[expected_len - 1] << 8));
                        uint16_t calc_crc = crc16_compute(frame_buf, expected_len - 2);

                        if (calc_crc == rx_crc) {
                            if (frame_buf[2] == FRAME_TYPE_ACK) {
                                ControlFrame_t ack;
                                memcpy(&ack, frame_buf, sizeof(ControlFrame_t));
                                last_ack_code = ack.code;
                                last_ack_cmd  = (uint8_t)ack.param;
                                ESP_LOGI(TAG, "RX %s <- STM32 (cmd=0x%02X)",
                                         (ack.code == STATUS_ACK) ? "ACK" : "NACK", last_ack_cmd);
                            } else {
                                TelemetryFrame_t frame;
                                memcpy(&frame, frame_buf, sizeof(TelemetryFrame_t));
                                valid_frames++;
                                if (frame.msg_type == FRAME_TYPE_ALERT) {
                                    alert_frames++;
                                }
                                update_attitude_filter(&frame);
                                xQueueOverwrite(telemetry_queue, &frame);
                            }
                        } else {
                            crc_errors++;
                        }
                        state = PARSER_WAIT_SOF1;
                    }
                    break;
            }
        }
    }
}

// --- HTTP & WebSocket Handlers ---
static esp_err_t index_get_handler(httpd_req_t *req) {
    httpd_resp_set_type(req, "text/html");
    return httpd_resp_send(req, INDEX_HTML, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t ws_handler(httpd_req_t *req) {
    int fd = httpd_req_to_sockfd(req);
    if (fd >= 0 && active_ws_fd != fd) {
        active_ws_fd = fd;
        ESP_LOGI(TAG, "WebSocket client bound (fd=%d)", active_ws_fd);
    }
    if (req->method == HTTP_GET) {
        return ESP_OK;
    }

    httpd_ws_frame_t ws_pkt = { .type = HTTPD_WS_TYPE_TEXT };
    if (httpd_ws_recv_frame(req, &ws_pkt, 0) != ESP_OK || ws_pkt.len == 0 || ws_pkt.len > 127) {
        return ESP_OK;
    }

    char buf[128] = {0};
    ws_pkt.payload = (uint8_t *)buf;
    if (httpd_ws_recv_frame(req, &ws_pkt, ws_pkt.len) == ESP_OK) {
        if (strstr(buf, "\"rate\"")) {
            uint16_t hz = strstr(buf, "100") ? 100 : (strstr(buf, "50") ? 50 : 10);
            send_stm32_command(CMD_SET_RATE, hz);
        } else if (strstr(buf, "\"arm\"")) {
            uint16_t arm = strstr(buf, ":1") ? 1 : 0;
            send_stm32_command(CMD_SET_ARM, arm);
        } else if (strstr(buf, "\"cal\"")) {
            filter_seeded = false; // Re-seed attitude cleanly on IMU calibration
            send_stm32_command(CMD_CALIBRATE, 0);
        }
    }
    return ESP_OK;
}

static void ws_async_send_cb(void *arg) {
    if (web_server == NULL || active_ws_fd < 0) {
        return;
    }
    httpd_ws_frame_t pkt = {
        .final   = true,
        .type    = HTTPD_WS_TYPE_TEXT,
        .payload = (uint8_t *)ws_json_buf,
        .len     = strlen(ws_json_buf)
    };
    esp_err_t err = httpd_ws_send_frame_async(web_server, active_ws_fd, &pkt);
    if (err != ESP_OK) {
        active_ws_fd = -1;
    }
}

static void ws_broadcast_task(void *arg) {
    TelemetryFrame_t latest;

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(100));

        if (web_server != NULL && active_ws_fd >= 0) {
            memset(&latest, 0, sizeof(latest));
            xQueuePeek(telemetry_queue, &latest, 0);

            snprintf(ws_json_buf, sizeof(ws_json_buf),
                     "{\"ok\":%lu,\"crc\":%lu,\"alerts\":%lu,\"tamper\":%d,"
                     "\"roll\":%.2f,\"pitch\":%.2f,"
                     "\"acc\":[%d,%d,%d],\"gyr\":[%d,%d,%d],\"pot\":[%u,%u],\"ack\":\"%s(0x%02X)\"}",
                     (unsigned long)valid_frames,
                     (unsigned long)crc_errors,
                     (unsigned long)alert_frames,
                     (latest.msg_type == FRAME_TYPE_ALERT) ? 1 : 0,
                     est_roll_deg, est_pitch_deg,
                     latest.accel[0], latest.accel[1], latest.accel[2],
                     latest.gyro[0],  latest.gyro[1],  latest.gyro[2],
                     latest.pot[0],   latest.pot[1],
                     (last_ack_code == STATUS_ACK) ? "ACK" : "WAIT",
                     last_ack_cmd);

            httpd_queue_work(web_server, ws_async_send_cb, NULL);
        }
    }
}

static void start_webserver(void) {
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    if (httpd_start(&web_server, &config) == ESP_OK) {
        httpd_uri_t idx_uri = { .uri = "/", .method = HTTP_GET, .handler = index_get_handler };
        httpd_uri_t ws_uri  = { .uri = "/ws", .method = HTTP_GET, .handler = ws_handler, .is_websocket = true };
        httpd_register_uri_handler(web_server, &idx_uri);
        httpd_register_uri_handler(web_server, &ws_uri);
    }
}

// --- Wi-Fi Station Init ---
static void wifi_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data) {
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        esp_wifi_connect();
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *event = (ip_event_got_ip_t *)data;
        ESP_LOGI(TAG, "Dashboard Ready -> Open http://" IPSTR " in your browser", IP2STR(&event->ip_info.ip));
        xEventGroupSetBits(wifi_event_group, WIFI_CONNECTED_BIT);
    }
}

static void wifi_init_sta(void) {
    wifi_event_group = xEventGroupCreate();
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL, NULL));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL, NULL));

    wifi_config_t wifi_config = {
        .sta = {
            .ssid     = WIFI_SSID,
            .password = WIFI_PASS,
            .threshold.authmode = WIFI_AUTH_WPA2_PSK,
        },
    };
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());
}

void app_main(void) {
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    telemetry_queue = xQueueCreate(1, sizeof(TelemetryFrame_t));
    configASSERT(telemetry_queue != NULL);

    uart_telem_init();
    wifi_init_sta();
    start_webserver();

    xTaskCreatePinnedToCore(uart_rx_parser_task, "uart_parser", 4096, NULL, 12, NULL, 1);
    xTaskCreatePinnedToCore(ws_broadcast_task,   "ws_push",     4096, NULL, 5,  NULL, 0);
}