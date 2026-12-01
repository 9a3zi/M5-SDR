#include "wsprnet.h"
#include "station_settings.h"
#include "wifi_net.h"
#include "esp_http_client.h"
#include "sdkconfig.h"
#define WSPRNET_URL "http://wsprnet.org/post?"
#include "esp_log.h"
#include "esp_heap_caps.h"
#include "nvs.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#define NET_QUEUE_LEN 64
#define NET_DMA_MIN (38*1024)
static StaticQueue_t queue_control;
static uint8_t *queue_storage;
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include <math.h>
static QueueHandle_t queue;
static bool enabled;
static unsigned sent, failed, dropped;
static int last_http;
typedef struct { char url[384]; time_t slot; } report_t;
static bool safe_call(const char *s) {
    size_t n=strlen(s); bool digit=false;
    if(n<3 || n>15) return false;
    for(;*s;s++) { if(isdigit((unsigned char)*s)) digit=true; else if(!isalpha((unsigned char)*s) && *s!='/') return false; }
    return digit;
}
static bool safe_grid(const char *s) {
    size_t n=strlen(s); if(n!=4 && n!=6) return false;
    return toupper((unsigned char)s[0])>='A' && toupper((unsigned char)s[0])<='R' && toupper((unsigned char)s[1])>='A' && toupper((unsigned char)s[1])<='R' && isdigit((unsigned char)s[2]) && isdigit((unsigned char)s[3]) && (n==4 || (toupper((unsigned char)s[4])>='A' && toupper((unsigned char)s[4])<='X' && toupper((unsigned char)s[5])>='A' && toupper((unsigned char)s[5])<='X'));
}
static void encode_call(char *out,const char *s) { while(*s) { if(*s=='/') { memcpy(out,"%2F",3); out+=3; } else *out++=*s; s++; } *out=0; }
bool wsprnet_enabled(void) { return __atomic_load_n(&enabled,__ATOMIC_RELAXED); }
void wsprnet_set_enabled(bool v) {
    __atomic_store_n(&enabled,v,__ATOMIC_RELAXED);
    if(!v && queue) xQueueReset(queue);

}
void wsprnet_status(char *out,size_t n) {
    snprintf(out,n,"NET %s OK%u E%u Q%u D%u HTTP%d",!wsprnet_enabled()?"OFF":!wifi_net_connected()?"WAIT":"ON",__atomic_load_n(&sent,__ATOMIC_RELAXED),__atomic_load_n(&failed,__ATOMIC_RELAXED),queue?(unsigned)uxQueueMessagesWaiting(queue):0,__atomic_load_n(&dropped,__ATOMIC_RELAXED),__atomic_load_n(&last_http,__ATOMIC_RELAXED));
}
void wsprnet_spot(const char *msg,uint32_t dial,float audio,int snr,float dt,int drift,time_t slot) {
    if(!wsprnet_enabled()) return;
    const char *reason = NULL;
    if(!queue || !wifi_net_time_ok() || !dial) reason = "state";
    else if(!isfinite(dt) || fabsf(dt)>5) reason = "DT";
    else if(!isfinite(audio) || audio<1300 || audio>1700) reason = "audio";
    if(reason) { (void)0; return; }
    char call[16],grid[9],extra; int power;
    if(sscanf(msg,"%15s %8s %d %c",call,grid,&power,&extra)!=3 || !safe_call(call) || !safe_grid(grid) || power<0 || power>60) { (void)0; return; }
    station_settings_t st; station_settings_get(&st);
    if(!safe_call(st.callsign)||!safe_grid(st.grid)) return;
    char rc[46],tc[46]; encode_call(rc,st.callsign); encode_call(tc,call);
    struct tm t; if(!gmtime_r(&slot,&t)) return;
    char date[8],hhmm[8]; strftime(date,sizeof date,"%y%m%d",&t); strftime(hhmm,sizeof hhmm,"%H%M",&t);
    report_t r={.slot=slot};
    int k=snprintf(r.url,sizeof r.url,WSPRNET_URL "function=wspr&rcall=%s&rgrid=%s&rqrg=%.6f&date=%s&time=%s&sig=%d&dt=%.1f&tqrg=%.6f&tcall=%s&tgrid=%s&dbm=%d&drift=%d&version=M5-SDR v2.1",rc,st.grid,(dial+1500.0)/1e6,date,hhmm,snr,(double)dt,(dial+(double)audio+2.197265625)/1e6,tc,grid,power,drift);
    if(k<0 || k>=(int)sizeof r.url) return;
    if(xQueueSend(queue,&r,0)!=pdTRUE) { __atomic_add_fetch(&dropped,1,__ATOMIC_RELAXED); (void)0; } else (void)0;
}
static void worker(void *arg) {
    (void)arg; report_t r;
    for(;;) {
        if(xQueueReceive(queue,&r,portMAX_DELAY)!=pdTRUE) {
            continue;
        }
        while(wsprnet_enabled() && !wifi_net_connected() && time(NULL)-r.slot<1800) vTaskDelay(pdMS_TO_TICKS(1000));
        if(!wsprnet_enabled()) continue;
        if(time(NULL)-r.slot>=1800) { __atomic_add_fetch(&dropped,1,__ATOMIC_RELAXED); continue; }
        esp_http_client_config_t cfg={.url=r.url,.timeout_ms=8000,.disable_auto_redirect=true};
        esp_http_client_handle_t c=esp_http_client_init(&cfg);
        // HTTP-only diagnostic guard; not a guarantee of DMA availability.
        if (heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA | MALLOC_CAP_8BIT) < NET_DMA_MIN ||
            heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA | MALLOC_CAP_8BIT) < 16*1024) {
            if(c) esp_http_client_cleanup(c);
            if(wsprnet_enabled() && xQueueSendToFront(queue,&r,0)!=pdTRUE)
                __atomic_add_fetch(&dropped,1,__ATOMIC_RELAXED);
            vTaskDelay(pdMS_TO_TICKS(5000));
            continue;
        }
        esp_err_t e=c?esp_http_client_perform(c):ESP_FAIL;
        int status=c?esp_http_client_get_status_code(c):0;
        __atomic_store_n(&last_http,status,__ATOMIC_RELAXED);
        if(c) esp_http_client_cleanup(c);
        if(e==ESP_OK && status>=200 && status<300) { __atomic_add_fetch(&sent,1,__ATOMIC_RELAXED); (void)0; }
        else { __atomic_add_fetch(&failed,1,__ATOMIC_RELAXED); ESP_LOGW("WSPRNET","upload failed: %s HTTP %d",esp_err_to_name(e),status); if(status>=300 && status<400) { ESP_LOGW("WSPRNET", "Redirect blocked: HTTP-only test; disabling upload"); wsprnet_set_enabled(false); } }
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
void wsprnet_init(void) {
    __atomic_store_n(&enabled,false,__ATOMIC_RELAXED); /* Always OFF at boot. */
    queue_storage=heap_caps_malloc(NET_QUEUE_LEN*sizeof(report_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if(queue_storage) queue=xQueueCreateStatic(NET_QUEUE_LEN,sizeof(report_t),queue_storage,&queue_control);
    if(!queue) {
        ESP_LOGE("WSPRNET", "PSRAM queue allocation failed");
        heap_caps_free(queue_storage); queue_storage=NULL;
        return;
    }
    if(xTaskCreate(worker,"wsprnet",6144,NULL,2,NULL)!=pdPASS) { vQueueDelete(queue); queue=NULL; heap_caps_free(queue_storage); queue_storage=NULL; }
}
