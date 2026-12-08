#define SLIDE_GSM_HOST_TEST
#include "../src/slide_gsm.c"
#include <assert.h>

struct test_queue { unsigned n, size, count; unsigned char *items; };
static const char *input;
static size_t input_pos;
static int64_t clock_us;
static char output[1024];
static size_t output_pos;
void slide_gsm_sensor_summary(char *out, unsigned capacity) { snprintf(out, capacity, "S:? R:? T:? H:?"); }
static void fixture(const char *s) { input = s; input_pos = 0; clock_us = 0; output_pos = 0; memset(output, 0, sizeof(output)); }
int64_t esp_timer_get_time(void) { return clock_us += 1000; }
int uart_read_bytes(int p, void *out, unsigned n, unsigned t) { (void)p; (void)n; (void)t; if (!input[input_pos]) return 0; *(char *)out = input[input_pos++]; return 1; }
int uart_write_bytes(int p, const void *data, size_t n) { (void)p; assert(output_pos + n < sizeof(output)); memcpy(output + output_pos, data, n); output_pos += n; return (int)n; }
int uart_flush_input(int p) { (void)p; return 0; }
int uart_driver_install(int p,int a,int b,int c,void*d,int e) { (void)p;(void)a;(void)b;(void)c;(void)d;(void)e;return 0; }
int uart_param_config(int p,const uart_config_t*c) { (void)p;(void)c;return 0; }
int uart_set_pin(int p,int tx,int rx,int rts,int cts) { (void)p;(void)tx;(void)rx;(void)rts;(void)cts;return 0; }
const char *esp_err_to_name(int e) { (void)e; return "error"; }
void vTaskDelay(unsigned t) { (void)t; }
void vTaskDelete(void *p) { (void)p; }
int xTaskCreate(void (*f)(void *),const char*n,unsigned s,void*a,unsigned p,void*h) { (void)f;(void)n;(void)s;(void)a;(void)p;(void)h;return pdPASS; }
QueueHandle_t xQueueCreate(unsigned n,unsigned s) { QueueHandle_t q=calloc(1,sizeof(*q)); q->n=n;q->size=s;q->items=calloc(n,s);return q; }
BaseType_t xQueueSend(QueueHandle_t q,const void *item,unsigned t) { (void)t;if(q->count==q->n)return 0;memcpy(q->items+q->count++*q->size,item,q->size);return 1; }
BaseType_t xQueueReceive(QueueHandle_t q,void *item,unsigned t) { (void)t;if(!q->count)return 0;memcpy(item,q->items,q->size);--q->count;memmove(q->items,q->items+q->size,q->count*q->size);return 1; }
unsigned uxQueueMessagesWaiting(QueueHandle_t q) { return q->count; }
void vQueueDelete(QueueHandle_t q) { free(q->items);free(q); }

int main(void)
{
    char response[512];
    fixture("\r\n+CREG: 1\r\nOK\r\n"); assert(read_reply(response,sizeof(response),1000,false)==REPLY_OK);
    fixture("\r\n+CMS ERROR: 500\r\n"); assert(read_reply(response,sizeof(response),1000,false)==REPLY_ERROR);
    fixture("\r\n+CME ERROR: 10\r\n"); assert(read_reply(response,sizeof(response),1000,false)==REPLY_ERROR);
    fixture("\r\n+CEREG: 2\r\nOK\r\n"); assert(read_reply(response,sizeof(response),1000,false)==REPLY_OK); assert(!strcmp(s_health.status,"SEARCHING NETWORK"));
    fixture(""); assert(read_reply(response,sizeof(response),10,false)==REPLY_TIMEOUT);
    assert(registered("+CEREG: 0,1\n")); assert(registered("+CEREG: 2,5\n"));
    assert(!registered("+CEREG: 0,2\n")); assert(!registered("+CEREG: 0,3\n"));
    fixture("\r\n> \r\n+CMGS: 42\r\n\r\nOK\r\n");
    assert(send_sms("+10000000000","test")==1); assert(memchr(output,26,output_pos));
    fixture("\r\n> \r\n+CMS ERROR: 500\r\n"); assert(send_sms("+10000000000","test")==0);
    fixture("\r\n> "); assert(send_sms("+10000000000","test")==-1);
    fixture("\r\n> \r\nOK\r\n"); assert(send_sms("+10000000000","test")==-1);
    fixture("\r\n> \r\n+CMGS: 42\r\n"); assert(send_sms("+10000000000","test")==-1);
    fixture("\r\nERROR\r\n"); assert(send_sms("+10000000000","test")==0); assert(!memchr(output,26,output_pos));
    fixture(""); assert(!modem_ready());
    fixture("\r\nOK\r\n\r\nOK\r\n\r\nA7670C\r\nOK\r\n\r\n+CPIN: SIM PIN\r\nOK\r\n"); assert(!modem_ready());
    fixture("\r\nOK\r\n\r\nOK\r\n\r\nA7670C\r\nOK\r\n\r\n+CPIN: READY\r\nOK\r\n\r\n+CEREG: 0,2\r\nOK\r\n"); assert(!modem_ready());
    fixture("\r\nOK\r\n\r\nOK\r\n\r\nA7670C\r\nOK\r\n\r\n+CPIN: READY\r\nOK\r\n\r\n+CEREG: 0,1\r\nOK\r\n\r\n+CSQ: 18,99\r\nOK\r\n\r\nOK\r\n"); assert(modem_ready());
    sms_job_t formatted = {0}; strcpy(formatted.event.gps_status, "FRESH");
    strcpy(formatted.event.sensor, "RAIN"); strcpy(formatted.event.severity, "CAUTION");
    formatted.event.latitude = 1.25; formatted.event.longitude = 2.5; formatted.event.fix_age_s = 1;
    fixture(""); format_sms(&formatted, response, sizeof(response)); assert(strstr(response, "GPS 1.25000,2.50000"));
    formatted.event.fix_age_s = 16; format_sms(&formatted, response, sizeof(response)); assert(strstr(response, "GPS unavailable/stale"));
    s_queue=xQueueCreate(GSM_QUEUE_SIZE,sizeof(sms_job_t));
    slide_alert_event_t e={.id=1}; strcpy(e.sensor,"TILT");
    slide_gsm_alert(&e); slide_gsm_alert(&e); assert(uxQueueMessagesWaiting(s_queue)==1);
    for (e.id=2;e.id<=9;++e.id) slide_gsm_alert(&e);
    assert(uxQueueMessagesWaiting(s_queue)==8); assert(s_health.dropped==1);
    vQueueDelete(s_queue); s_queue=NULL;
    puts("GSM mock tests passed"); return 0;
}
