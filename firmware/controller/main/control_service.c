/* Bounded mailbox. HTTP only admits intents; this task owns command execution. */
#include <string.h>
#include "control_service.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

typedef enum {EMPTY,QUEUED,RUNNING,DONE} phase_t;
static struct {phase_t phase;uint64_t order;control_command_t command;control_receipt_t receipt;} slots[CONTROL_RECEIPTS];
static portMUX_TYPE queue_lock=portMUX_INITIALIZER_UNLOCKED;
static uint64_t sequence;
static bool started;
static TaskHandle_t s_worker_task;

static unsigned pending_locked(void)
{
    unsigned n=0;for(unsigned i=0;i<CONTROL_RECEIPTS;i++)if(slots[i].phase==QUEUED||slots[i].phase==RUNNING)++n;
    return n;
}
unsigned control_service_pending(void)
{portENTER_CRITICAL(&queue_lock);unsigned n=pending_locked();portEXIT_CRITICAL(&queue_lock);return n;}

esp_err_t control_service_submit(const control_command_t *c,control_receipt_t *r)
{
    if(!r)return ESP_ERR_INVALID_ARG;
    *r=(control_receipt_t){.error=ESP_ERR_INVALID_ARG,.result="invalid_command",.phase="rejected"};
    if(!c||!c->id[0]||!memchr(c->id,0,sizeof(c->id))||(unsigned)c->op>=CONTROL_OP_COUNT)return r->error;
    memcpy(r->id,c->id,sizeof(r->id));r->op=c->op;
    portENTER_CRITICAL(&queue_lock);
    r->error=ESP_ERR_INVALID_STATE;r->result="service_not_ready";
    if(!started)goto done;
    for(unsigned i=0;i<CONTROL_RECEIPTS;i++)if(slots[i].phase!=EMPTY && !strcmp(c->id,slots[i].command.id)){
        if(c->op==slots[i].command.op&&!memcmp(c->digest,slots[i].command.digest,32)){
            *r=slots[i].receipt;r->duplicate=true;
        }else{r->error=ESP_ERR_INVALID_ARG;r->result="command_id_conflict";}
        goto done;
    }
    if(c->op==CONTROL_STOP){
        for(unsigned i=0;i<CONTROL_RECEIPTS;i++)if(slots[i].phase==QUEUED){
            slots[i].phase=DONE;slots[i].receipt.error=ESP_ERR_INVALID_STATE;
            slots[i].receipt.result="superseded_by_stop";slots[i].receipt.phase="cancelled";
        }
    }else{
        for(unsigned i=0;i<CONTROL_RECEIPTS;i++)if(slots[i].phase==QUEUED && slots[i].command.op==CONTROL_STOP){r->result="stop_pending";goto done;}
        if(pending_locked()>=CONTROL_QUEUE_CAPACITY){r->result="queue_full";goto done;}
    }
    int index=-1;
    for(unsigned i=0;i<CONTROL_RECEIPTS;i++){
        if(slots[i].phase==EMPTY){index=(int)i;break;}
        if(slots[i].phase==DONE && (index<0||slots[i].order<slots[index].order))index=(int)i;
    }
    if(index<0){r->result="queue_full";goto done;}
    r->error=ESP_OK;r->result="queued";r->phase="queued";
    slots[index].command=*c;slots[index].receipt=*r;slots[index].order=++sequence;slots[index].phase=QUEUED;
done:
    portEXIT_CRITICAL(&queue_lock);
    if(r->error==ESP_OK && r->phase && !strcmp(r->phase,"queued") && s_worker_task)xTaskNotifyGive(s_worker_task);
    return r->error;
}

bool control_service_lookup(const char *id,control_receipt_t *r)
{
    bool found=false;portENTER_CRITICAL(&queue_lock);
    for(unsigned i=0;i<CONTROL_RECEIPTS;i++)if(slots[i].phase!=EMPTY&&!strcmp(id,slots[i].command.id)){
        *r=slots[i].receipt;found=true;break;
    }portEXIT_CRITICAL(&queue_lock);return found;
}

void control_service_step(void)
{
    int index=-1;control_command_t c;
    portENTER_CRITICAL(&queue_lock);
    for(unsigned i=0;i<CONTROL_RECEIPTS;i++)if(slots[i].phase==QUEUED){
        if(index<0 || slots[i].command.op==CONTROL_STOP || slots[i].order<slots[index].order)index=(int)i;
        if(slots[i].command.op==CONTROL_STOP)break;
    }
    if(index>=0){slots[index].phase=RUNNING;slots[index].receipt.phase="executing";c=slots[index].command;}
    portEXIT_CRITICAL(&queue_lock);
    if(index<0)return;
    control_receipt_t result;control_execute(&c,&result);
    portENTER_CRITICAL(&queue_lock);slots[index].receipt=result;slots[index].phase=DONE;portEXIT_CRITICAL(&queue_lock);
}
static void worker(void *arg)
{
    (void)arg;
    for(;;){control_service_step();ulTaskNotifyTake(pdTRUE,pdMS_TO_TICKS(5));}
}
esp_err_t control_service_start(void)
{
    if(started)return ESP_OK;
    if(xTaskCreatePinnedToCore(worker,"control_cmd",6144,NULL,4,&s_worker_task,0)!=pdPASS)return ESP_ERR_NO_MEM;
    started=true;return ESP_OK;
}
