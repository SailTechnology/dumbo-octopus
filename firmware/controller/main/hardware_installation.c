#include "hardware_installation.h"
#include "nvs.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

static struct { hardware_installation_t eyes; uint32_t revision; bool saved; esp_err_t load_error; } state;
static bool initialized;

static void defaults(hardware_installation_t *e)
{
    e->left_eye=0;
    for (unsigned i=0;i<2;i++) for(unsigned j=0;j<3;j++)
        e->rpy_deg[i][j]=e->position_mm[i][j]=NAN;
}
static bool valid(const hardware_installation_t *e)
{
    if(!e || e->left_eye>1)return false;
    for(unsigned i=0;i<2;i++)for(unsigned j=0;j<3;j++)
        if(isinf(e->rpy_deg[i][j])||isinf(e->position_mm[i][j]) ||
           (!isnan(e->rpy_deg[i][j]) && fabs(e->rpy_deg[i][j])>360) ||
           (!isnan(e->position_mm[i][j]) && fabs(e->position_mm[i][j])>100000))return false;
    return true;
}
static bool keys(const cJSON *o,const char *const *names,unsigned count)
{
    if(!cJSON_IsObject(o))return false;
    unsigned seen=0;
    for(const cJSON *p=o->child;p;p=p->next){
        unsigned i;for(i=0;i<count;i++)if(p->string && !strcmp(p->string,names[i]))break;
        if(i==count || (seen & (1u<<i)))return false;
        seen|=1u<<i;
    }
    return seen==((1u<<count)-1);
}
static bool matrix(const cJSON *a,double out[2][3])
{
    if(!cJSON_IsArray(a)||cJSON_GetArraySize(a)!=2)return false;
    for(unsigned i=0;i<2;i++){
        const cJSON *row=cJSON_GetArrayItem(a,i);
        if(!cJSON_IsArray(row)||cJSON_GetArraySize(row)!=3)return false;
        for(unsigned j=0;j<3;j++){
            const cJSON *v=cJSON_GetArrayItem(row,j);
            if(cJSON_IsNull(v))out[i][j]=NAN;
            else if(cJSON_IsNumber(v)&&isfinite(v->valuedouble))out[i][j]=v->valuedouble;
            else return false;
        }
    }
    return true;
}
bool hardware_installation_decode(const cJSON *o,hardware_installation_t *out)
{
    static const char *const names[]={"left_eye","rpy_deg","position_mm"};
    hardware_installation_t e;
    if(!out || !keys(o,names,3))return false;
    const cJSON *left=cJSON_GetObjectItemCaseSensitive(o,"left_eye");
    if(!cJSON_IsNumber(left)||(left->valuedouble!=0 && left->valuedouble!=1))return false;
    e.left_eye=(unsigned)left->valuedouble;
    if(!matrix(cJSON_GetObjectItemCaseSensitive(o,"rpy_deg"),e.rpy_deg)||
       !matrix(cJSON_GetObjectItemCaseSensitive(o,"position_mm"),e.position_mm) || !valid(&e))return false;
    *out=e;return true;
}
cJSON *hardware_installation_encode(const hardware_installation_t *e)
{
    if(!valid(e))return NULL;
    cJSON *o=cJSON_CreateObject();if(!o)return NULL;
    if(!cJSON_AddNumberToObject(o,"left_eye",e->left_eye))goto fail;
    const char *names[]={"rpy_deg","position_mm"};
    for(unsigned k=0;k<2;k++){
        cJSON *a=cJSON_AddArrayToObject(o,names[k]);if(!a)goto fail;
        for(unsigned i=0;i<2;i++){
            cJSON *row=cJSON_CreateArray();if(!row)goto fail;
            if(!cJSON_AddItemToArray(a,row)){cJSON_Delete(row);goto fail;}
            for(unsigned j=0;j<3;j++){
                double v=k?e->position_mm[i][j]:e->rpy_deg[i][j];
                cJSON *item=isnan(v)?cJSON_CreateNull():cJSON_CreateNumber(v);
                if(!item)goto fail;
                if(!cJSON_AddItemToArray(row,item)){cJSON_Delete(item);goto fail;}
            }
        }
    }
    return o;
fail:cJSON_Delete(o);return NULL;
}
static esp_err_t read_store(hardware_installation_t *eyes)
{
    nvs_handle_t h;esp_err_t e=nvs_open("hw_install",NVS_READONLY,&h);
    if(e!=ESP_OK)return e;
    size_t n=0;e=nvs_get_str(h,"schema1",NULL,&n);
    char *s=NULL;
    if(e==ESP_OK){if(n<3||n>4096)e=ESP_ERR_INVALID_SIZE;else if(!(s=malloc(n)))e=ESP_ERR_NO_MEM;}
    if(e==ESP_OK)e=nvs_get_str(h,"schema1",s,&n);
    nvs_close(h);
    if(e==ESP_OK){
        static const char *const names[]={"schema_version","eyes"};
        const char *end=NULL;cJSON *o=cJSON_ParseWithOpts(s,&end,true);
        const cJSON *v=cJSON_GetObjectItemCaseSensitive(o,"schema_version");
        if(!keys(o,names,2)||!cJSON_IsNumber(v)||v->valuedouble!=1 ||
           !hardware_installation_decode(cJSON_GetObjectItemCaseSensitive(o,"eyes"),eyes))e=ESP_ERR_INVALID_ARG;
        cJSON_Delete(o);
    }
    free(s);return e;
}
esp_err_t hardware_installation_load(void)
{
    defaults(&state.eyes);state.revision=1;state.saved=false;
    hardware_installation_t loaded;
    esp_err_t e=read_store(&loaded);
    if(e==ESP_OK){state.eyes=loaded;state.saved=true;}
    state.load_error=e;initialized=true;return e;
}
void hardware_installation_get(hardware_installation_t *out,uint32_t *revision,bool *saved,esp_err_t *load_error)
{
    if(out)*out=state.eyes;
    if(revision)*revision=state.revision;
    if(saved)*saved=state.saved;
    if(load_error)*load_error=state.load_error;
}
static bool same(const hardware_installation_t *a,const hardware_installation_t *b)
{
    if(a->left_eye!=b->left_eye)return false;
    for(unsigned i=0;i<2;i++)for(unsigned j=0;j<3;j++){
        double x[]={a->rpy_deg[i][j],a->position_mm[i][j]};
        double y[]={b->rpy_deg[i][j],b->position_mm[i][j]};
        for(unsigned k=0;k<2;k++)if(!(x[k]==y[k]||(isnan(x[k])&&isnan(y[k]))))return false;
    }
    return true;
}
esp_err_t hardware_installation_save(const hardware_installation_t *eyes,uint32_t revision)
{
    if(!valid(eyes))return ESP_ERR_INVALID_ARG;
    if(!initialized || (state.load_error!=ESP_OK && state.load_error!=ESP_ERR_NVS_NOT_FOUND) ||
       revision!=state.revision || state.revision==UINT32_MAX)return ESP_ERR_INVALID_STATE;
    cJSON *o=cJSON_CreateObject(),*encoded=hardware_installation_encode(eyes);
    if(!o||!encoded){cJSON_Delete(o);cJSON_Delete(encoded);return ESP_ERR_NO_MEM;}
    if(!cJSON_AddNumberToObject(o,"schema_version",1)||!cJSON_AddItemToObject(o,"eyes",encoded)){
        cJSON_Delete(encoded);cJSON_Delete(o);return ESP_ERR_NO_MEM;
    }
    char *s=cJSON_PrintUnformatted(o);cJSON_Delete(o);if(!s)return ESP_ERR_NO_MEM;
    nvs_handle_t h;esp_err_t e=nvs_open("hw_install",NVS_READWRITE,&h);
    if(e==ESP_OK){e=nvs_set_str(h,"schema1",s);if(e==ESP_OK)e=nvs_commit(h);nvs_close(h);}
    cJSON_free(s);
    hardware_installation_t check;
    if(e==ESP_OK)e=read_store(&check);
    if(e==ESP_OK&&!same(eyes,&check))e=ESP_FAIL;
    if(e==ESP_OK){state.eyes=check;state.saved=true;state.load_error=ESP_OK;state.revision++;}
    else { /* A commit may have succeeded; prevent further writes until explicit re-init. */
        state.saved=false;state.load_error=e;
    }
    return e;
}
