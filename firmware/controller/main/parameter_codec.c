#include "parameter_codec.h"
#include <stddef.h>
#include <string.h>
typedef enum {TYPE_float,TYPE_bool,TYPE_uint8_t,TYPE_int8_t,TYPE_uint16_t} field_type_t;
typedef struct {const char *name;size_t offset;field_type_t type;unsigned count;bool scalar;} field_t;
#define PARAM_FIELD(name,type,count,scalar) {#name,offsetof(motion_config_t,name),TYPE_##type,count,scalar},
static const field_t fields[]={
#include "parameter_fields.inc"
};
#undef PARAM_FIELD
static double get(const motion_config_t *c,const field_t *f,unsigned i) {
    const void *p=(const char *)c+f->offset;
    switch(f->type) {
    case TYPE_float:return ((const float *)p)[i];
    case TYPE_bool:return ((const bool *)p)[i];
    case TYPE_uint8_t:return ((const uint8_t *)p)[i];
    case TYPE_int8_t:return ((const int8_t *)p)[i];
    case TYPE_uint16_t:return ((const uint16_t *)p)[i];
    }return 0;
}
static bool set(motion_config_t *c,const field_t *f,unsigned i,const cJSON *v) {
    void *p=(char *)c+f->offset;
    if(f->type==TYPE_bool) {if(!cJSON_IsBool(v))return false;((bool *)p)[i]=cJSON_IsTrue(v);return true;}
    if(!cJSON_IsNumber(v)||!isfinite(v->valuedouble))return false;
    double n=v->valuedouble;
    if(f->type!=TYPE_float && n!=floor(n))return false;
    switch(f->type) {
    case TYPE_float:if(fabs(n)>3e38)return false;((float *)p)[i]=(float)n;break;
    case TYPE_uint8_t:if(n<0||n>255)return false;((uint8_t *)p)[i]=(uint8_t)n;break;
    case TYPE_int8_t:if(n< -128||n>127)return false;((int8_t *)p)[i]=(int8_t)n;break;
    case TYPE_uint16_t:if(n<0||n>65535)return false;((uint16_t *)p)[i]=(uint16_t)n;break;
    default:return false;
    }return true;
}
bool parameter_decode(const cJSON *o,motion_config_t *c) {
    if(!cJSON_IsObject(o))return false;
    *c=parameter_defaults();
    for(const cJSON *v=o->child;v;v=v->next) {
        const field_t *f=NULL;
        for(unsigned k=0;k<sizeof(fields)/sizeof(*fields);k++)if(!strcmp(v->string,fields[k].name)){f=&fields[k];break;}
        if(!f)return false;
        for(const cJSON *prior=o->child;prior!=v;prior=prior->next)if(!strcmp(prior->string,v->string))return false;
        if(!f->scalar && (!cJSON_IsArray(v)||cJSON_GetArraySize(v)!=(int)f->count))return false;
        for(unsigned i=0;i<f->count;i++)if(!set(c,f,i,f->scalar?v:cJSON_GetArrayItem(v,i)))return false;
    }
    c->duration_s=c->ramp_s=c->slew_us_s=c->frequency_slew_hz_s=0;
    return motion_config_valid(c);
}
cJSON *parameter_encode(const motion_config_t *c) {
    cJSON *o=cJSON_CreateObject();if(!o)return NULL;
    for(unsigned k=0;k<sizeof(fields)/sizeof(*fields);k++) {
        const field_t *f=&fields[k];cJSON *a=f->scalar?o:cJSON_AddArrayToObject(o,f->name);
        for(unsigned i=0;i<f->count;i++) {
            cJSON *v=f->type==TYPE_bool?cJSON_CreateBool(get(c,f,i)):cJSON_CreateNumber(get(c,f,i));
            if(f->scalar)cJSON_AddItemToObject(a,f->name,v);else cJSON_AddItemToArray(a,v);
        }
    }return o;
}
