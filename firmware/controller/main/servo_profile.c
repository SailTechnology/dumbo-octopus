#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "cJSON.h"
#include "nvs.h"
#include "navigation.h"
#include "servo_profile.h"

enum { PROFILE_VERSION = 1, LABEL_BYTES = 120, ROLE_BYTES = 240, FRAME_BYTES = 38 };
typedef struct {
    unsigned char version, has_label, has_role, has_frame;
    char label[LABEL_BYTES + 1], role[ROLE_BYTES + 1];
    unsigned char frame[FRAME_BYTES];
} profile_t;

static esp_err_t load_profile(unsigned index, profile_t *profile)
{
    memset(profile, 0, sizeof(*profile));
    profile->version = PROFILE_VERSION;
    nvs_handle_t nvs;
    esp_err_t err = nvs_open("servo_profiles", NVS_READONLY, &nvs);
    if (err == ESP_ERR_NVS_NOT_FOUND) return ESP_OK;
    if (err != ESP_OK) return err;
    char key[4]; snprintf(key, sizeof(key), "s%u", index);
    size_t len = sizeof(*profile);
    err = nvs_get_blob(nvs, key, profile, &len);
    nvs_close(nvs);
    if (err == ESP_ERR_NVS_NOT_FOUND) { memset(profile, 0, sizeof(*profile)); profile->version=PROFILE_VERSION; return ESP_OK; }
    if (err != ESP_OK) return err;
    if (len != sizeof(*profile) || profile->version != PROFILE_VERSION ||
        profile->has_label > 1 || profile->has_role > 1 || profile->has_frame > 1 ||
        !memchr(profile->label, 0, sizeof(profile->label)) || !memchr(profile->role, 0, sizeof(profile->role)))
        return ESP_ERR_INVALID_STATE;
    return ESP_OK;
}

static bool parse_frame(const char *hex, unsigned char frame[FRAME_BYTES])
{
    if (!hex || strlen(hex) != FRAME_BYTES * 2) return false;
    unsigned sum = 0;
    for (unsigned i=0;i<FRAME_BYTES;i++) {
        char pair[3] = {hex[2*i],hex[2*i+1],0};
        if (!isxdigit((unsigned char)pair[0]) || !isxdigit((unsigned char)pair[1])) return false;
        frame[i] = (unsigned char)strtoul(pair, NULL, 16);
        if (i < FRAME_BYTES-1) sum += frame[i];
    }
    return frame[0] == 0x26 && (unsigned char)(sum-1) == frame[FRAME_BYTES-1];
}

esp_err_t servo_profile_save_frame(unsigned index,const char *hex)
{
    unsigned char frame[FRAME_BYTES];profile_t profile,check;
    if(index>=5 || !parse_frame(hex,frame))return ESP_ERR_INVALID_ARG;
    esp_err_t err=load_profile(index,&profile);if(err!=ESP_OK)return err;
    memcpy(profile.frame,frame,sizeof(frame));profile.has_frame=1;
    nvs_handle_t nvs;err=nvs_open("servo_profiles",NVS_READWRITE,&nvs);
    if(err==ESP_OK){char key[4];snprintf(key,sizeof(key),"s%u",index);
        err=nvs_set_blob(nvs,key,&profile,sizeof(profile));if(err==ESP_OK)err=nvs_commit(nvs);nvs_close(nvs);}
    if(err==ESP_OK){err=load_profile(index,&check);if(err==ESP_OK&&memcmp(&profile,&check,sizeof(profile)))err=ESP_FAIL;}
    return err;
}

static cJSON *profile_json(unsigned index, const profile_t *profile)
{
    cJSON *item = cJSON_CreateObject();
    if (!item) return NULL;
    cJSON_AddNumberToObject(item, "servo", index);
    if (profile->has_label) cJSON_AddStringToObject(item, "label", profile->label); else cJSON_AddNullToObject(item, "label");
    if (profile->has_role) cJSON_AddStringToObject(item, "role", profile->role); else cJSON_AddNullToObject(item, "role");
    if (profile->has_frame) {
        char hex[FRAME_BYTES*2+1];
        for (unsigned i=0;i<FRAME_BYTES;i++) snprintf(hex+2*i, 3, "%02x", profile->frame[i]);
        cJSON_AddStringToObject(item, "frame_hex", hex);
    } else cJSON_AddNullToObject(item, "frame_hex");
    return item;
}

static esp_err_t send_json(httpd_req_t *req, cJSON *root)
{
    if (!root) return ESP_ERR_NO_MEM;
    char *body = cJSON_PrintUnformatted(root); cJSON_Delete(root);
    if (!body) return ESP_ERR_NO_MEM;
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    esp_err_t err = httpd_resp_sendstr(req, body); cJSON_free(body); return err;
}

static esp_err_t profile_get(httpd_req_t *req)
{
    cJSON *root=cJSON_CreateObject(); if (!root) return ESP_ERR_NO_MEM;
    char id[13]; navigation_device_id(id); cJSON_AddStringToObject(root,"device_id",id);
    cJSON *items=cJSON_AddArrayToObject(root,"profiles");
    if (!items) { cJSON_Delete(root); return ESP_ERR_NO_MEM; }
    for(unsigned i=0;i<5;i++) {
        profile_t profile; esp_err_t err=load_profile(i,&profile);
        if(err!=ESP_OK) { cJSON_Delete(root); return httpd_resp_send_err(req,HTTPD_500_INTERNAL_SERVER_ERROR,"Profile read failed"); }
        cJSON *item=profile_json(i,&profile);
        if(!item) { cJSON_Delete(root); return ESP_ERR_NO_MEM; }
        cJSON_AddItemToArray(items,item);
    }
    return send_json(req,root);
}

static esp_err_t profile_post(httpd_req_t *req)
{
    char type[48]={0}, body[1024];
    httpd_req_get_hdr_value_str(req,"Content-Type",type,sizeof(type));
    if(strncmp(type,"application/json",16) || req->content_len<=0 || req->content_len>=sizeof(body))
        return httpd_resp_send_err(req,HTTPD_400_BAD_REQUEST,"Use bounded JSON");
    size_t at=0;
    while(at<req->content_len) { int n=httpd_req_recv(req,body+at,req->content_len-at); if(n<=0)return ESP_FAIL; at+=n; }
    body[at]=0; cJSON *json=cJSON_ParseWithOpts(body,NULL,true);
    cJSON *id=cJSON_GetObjectItemCaseSensitive(json,"servo"), *label=cJSON_GetObjectItemCaseSensitive(json,"label"),
          *role=cJSON_GetObjectItemCaseSensitive(json,"role"), *frame=cJSON_GetObjectItemCaseSensitive(json,"frame_hex");
    bool valid=cJSON_IsObject(json) && cJSON_IsNumber(id) && isfinite(id->valuedouble) &&
        id->valuedouble==floor(id->valuedouble) && id->valuedouble>=0 && id->valuedouble<5 &&
        (label || role || frame);
    if (label) valid=valid && cJSON_IsString(label) && label->valuestring[0] && strlen(label->valuestring)<=LABEL_BYTES;
    if (role) valid=valid && cJSON_IsString(role) && strlen(role->valuestring)<=ROLE_BYTES;
    unsigned char parsed[FRAME_BYTES];
    if (frame) valid=valid && cJSON_IsString(frame) && parse_frame(frame->valuestring,parsed);
    if (!valid) { cJSON_Delete(json); return httpd_resp_send_err(req,HTTPD_400_BAD_REQUEST,"Invalid profile"); }
    unsigned index=(unsigned)id->valuedouble;
    profile_t old, updated; esp_err_t err=load_profile(index,&old);
    if(err!=ESP_OK) { cJSON_Delete(json); return httpd_resp_send_err(req,HTTPD_500_INTERNAL_SERVER_ERROR,"Profile read failed"); }
    updated=old;
    if(label) { memset(updated.label,0,sizeof(updated.label)); strcpy(updated.label,label->valuestring); updated.has_label=1; }
    if(role) { memset(updated.role,0,sizeof(updated.role)); strcpy(updated.role,role->valuestring); updated.has_role=1; }
    if(frame) { memcpy(updated.frame,parsed,sizeof(parsed)); updated.has_frame=1; }
    cJSON_Delete(json);
    if(memcmp(&old,&updated,sizeof(old))) {
        nvs_handle_t nvs; err=nvs_open("servo_profiles",NVS_READWRITE,&nvs);
        if(err==ESP_OK) {
            char key[4]; snprintf(key,sizeof(key),"s%u",index);
            err=nvs_set_blob(nvs,key,&updated,sizeof(updated));
            if(err==ESP_OK)err=nvs_commit(nvs);
            nvs_close(nvs);
        }
        if(err==ESP_OK) { profile_t check; err=load_profile(index,&check); if(err==ESP_OK && memcmp(&check,&updated,sizeof(check)))err=ESP_FAIL; }
    }
    if(err!=ESP_OK) return httpd_resp_send_err(req,HTTPD_500_INTERNAL_SERVER_ERROR,"Profile save or readback failed");
    cJSON *root=profile_json(index,&updated); if(!root)return ESP_ERR_NO_MEM;
    char device[13]; navigation_device_id(device); cJSON_AddStringToObject(root,"device_id",device);
    cJSON_AddTrueToObject(root,"verified"); return send_json(req,root);
}

esp_err_t servo_profile_register(httpd_handle_t server)
{
    const httpd_uri_t routes[]={
        {.uri="/api/servo-profile",.method=HTTP_GET,.handler=profile_get},
        {.uri="/api/servo-profile",.method=HTTP_POST,.handler=profile_post}};
    for(unsigned i=0;i<2;i++) { esp_err_t err=httpd_register_uri_handler(server,&routes[i]); if(err!=ESP_OK)return err; }
    return ESP_OK;
}
