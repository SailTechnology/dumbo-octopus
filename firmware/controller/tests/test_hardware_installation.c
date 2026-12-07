#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "hardware_installation.h"
#include "nvs.h"
static char flash[4096],pending[4096];
static int fail_commit,fail_read,opens_read,opens_write;
esp_err_t nvs_open(const char *ns,int mode,nvs_handle_t *h){assert(!strcmp(ns,"hw_install"));*h=mode+1;if(mode==NVS_READONLY)opens_read++;else opens_write++;return ESP_OK;}
void nvs_close(nvs_handle_t h){(void)h;}
esp_err_t nvs_get_str(nvs_handle_t h,const char *k,char *v,size_t *n){assert(h==1&&!strcmp(k,"schema1"));if(fail_read)return ESP_FAIL;if(!flash[0])return ESP_ERR_NVS_NOT_FOUND;size_t len=strlen(flash)+1;if(!v){*n=len;return ESP_OK;}if(*n<len)return ESP_ERR_INVALID_SIZE;memcpy(v,flash,len);*n=len;return ESP_OK;}
esp_err_t nvs_set_str(nvs_handle_t h,const char *k,const char *v){assert(h==2&&!strcmp(k,"schema1"));strcpy(pending,v);return ESP_OK;}
esp_err_t nvs_commit(nvs_handle_t h){assert(h==2);if(fail_commit)return ESP_FAIL;strcpy(flash,pending);return ESP_OK;}
static void invalid(const char *s){cJSON *o=cJSON_Parse(s);hardware_installation_t x;assert(!hardware_installation_decode(o,&x));cJSON_Delete(o);}
int main(void){
 hardware_installation_t a,b;uint32_t rev;bool saved;esp_err_t err;
 assert(hardware_installation_load()==ESP_ERR_NVS_NOT_FOUND);
 hardware_installation_get(&a,&rev,&saved,&err);assert(rev==1&&!saved&&err==ESP_ERR_NVS_NOT_FOUND&&a.left_eye==0&&isnan(a.rpy_deg[0][0]));
 a.left_eye=1;a.rpy_deg[1][2]=37.5;a.position_mm[0][0]=-2;
 assert(hardware_installation_save(&a,2)==ESP_ERR_INVALID_STATE);
 int before=opens_read;assert(hardware_installation_save(&a,1)==ESP_OK);assert(opens_read==before+1&&opens_write==1);
 hardware_installation_get(&b,&rev,&saved,&err);assert(rev==2&&saved&&err==ESP_OK&&b.left_eye==1&&b.rpy_deg[1][2]==37.5&&isnan(b.rpy_deg[0][0]));
 assert(hardware_installation_load()==ESP_OK);hardware_installation_get(&b,&rev,&saved,&err);assert(rev==1&&saved&&b.position_mm[0][0]==-2);
 invalid("{\"left_eye\":0,\"left_eye\":1,\"rpy_deg\":[[null,null,null],[null,null,null]],\"position_mm\":[[null,null,null],[null,null,null]]}");
 invalid("{\"left_eye\":0,\"rpy_deg\":[[null]],\"position_mm\":[]}");
 invalid("{\"left_eye\":0,\"rpy_deg\":[[null,null,null],[null,null,null]],\"position_mm\":[[null,null,null],[null,null,null]],\"x\":1}");
 invalid("{\"left_eye\":0,\"rpy_deg\":[[361,null,null],[null,null,null]],\"position_mm\":[[null,null,null],[null,null,null]]}");
 invalid("{\"left_eye\":0,\"rpy_deg\":[[null,null,null],[null,null,null]],\"position_mm\":[[-100001,null,null],[null,null,null]]}");
 b=a;b.rpy_deg[0][0]=361;assert(hardware_installation_save(&b,1)==ESP_ERR_INVALID_ARG);
 fail_read=1;assert(hardware_installation_save(&a,1)==ESP_FAIL);hardware_installation_get(&b,&rev,&saved,&err);assert(rev==1&&!saved&&err==ESP_FAIL);fail_read=0;assert(hardware_installation_load()==ESP_OK);
 strcpy(flash,"{\"schema_version\":2,\"eyes\":{}}");assert(hardware_installation_load()==ESP_ERR_INVALID_ARG);assert(hardware_installation_save(&a,1)==ESP_ERR_INVALID_STATE);
 strcpy(flash,"{bad");assert(hardware_installation_load()==ESP_ERR_INVALID_ARG);assert(hardware_installation_save(&a,1)==ESP_ERR_INVALID_STATE);
 flash[0]=0;assert(hardware_installation_load()==ESP_ERR_NVS_NOT_FOUND);fail_commit=1;assert(hardware_installation_save(&a,1)==ESP_FAIL);hardware_installation_get(&b,&rev,&saved,&err);assert(rev==1&&!saved&&err==ESP_FAIL);fail_commit=0;
 assert(hardware_installation_load()==ESP_ERR_NVS_NOT_FOUND);fail_read=1;assert(hardware_installation_save(&a,1)==ESP_FAIL);hardware_installation_get(&b,&rev,&saved,&err);assert(rev==1&&!saved&&err==ESP_FAIL);fail_read=0;
 assert(hardware_installation_load()==ESP_OK);puts("hardware installation tests passed");return 0;
}
