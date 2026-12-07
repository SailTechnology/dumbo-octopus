/* Production JSON codec + NVS wrapper with deterministic storage faults. */
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
typedef int esp_err_t;
typedef int nvs_handle_t;
enum {ESP_OK,ESP_FAIL,ESP_ERR_INVALID_SIZE,ESP_ERR_NO_MEM,ESP_ERR_INVALID_ARG,ESP_ERR_NVS_NOT_FOUND,NVS_READONLY,NVS_READWRITE};
static char flash[8192];
static int fail_commit,corrupt_read;
esp_err_t nvs_open(const char *ns,int mode,nvs_handle_t *h){(void)ns;(void)mode;*h=1;return ESP_OK;}
void nvs_close(nvs_handle_t h){(void)h;}
esp_err_t nvs_set_str(nvs_handle_t h,const char *k,const char *s){(void)h;(void)k;assert(strlen(s)<sizeof(flash));strcpy(flash,s);return ESP_OK;}
esp_err_t nvs_commit(nvs_handle_t h){(void)h;return fail_commit?ESP_FAIL:ESP_OK;}
esp_err_t nvs_get_str(nvs_handle_t h,const char *k,char *out,size_t *size){
    (void)h;(void)k;if(!flash[0])return ESP_ERR_NVS_NOT_FOUND;
    size_t n=strlen(flash)+1;if(!out){*size=n;return ESP_OK;}if(*size<n)return ESP_ERR_INVALID_SIZE;
    memcpy(out,flash,n);*size=n;if(corrupt_read && n>3)out[1]='!';return ESP_OK;
}
#include "../main/parameter_store.c"
int main(void){
    motion_config_t c=motion_defaults(),read;
    assert(parameter_store_load(&read)==ESP_ERR_NVS_NOT_FOUND);
    c.channel[0]=4;c.amplitude_us=600;c.controller_id=2;c.rate_i[0]=.15f;c.trim_us[3]=-120;
    assert(parameter_store_save(&c)==ESP_OK);assert(parameter_store_load(&read)==ESP_OK);assert(parameter_equal(&c,&read));
    fail_commit=1;assert(parameter_store_save(&c)==ESP_FAIL);fail_commit=0;
    corrupt_read=1;assert(parameter_store_save(&c)==ESP_FAIL);corrupt_read=0;
    const char *bad[]={"{\"controller_id\":256}","{\"controller_id\":1.5}","{\"frequency_hz\":1e100}","{\"rate_i\":[0,0]}","{\"typo\":3}","{\"amplitude_us\":1,\"amplitude_us\":2}","{\"direction\":[1,0,1,1]}","{\"waveform_id\":4}","{\"inertial_assist\":true}"};
    for(unsigned i=0;i<sizeof(bad)/sizeof(*bad);i++){cJSON *o=cJSON_Parse(bad[i]);assert(!parameter_decode(o,&read));cJSON_Delete(o);}
    cJSON *old=cJSON_Parse("{\"frequency_hz\":2,\"channel\":[4,3,1,0]}");
    assert(parameter_decode(old,&read));assert(read.channel[0]==4 && read.controller_id==0 && read.max_us[0]==4096);cJSON_Delete(old);
    strcpy(flash,"{\"unknown\":true}");assert(parameter_store_load(&read)==ESP_ERR_INVALID_ARG);
    puts("PASS parameter codec roundtrip, migration, NVS commit/readback faults and invalid transaction rejection");
}
