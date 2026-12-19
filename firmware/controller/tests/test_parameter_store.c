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
    assert(!c.unified_yaw_disable_eq);
    c.channel[0]=4;c.amplitude_us=600;c.controller_id=2;c.rate_i[0]=.15f;c.trim_us[3]=-120;
    c.stabilize=c.depth_hold=true;c.controller_id=3;
    c.unified_adaptation=false;
    c.unified_identification_mode=2;c.unified_identification_gait[U_F]=1.15f;
    c.unified_identification_gait[U_DW]=.05f;c.unified_identification_gait[U_EQ]=-6;
    assert(parameter_store_save(&c)==ESP_OK);assert(parameter_store_load(&read)==ESP_OK);assert(parameter_equal(&c,&read));
    assert(!read.unified_yaw_disable_eq);
    assert(read.unified_identification_mode==2&&read.unified_identification_gait[U_F]==1.15f);
    assert(read.unified_identification_gait[U_DW]==.05f&&read.unified_identification_gait[U_EQ]==-6);
    c.unified_identification_mode=0;c.unified_yaw_disable_eq=true;
    assert(parameter_store_save(&c)==ESP_OK);assert(parameter_store_load(&read)==ESP_OK);
    assert(read.unified_yaw_disable_eq && parameter_equal(&c,&read));
    fail_commit=1;assert(parameter_store_save(&c)==ESP_FAIL);fail_commit=0;
    corrupt_read=1;assert(parameter_store_save(&c)==ESP_FAIL);corrupt_read=0;
    const char *bad[]={"{\"controller_id\":256}","{\"controller_id\":1.5}","{\"frequency_hz\":1e100}","{\"rate_i\":[0,0]}","{\"typo\":3}","{\"amplitude_us\":1,\"amplitude_us\":2}","{\"direction\":[1,0,1,1]}","{\"waveform_id\":4}","{\"inertial_assist\":true}","{\"unified_identification_mode\":3}","{\"unified_identification_gait\":[1,0]}"};
    for(unsigned i=0;i<sizeof(bad)/sizeof(*bad);i++){cJSON *o=cJSON_Parse(bad[i]);assert(!parameter_decode(o,&read));cJSON_Delete(o);}
    cJSON *old=cJSON_Parse("{\"frequency_hz\":2,\"channel\":[4,3,1,0]}");
    assert(parameter_decode(old,&read));
    assert(read.channel[0]==4 && read.controller_id==parameter_defaults().controller_id && read.max_us[0]==4096);
    cJSON_Delete(old);
    assert(!read.unified_bench_frame && !read.unified_heading_gate && !read.unified_yaw_disable_dw);
    assert(!read.unified_yaw_recovery && !read.unified_cruise_refine && !read.unified_yaw_recheck);
    c=motion_defaults();c.controller_id=3;c.stabilize=c.depth_hold=true;
    const unsigned map[4]={1,0,4,3};
    for(unsigned i=0;i<4;i++){c.channel[i]=map[i];c.direction[i]=-1;}
    c.unified_bench_frame=c.unified_heading_gate=c.unified_yaw_disable_dw=true;
    assert(parameter_store_save(&c)==ESP_OK && parameter_store_load(&read)==ESP_OK);
    assert(read.unified_bench_frame && read.unified_heading_gate && read.unified_yaw_disable_dw);
    assert(parameter_equal(&c,&read));
    assert(!read.unified_yaw_disable_eq);
    assert(read.unified_identification_mode==0&&read.unified_identification_gait[U_F]==1.0f);
    c.unified_yaw_recovery=true;
    assert(!motion_config_valid(&c));
    c.unified_yaw_response_dps=-12;c.yaw_rate_dps=1;
    assert(!motion_config_valid(&c));
    c.yaw_rate_dps=0;c.unified_yaw_recovery=false;c.unified_cruise_refine=true;
    assert(!motion_config_valid(&c));
    c.unified_yaw_recovery=true;
    assert(!parameter_live_compatible(&c,&read));
    assert(parameter_store_save(&c)==ESP_OK && parameter_store_load(&read)==ESP_OK);
    assert(read.unified_yaw_recovery && read.unified_cruise_refine && parameter_equal(&c,&read));
    c.unified_yaw_recheck=true;c.autonomous=true;c.unified_depth_kp=.8f;
    assert(motion_config_valid(&c) && !parameter_live_compatible(&c,&read));
    assert(parameter_store_save(&c)==ESP_ERR_INVALID_ARG);
    cJSON *injected=parameter_encode(&c);
    assert(cJSON_PrintPreallocated(injected,flash,sizeof flash,0));cJSON_Delete(injected);
    assert(parameter_store_load(&read)==ESP_OK && !read.unified_yaw_recheck);
    c.unified_yaw_response_dps=5.99f;assert(!motion_config_valid(&c));
    c.unified_yaw_response_dps=6;c.unified_depth_kp=0;assert(!motion_config_valid(&c));
    cJSON *bad_flag=cJSON_Parse("{\"unified_yaw_disable_eq\":1}");
    assert(!parameter_decode(bad_flag,&read));cJSON_Delete(bad_flag);
    strcpy(flash,"{\"unknown\":true}");assert(parameter_store_load(&read)==ESP_ERR_INVALID_ARG);
    puts("PASS parameter codec identification roundtrip, migration defaults, NVS faults and invalid transaction rejection");
}
