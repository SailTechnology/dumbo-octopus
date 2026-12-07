#include "imu_mount.h"
#include <math.h>
#include <string.h>
#include "nvs.h"
#include "freertos/FreeRTOS.h"

static float s_angles[3];
static bool s_saved;
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static bool valid(const float a[3])
{
    for(unsigned i=0;i<3;i++) if(!isfinite(a[i]) || fabsf(a[i])>360) return false;
    return true;
}
static void publish(const float a[3])
{
    portENTER_CRITICAL(&s_lock);
    memcpy(s_angles,a,sizeof(s_angles)); s_saved=true;
    portEXIT_CRITICAL(&s_lock);
}
void imu_mount_get(float a[3], bool *saved)
{
    portENTER_CRITICAL(&s_lock);
    memcpy(a,s_angles,sizeof(s_angles)); if(saved)*saved=s_saved;
    portEXIT_CRITICAL(&s_lock);
}
esp_err_t imu_mount_load(void)
{
    nvs_handle_t h; esp_err_t e=nvs_open("imu_mount",NVS_READONLY,&h);
    if(e!=ESP_OK)return e;
    float a[3];size_t n=sizeof(a);
    e=nvs_get_blob(h,"angles_v1",a,&n); nvs_close(h);
    if(e==ESP_OK && (n!=sizeof(a) || !valid(a)))return ESP_ERR_INVALID_ARG;
    if(e==ESP_OK)publish(a);
    return e;
}
esp_err_t imu_mount_save(const float a[3])
{
    if(!a || !valid(a))return ESP_ERR_INVALID_ARG;
    nvs_handle_t h;esp_err_t e=nvs_open("imu_mount",NVS_READWRITE,&h);
    if(e!=ESP_OK)return e;
    e=nvs_set_blob(h,"angles_v1",a,sizeof(s_angles));
    if(e==ESP_OK)e=nvs_commit(h);
    float check[3];size_t n=sizeof(check);
    if(e==ESP_OK)e=nvs_get_blob(h,"angles_v1",check,&n);
    nvs_close(h);
    if(e==ESP_OK && (n!=sizeof(check) || memcmp(check,a,sizeof(check))))e=ESP_FAIL;
    if(e==ESP_OK)publish(check);
    return e;
}
