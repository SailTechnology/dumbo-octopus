/* Production JSON/HTTP/dispatcher/service, fake sockets and hardware, real cJSON. */
#include <stdlib.h>
#define depth_snapshot test_servo_depth_snapshot
#define main core_runtime_main
#include "test_servo_group_runtime.c"
#undef main
#undef depth_snapshot
#include "cJSON.h"
typedef struct {size_t content_len,at;const char *body,*query;int status;char response[16384];} httpd_req_t;
typedef struct {const char *uri;int method;esp_err_t (*handler)(httpd_req_t *);} httpd_uri_t;
enum {HTTP_GET,HTTP_POST,HTTPD_400_BAD_REQUEST=400};
static const char *esp_err_to_name(esp_err_t e){return e==ESP_OK?"ESP_OK":"TEST_ERROR";}
static int httpd_req_get_hdr_value_str(httpd_req_t *r,const char *n,char *out,size_t size)
{(void)r;(void)n;snprintf(out,size,"application/json");return ESP_OK;}
static int httpd_req_recv(httpd_req_t *r,char *out,size_t n)
{if(n>19)n=19;memcpy(out,r->body+r->at,n);r->at+=n;return (int)n;}
static size_t httpd_req_get_url_query_len(httpd_req_t *r){return r->query?strlen(r->query):0;}
static int httpd_req_get_url_query_str(httpd_req_t *r,char *out,size_t size){snprintf(out,size,"%s",r->query);return ESP_OK;}
static int httpd_query_key_value(const char *q,const char *k,char *out,size_t size)
{(void)k;const char *v=strchr(q,'=');if(!v)return ESP_FAIL;snprintf(out,size,"%s",v+1);return ESP_OK;}
static int httpd_resp_set_type(httpd_req_t *r,const char *v){(void)r;(void)v;return ESP_OK;}
static int httpd_resp_set_hdr(httpd_req_t *r,const char *k,const char *v){(void)r;(void)k;(void)v;return ESP_OK;}
static int httpd_resp_set_status(httpd_req_t *r,const char *v){r->status=atoi(v);return ESP_OK;}
static int httpd_resp_sendstr(httpd_req_t *r,const char *v){snprintf(r->response,sizeof(r->response),"%s",v);return ESP_OK;}
static int httpd_resp_send_err(httpd_req_t *r,int s,const char *v){r->status=s;return httpd_resp_sendstr(r,v);}
static int httpd_register_uri_handler(httpd_handle_t s,const httpd_uri_t *r){(void)s;(void)r;return ESP_OK;}
uint32_t navigation_board_boot_id(void){return 17;}
void navigation_device_id(char out[13]){memcpy(out,"fixture00001",13);}
void movement_log_audit(const char *s,const cJSON *o,int e){(void)s;(void)o;(void)e;}
void depth_snapshot(depth_snapshot_t *out)
{memset(out,0,sizeof(*out));out->started=out->valid=out->zeroed=true;out->depth_m=1.0f;}
/* Cryptographic SHA256 is supplied by mbedTLS on target. This host substitute
 * only supplies a content fingerprint; no cryptographic qualification claimed. */
static int mbedtls_sha256(const unsigned char *data,size_t n,unsigned char out[32],int is224)
{(void)is224;memset(out,0,32);for(size_t i=0;i<n;i++)out[i%32]=(unsigned char)(out[i%32]*33+data[i]);return 0;}
#define get parameter_field_get
#include "../main/parameter_codec.c"
#undef get
#include "../main/control_codec.c"
#include "../main/control_http.c"
enum {ESP_ERR_NVS_NOT_FOUND=100};
esp_err_t imu_mount_load(void){return ESP_OK;}
cJSON *servo_program_json(void){return cJSON_CreateObject();}
static unsigned uxTaskGetStackHighWaterMark(TaskHandle_t task){(void)task;return 1024;}
#define respond motion_respond
#include "../main/motion_http.c"
#undef respond

static httpd_req_t request(const char *body)
{return (httpd_req_t){.body=body,.content_len=strlen(body),.status=200};}
static void reject(const char *body)
{httpd_req_t req=request(body);control_receipt_t r;assert(control_http_request(&req,"/api/control",&r)!=ESP_OK);all_stopped();}

static void post_water(const char *op,const cJSON *args,unsigned serial)
{
    char *json=cJSON_PrintUnformatted(args);
    char body[2048];
    int n=snprintf(body,sizeof body,"{\"operation\":\"motion.%s\",\"arguments\":%s,"
        "\"control\":{\"device_id\":\"fixture00001\",\"boot_id\":17,\"expected_revision\":0,"
        "\"command_id\":\"%032x\"}}",op,json,serial);
    cJSON_free(json);
    assert(n>0 && (size_t)n<sizeof body);
    httpd_req_t req=request(body);
    control_receipt_t receipt;
    assert(control_http_request(&req,"/api/control",&receipt)==ESP_OK);
    assert(!receipt.duplicate && !strcmp(receipt.phase,"completed"));
}

static uint32_t check_water_report(const char *key,unsigned id,const water_task_t *expected,cJSON *launch)
{
    httpd_req_t req=request("");
    assert(motion_get(&req)==ESP_OK);
    cJSON *status=cJSON_Parse(req.response);
    assert(status && unique_keys(status));
    assert(!strcmp(cJSON_GetObjectItemCaseSensitive(status,"water_maneuver")->valuestring,"r66-maneuver-v1"));
    assert(!strcmp(cJSON_GetObjectItemCaseSensitive(status,"water_fast_stroke")->valuestring,WATER_FAST_ID));
    assert(!strcmp(cJSON_GetObjectItemCaseSensitive(status,"water_allocator")->valuestring,"r66-coord-v1"));
    assert(cJSON_GetObjectItemCaseSensitive(status,"water_task_version")->valueint==3);
    assert(!strcmp(cJSON_GetObjectItemCaseSensitive(status,"water_task_sha256")->valuestring,WATER_TASK_SHA256));
    const cJSON *plan=cJSON_GetObjectItemCaseSensitive(status,key);
    assert(plan && cJSON_GetObjectItemCaseSensitive(plan,"id")->valuedouble==id);
    const cJSON *task=cJSON_GetObjectItemCaseSensitive(plan,"task");
    const cJSON *flag=cJSON_GetObjectItemCaseSensitive(task,"maneuver");
    assert(expected->maneuver?cJSON_IsTrue(flag):!flag);
    flag=cJSON_GetObjectItemCaseSensitive(task,"fast_stroke");
    assert(expected->fast_stroke?cJSON_IsTrue(flag):!flag);
    water_task_t readback;
    assert(decode_water_task(task,&readback,true));
    assert(readback.fast_stroke==expected->fast_stroke);
    assert(readback.stroke_ratio==expected->stroke_ratio && readback.lift_ratio==expected->lift_ratio);
    assert(readback.maneuver==expected->maneuver && readback.log_enabled==expected->log_enabled &&
           readback.ballast_g==expected->ballast_g);
#define CHECK_READBACK(k,lo,hi) assert(readback.k==expected->k);
    WATER_TASK_FIELDS(CHECK_READBACK)
#undef CHECK_READBACK
    uint32_t plan_id;
    assert(integer(plan,"plan_id",&plan_id,UINT32_MAX) && plan_id);
    if(launch){
        uint32_t revision,session;
        assert(integer(plan,"parameter_revision",&revision,UINT32_MAX));
        assert(integer(plan,"prior_session",&session,UINT32_MAX));
        cJSON_AddNumberToObject(launch,"plan_id",plan_id);
        cJSON_AddNumberToObject(launch,"parameter_revision",revision);
        cJSON_AddNumberToObject(launch,"prior_session",session);
    }
    cJSON_Delete(status);
    return plan_id;
}

static void test_water_readback(cJSON *water)
{
    cJSON *task=cJSON_GetObjectItemCaseSensitive(water,"water_task");
    test_depth_override=true;
    test_depth.valid=test_depth.zeroed=true;test_depth.depth_m=1;test_depth.config.rate_hz=10;
    for(unsigned i=0;i<6;i++){
        unsigned id=i<2 || i==4?WATER_DIRECT:WATER_COORD;
        cJSON_ReplaceItemInObjectCaseSensitive(water,"trial_id",cJSON_CreateNumber(id));
        cJSON_DeleteItemFromObjectCaseSensitive(task,"maneuver");
        if(i)cJSON_AddBoolToObject(task,"maneuver",i>=4 || i%2);
        if(i==4){
            cJSON_ReplaceItemInObjectCaseSensitive(task,"log_enabled",cJSON_CreateTrue());
            cJSON_AddBoolToObject(task,"fast_stroke",true);
            cJSON_AddNumberToObject(task,"stroke_ratio",2);
            cJSON_AddNumberToObject(task,"lift_ratio",1.8);
        }
        probe_tick(5);
        water_task_t expected;
        assert(decode_water_task(task,&expected,true) && expected.maneuver==(i>=4 || i%2!=0));
        assert(expected.fast_stroke==(i>=4));
        post_water("water_upload",water,100+2*i);
        all_stopped();
        cJSON *launch=cJSON_CreateObject();
        uint32_t token=check_water_report("water_plan",id,&expected,launch);
        post_water("water_launch",launch,101+2*i);
        cJSON_Delete(launch);
        assert(check_water_report("water",id,&expected,NULL)==token);
        assert(servo_test_stop("fixture")==ESP_OK);
        all_stopped();
    }
    test_depth_override=false;
    puts("PASS water v3 task readback before/after launch: omitted, true, false and coordinated forward");
}

int main(void)
{
    cJSON *trial_args=cJSON_CreateObject();
    assert(trial_args);
    cJSON_AddNumberToObject(trial_args,"trial_id",4);
    motion_config_t trial_config=parameter_defaults();
    cJSON_AddItemToObject(trial_args,"config",parameter_encode(&trial_config));
    control_command_t trial_command={0};
    cJSON *water=cJSON_Parse("{\"trial_id\":13,\"weight_mn\":70,\"parameter_revision\":2,\"prior_session\":3}");
    assert(!decode("/api/motion","pool_trial_start",water,&trial_command));
    cJSON_AddStringToObject(water,"confirm_water",WATER_PROTOCOL);
    assert(!decode("/api/motion","pool_trial_start",water,&trial_command));
    cJSON_AddNumberToObject(water,"wrist",WATER_OPEN);
    assert(!decode("/api/motion","pool_trial_start",water,&trial_command));
    cJSON_AddBoolToObject(water,"clearance_checked",false);
    assert(!decode("/api/motion","pool_trial_start",water,&trial_command));
    cJSON_ReplaceItemInObjectCaseSensitive(water,"clearance_checked",cJSON_CreateTrue());
    assert(!decode("/api/motion","pool_trial_start",water,&trial_command));
    cJSON_AddStringToObject(water,"clearance_sha256","wrong");
    assert(!decode("/api/motion","pool_trial_start",water,&trial_command));
    cJSON_ReplaceItemInObjectCaseSensitive(water,"clearance_sha256",cJSON_CreateString(WATER_CLEARANCE_SHA256));
    cJSON_ReplaceItemInObjectCaseSensitive(water,"confirm_water",cJSON_CreateString("r66_wrist_k2"));
    assert(!decode("/api/motion","pool_trial_start",water,&trial_command));
    cJSON_ReplaceItemInObjectCaseSensitive(water,"confirm_water",cJSON_CreateString("r66_wrist_k3"));
    assert(!decode("/api/motion","pool_trial_start",water,&trial_command));
    cJSON_ReplaceItemInObjectCaseSensitive(water,"confirm_water",cJSON_CreateString(WATER_PROTOCOL));
    assert(!decode("/api/motion","pool_trial_start",water,&trial_command));
    cJSON_AddBoolToObject(water,"w4_extra_um",true);
    assert(!decode("/api/motion","pool_trial_start",water,&trial_command));
    const double limits[]={-1,0,.68,1,520,679.5,680,681};
    for(unsigned i=0;i<sizeof limits/sizeof limits[0];++i){
        cJSON_ReplaceItemInObjectCaseSensitive(water,"w4_extra_um",cJSON_CreateNumber(limits[i]));
        bool valid=limits[i]==1 || limits[i]==520 || limits[i]==680;
        assert(decode("/api/motion","pool_trial_start",water,&trial_command)==valid);
        if(valid)assert(trial_command.args.pool_trial.w4_extra_um==limits[i]);
    }
    cJSON_ReplaceItemInObjectCaseSensitive(water,"w4_extra_um",cJSON_CreateNumber(680));
    cJSON_ReplaceItemInObjectCaseSensitive(water,"confirm_water",cJSON_CreateString("r66_wrist_k4r"));
    assert(!decode("/api/motion","pool_trial_start",water,&trial_command));
    cJSON_ReplaceItemInObjectCaseSensitive(water,"confirm_water",cJSON_CreateString("r66_wrist_k4g"));
    assert(!decode("/api/motion","pool_trial_start",water,&trial_command));
    cJSON_ReplaceItemInObjectCaseSensitive(water,"confirm_water",cJSON_CreateString("r66_wrist_k4"));
    assert(!decode("/api/motion","pool_trial_start",water,&trial_command));
    cJSON_ReplaceItemInObjectCaseSensitive(water,"confirm_water",cJSON_CreateString(WATER_PROTOCOL));
    for(int wrist=0;wrist<=3;wrist++){
        cJSON_ReplaceItemInObjectCaseSensitive(water,"wrist",cJSON_CreateNumber(wrist));
        assert(decode("/api/motion","pool_trial_start",water,&trial_command)==(wrist==2));
    }
    cJSON_ReplaceItemInObjectCaseSensitive(water,"wrist",cJSON_CreateNumber(2));
    cJSON_ReplaceItemInObjectCaseSensitive(water,"trial_id",cJSON_CreateNumber(WATER_DIRECT));
    assert(!decode("/api/motion","pool_trial_start",water,&trial_command));
    cJSON_DeleteItemFromObjectCaseSensitive(water,"clearance_checked");
    assert(decode("/api/motion","pool_trial_start",water,&trial_command));
    assert(trial_command.args.pool_trial.trial_id==15 && trial_command.args.pool_trial.w4_extra_um==680);
    cJSON *task=cJSON_Parse("{\"wait_s\":60,\"run_s\":60,\"min_hz\":0.8,\"start_hz\":1,\"max_hz\":1.25,"
        "\"a_deg\":32,\"b_deg\":40,\"depth_kp\":0.68,\"depth_ki\":0.13,\"depth_kd\":0.95,"
        "\"yaw_kp\":0.054,\"yaw_kd\":0.0233,\"yaw_pct\":90,\"forward_pct\":100}");
    cJSON_AddItemToObject(water,"water_task",task);
    assert(decode("/api/motion","pool_trial_start",water,&trial_command));
    assert(trial_command.args.pool_trial.task.enabled && trial_command.args.pool_trial.task.max_hz==1.25f);
    assert(trial_command.args.pool_trial.task.log_enabled && trial_command.args.pool_trial.task.ballast_g==-1);
    assert(!trial_command.args.pool_trial.task.maneuver);
    cJSON_AddBoolToObject(task,"maneuver",true);
    assert(!decode("/api/motion","pool_trial_start",water,&trial_command));
    cJSON_DeleteItemFromObjectCaseSensitive(task,"maneuver");
    assert(!decode("/api/motion","water_upload",water,&trial_command));
    cJSON_AddBoolToObject(task,"log_enabled",false);
    cJSON_AddNumberToObject(task,"ballast_g",45);
    assert(!decode("/api/motion","water_upload",water,&trial_command));
    cJSON_ReplaceItemInObjectCaseSensitive(water,"clearance_sha256",cJSON_CreateString(WATER_TASK_SHA256));
    for(unsigned id=WATER_HOLD;id<=WATER_COORD;id++){
        cJSON_ReplaceItemInObjectCaseSensitive(water,"trial_id",cJSON_CreateNumber(id));
        cJSON_AddBoolToObject(task,"maneuver",false);
        bool allowed=id==10 || id==11 || id==15 || id==16;
        assert(decode("/api/motion","water_upload",water,&trial_command)==allowed);
        if(allowed)assert(!trial_command.args.pool_trial.task.maneuver);
        cJSON_ReplaceItemInObjectCaseSensitive(task,"maneuver",cJSON_CreateTrue());
        assert(decode("/api/motion","water_upload",water,&trial_command)==(id==15 || id==16));
        cJSON_DeleteItemFromObjectCaseSensitive(task,"maneuver");
    }
    cJSON_ReplaceItemInObjectCaseSensitive(water,"trial_id",cJSON_CreateNumber(WATER_DIRECT));
    const char *bad_flags[]={"1","0","null","\"true\"","[]","{}"};
    for(unsigned i=0;i<sizeof bad_flags/sizeof *bad_flags;i++){
        cJSON_AddItemToObject(task,"maneuver",cJSON_Parse(bad_flags[i]));
        assert(!decode("/api/motion","water_upload",water,&trial_command));
        cJSON_DeleteItemFromObjectCaseSensitive(task,"maneuver");
    }
    cJSON_AddBoolToObject(water,"maneuver",true);
    assert(!decode("/api/motion","water_upload",water,&trial_command));
    cJSON_DeleteItemFromObjectCaseSensitive(water,"maneuver");
    cJSON_AddBoolToObject(task,"maneuver",true);
    cJSON_AddBoolToObject(task,"maneuver",false);
    assert(!unique_keys(water) && !decode("/api/motion","water_upload",water,&trial_command));
    cJSON_DeleteItemFromObjectCaseSensitive(task,"maneuver");
    cJSON_AddBoolToObject(task,"Maneuver",true);
    assert(!decode("/api/motion","water_upload",water,&trial_command));
    cJSON_DeleteItemFromObjectCaseSensitive(task,"Maneuver");
    cJSON_DeleteItemFromObjectCaseSensitive(task,"maneuver");
    cJSON_ReplaceItemInObjectCaseSensitive(task,"a_deg",cJSON_CreateNumber(45));
    assert(decode("/api/motion","water_upload",water,&trial_command));
    cJSON *upload_fixture=cJSON_Duplicate(water,true);
    assert(trial_command.op==CONTROL_WATER_UPLOAD && trial_command.args.pool_trial.task.ballast_g==45 &&
           !trial_command.args.pool_trial.task.log_enabled);
    assert(!decode("/api/motion","pool_trial_start",water,&trial_command));
    assert(!decode("/api/motion","water_launch",water,&trial_command));
    cJSON_ReplaceItemInObjectCaseSensitive(task,"ballast_g",cJSON_CreateNull());
    assert(decode("/api/motion","water_upload",water,&trial_command));
    assert(trial_command.args.pool_trial.task.ballast_g==-1);
    cJSON_ReplaceItemInObjectCaseSensitive(task,"forward_pct",cJSON_CreateNumber(0));
    assert(!decode("/api/motion","water_upload",water,&trial_command));
    cJSON_ReplaceItemInObjectCaseSensitive(water,"trial_id",cJSON_CreateNumber(WATER_COORD));
    assert(decode("/api/motion","water_upload",water,&trial_command));
    cJSON_AddBoolToObject(task,"maneuver",true);
    assert(decode("/api/motion","water_upload",water,&trial_command) && trial_command.args.pool_trial.task.maneuver);
    cJSON_AddBoolToObject(task,"fast_stroke",true);
    cJSON_AddNumberToObject(task,"stroke_ratio",1.5);
    cJSON_AddNumberToObject(task,"lift_ratio",1);
    assert(!decode("/api/motion","water_upload",water,&trial_command));
    cJSON_ReplaceItemInObjectCaseSensitive(task,"log_enabled",cJSON_CreateTrue());
    assert(decode("/api/motion","water_upload",water,&trial_command) && trial_command.args.pool_trial.task.fast_stroke);
    cJSON_ReplaceItemInObjectCaseSensitive(task,"stroke_ratio",cJSON_CreateNumber(2.01));
    assert(!decode("/api/motion","water_upload",water,&trial_command));
    cJSON_ReplaceItemInObjectCaseSensitive(task,"stroke_ratio",cJSON_CreateNumber(2));
    cJSON_ReplaceItemInObjectCaseSensitive(task,"lift_ratio",cJSON_CreateTrue());
    assert(!decode("/api/motion","water_upload",water,&trial_command));
    cJSON_ReplaceItemInObjectCaseSensitive(task,"lift_ratio",cJSON_CreateNumber(1));
    cJSON_ReplaceItemInObjectCaseSensitive(task,"maneuver",cJSON_CreateFalse());
    assert(!decode("/api/motion","water_upload",water,&trial_command));
    cJSON_ReplaceItemInObjectCaseSensitive(task,"maneuver",cJSON_CreateTrue());
    cJSON_ReplaceItemInObjectCaseSensitive(task,"fast_stroke",cJSON_CreateNumber(1));
    assert(!decode("/api/motion","water_upload",water,&trial_command));
    cJSON_ReplaceItemInObjectCaseSensitive(task,"fast_stroke",cJSON_CreateFalse());
    assert(!decode("/api/motion","water_upload",water,&trial_command));
    cJSON_DeleteItemFromObjectCaseSensitive(task,"fast_stroke");
    assert(!decode("/api/motion","water_upload",water,&trial_command));
    cJSON_DeleteItemFromObjectCaseSensitive(task,"stroke_ratio");
    cJSON_DeleteItemFromObjectCaseSensitive(task,"lift_ratio");
    cJSON_AddBoolToObject(water,"fast_stroke",true);
    assert(!decode("/api/motion","water_upload",water,&trial_command));
    cJSON_DeleteItemFromObjectCaseSensitive(water,"fast_stroke");
    assert(!decode("/api/motion","pool_trial_start",water,&trial_command));
    cJSON_ReplaceItemInObjectCaseSensitive(task,"b_deg",cJSON_CreateNumber(36));
    assert(!decode("/api/motion","water_upload",water,&trial_command));
    cJSON_ReplaceItemInObjectCaseSensitive(task,"forward_pct",cJSON_CreateNumber(100));
    assert(decode("/api/motion","water_upload",water,&trial_command));
    assert(trial_command.args.pool_trial.task.maneuver);
    cJSON_DeleteItemFromObjectCaseSensitive(task,"maneuver");
    cJSON_ReplaceItemInObjectCaseSensitive(water,"trial_id",cJSON_CreateNumber(WATER_DIRECT));
    cJSON_ReplaceItemInObjectCaseSensitive(task,"b_deg",cJSON_CreateNumber(40));
    cJSON_DeleteItemFromObjectCaseSensitive(task,"log_enabled");
    cJSON_DeleteItemFromObjectCaseSensitive(task,"ballast_g");
    cJSON_ReplaceItemInObjectCaseSensitive(water,"clearance_sha256",cJSON_CreateString(WATER_CLEARANCE_SHA256));
    assert(!decode("/api/motion","pool_trial_start",water,&trial_command));
    cJSON_ReplaceItemInObjectCaseSensitive(task,"a_deg",cJSON_CreateNumber(32));
    cJSON *launch=cJSON_Parse("{\"plan_id\":5,\"parameter_revision\":4,\"prior_session\":3}");
    assert(decode("/api/motion","water_launch",launch,&trial_command));
    assert(trial_command.op==CONTROL_WATER_LAUNCH && trial_command.args.pool_trial.plan_id==5);
    cJSON_AddBoolToObject(launch,"maneuver",true);
    assert(!decode("/api/motion","water_launch",launch,&trial_command));
    cJSON_DeleteItemFromObjectCaseSensitive(launch,"maneuver");
    cJSON_AddNumberToObject(launch,"plan_id",6);
    assert(!decode("/api/motion","water_launch",launch,&trial_command));
    cJSON_DeleteItemFromObjectCaseSensitive(launch,"plan_id");
    cJSON_AddNumberToObject(launch,"run_s",10);
    assert(!decode("/api/motion","water_launch",launch,&trial_command));
    cJSON_Delete(launch);
    cJSON_AddNumberToObject(task,"unknown",1);
    assert(!decode("/api/motion","pool_trial_start",water,&trial_command));
    cJSON_DeleteItemFromObjectCaseSensitive(task,"unknown");
    cJSON_DeleteItemFromObjectCaseSensitive(task,"max_hz");
    assert(!decode("/api/motion","pool_trial_start",water,&trial_command));
    cJSON_AddNumberToObject(task,"max_hz",1.51);
    assert(!decode("/api/motion","pool_trial_start",water,&trial_command));
    cJSON_DeleteItemFromObjectCaseSensitive(water,"water_task");
    cJSON_ReplaceItemInObjectCaseSensitive(water,"w4_extra_um",cJSON_CreateNumber(520));
    assert(!decode("/api/motion","pool_trial_start",water,&trial_command));
    cJSON_ReplaceItemInObjectCaseSensitive(water,"w4_extra_um",cJSON_CreateNumber(680));
    cJSON_ReplaceItemInObjectCaseSensitive(water,"trial_id",cJSON_CreateNumber(WATER_LOCK));
    cJSON_AddBoolToObject(water,"clearance_checked",true);
    cJSON_AddNumberToObject(water,"wrist",1);
    assert(!decode("/api/motion","pool_trial_start",water,&trial_command));
    cJSON_DeleteItemFromObjectCaseSensitive(water,"wrist");
    assert(!decode("/api/motion","pool_trial_start",water,&trial_command));
    cJSON_DeleteItemFromObjectCaseSensitive(water,"w4_extra_um");
    assert(decode("/api/motion","pool_trial_start",water,&trial_command));
    assert(trial_command.args.pool_trial.w4_extra_um==0);
    assert(trial_command.args.pool_trial.wrist==WATER_FOLDED);
    assert(trial_command.args.pool_trial.trial_id==13 && trial_command.args.pool_trial.session==3);
    cJSON_AddNumberToObject(water,"gain_dps",10);
    assert(!decode("/api/motion","pool_trial_start",water,&trial_command));
    cJSON_DeleteItemFromObjectCaseSensitive(water,"gain_dps");
    for(unsigned id=8;id<=16;id++){
        cJSON_ReplaceItemInObjectCaseSensitive(water,"trial_id",cJSON_CreateNumber(id));
        assert(decode("/api/motion","pool_trial_start",water,&trial_command)==(id>=10 && id<=14));
    }
    cJSON_Delete(water);
    assert(decode("/api/motion","start",trial_args,&trial_command));
    cJSON_AddBoolToObject(trial_args,"maneuver",true);
    assert(!decode("/api/motion","start",trial_args,&trial_command));
    assert(!decode("/api/motion","pool_trial_start",trial_args,&trial_command));
    cJSON_DeleteItemFromObjectCaseSensitive(trial_args,"maneuver");
    cJSON_AddNumberToObject(trial_args,"wrist",WATER_OPEN);
    assert(!decode("/api/motion","start",trial_args,&trial_command));
    assert(!decode("/api/motion","pool_trial_start",trial_args,&trial_command));
    assert(decode("/api/motion","stop",trial_args,&trial_command) && trial_command.op==CONTROL_STOP);
    cJSON_DeleteItemFromObjectCaseSensitive(trial_args,"wrist");
    cJSON_AddNumberToObject(trial_args,"w4_extra_um",520);
    assert(!decode("/api/motion","start",trial_args,&trial_command));
    assert(!decode("/api/motion","pool_trial_start",trial_args,&trial_command));
    cJSON_DeleteItemFromObjectCaseSensitive(trial_args,"w4_extra_um");
    assert(decode("/api/motion","pool_trial_start",trial_args,&trial_command));
    assert(trial_command.args.pool_trial.trial_id==4);
    cJSON_ReplaceItemInObjectCaseSensitive(trial_args,"trial_id",cJSON_CreateNumber(5));
    assert(!decode("/api/motion","pool_trial_start",trial_args,&trial_command));
    cJSON_Delete(trial_args);

    trial_args=cJSON_CreateObject();
    assert(trial_args);
    cJSON_AddNumberToObject(trial_args,"trial_id",3);
    cJSON_AddItemToObject(trial_args,"config",parameter_encode(&trial_config));
    cJSON *trial_forces=cJSON_AddArrayToObject(trial_args,"forward_force_demands_n");
    cJSON_AddItemToArray(trial_forces,cJSON_CreateNumber(0.12));
    cJSON_AddItemToArray(trial_forces,cJSON_CreateNumber(0.27));
    assert(decode("/api/motion","pool_trial_start",trial_args,&trial_command));
    assert(fabsf(trial_command.args.pool_trial.forward_force_n[0]-.12f)<1e-6f);
    assert(fabsf(trial_command.args.pool_trial.forward_force_n[1]-.27f)<1e-6f);
    motion_config_t verified=trial_config;
    const unsigned order[4]={1,0,4,3};
    for(unsigned i=0;i<4;i++){verified.direction[i]=-1;verified.channel[i]=order[i];}
    verified.controller_id=3;verified.stabilize=verified.depth_hold=verified.autonomous=true;
    verified.unified_bench_frame=verified.unified_heading_gate=verified.unified_yaw_disable_dw=true;
    verified.unified_yaw_recovery=verified.unified_yaw_recheck=true;
    verified.unified_yaw_response_dps=12;verified.unified_depth_kp=.8f;
    cJSON_ReplaceItemInObjectCaseSensitive(trial_args,"config",parameter_encode(&verified));
    assert(!decode("/api/motion","start",trial_args,&trial_command));
    assert(!decode("/api/motion","pool_trial_start",trial_args,&trial_command));
    cJSON_AddNumberToObject(trial_args,"confirm_yaw_recheck",1);
    assert(!decode("/api/motion","pool_trial_start",trial_args,&trial_command));
    cJSON_ReplaceItemInObjectCaseSensitive(trial_args,"confirm_yaw_recheck",cJSON_CreateTrue());
    assert(decode("/api/motion","pool_trial_start",trial_args,&trial_command));
    cJSON_ReplaceItemInObjectCaseSensitive(trial_args,"trial_id",cJSON_CreateNumber(4));
    assert(!decode("/api/motion","pool_trial_start",trial_args,&trial_command));
    cJSON_ReplaceItemInObjectCaseSensitive(trial_args,"trial_id",cJSON_CreateNumber(3));
    cJSON_ReplaceItemInObjectCaseSensitive(trial_args,"config",parameter_encode(&trial_config));
    cJSON_DeleteItemFromObjectCaseSensitive(trial_args,"confirm_yaw_recheck");
    cJSON_AddItemToArray(trial_forces,cJSON_CreateNumber(.4));
    assert(!decode("/api/motion","pool_trial_start",trial_args,&trial_command));
    cJSON_DeleteItemFromArray(trial_forces,2);
    cJSON_ReplaceItemInArray(trial_forces,0,cJSON_CreateNumber(.27));
    cJSON_ReplaceItemInArray(trial_forces,1,cJSON_CreateNumber(.12));
    assert(!decode("/api/motion","pool_trial_start",trial_args,&trial_command));
    cJSON_ReplaceItemInObjectCaseSensitive(trial_args,"trial_id",cJSON_CreateNumber(5));
    motion_config_t probe=probe_fixture(verified);
    cJSON_ReplaceItemInObjectCaseSensitive(trial_args,"config",parameter_encode(&probe));
    cJSON_AddStringToObject(trial_args,"confirm_yaw_probe","EQ");
    assert(!decode("/api/motion","pool_trial_start",trial_args,&trial_command));
    cJSON_DeleteItemFromObjectCaseSensitive(trial_args,"forward_force_demands_n");
    assert(decode("/api/motion","pool_trial_start",trial_args,&trial_command));
    assert(!decode("/api/motion","start",trial_args,&trial_command));
    cJSON_ReplaceItemInObjectCaseSensitive(trial_args,"confirm_yaw_probe",cJSON_CreateString("DW"));
    assert(!decode("/api/motion","pool_trial_start",trial_args,&trial_command));
    probe.unified_yaw_disable_dw=false;probe.unified_yaw_disable_eq=true;
    cJSON_ReplaceItemInObjectCaseSensitive(trial_args,"config",parameter_encode(&probe));
    assert(decode("/api/motion","pool_trial_start",trial_args,&trial_command));
    cJSON_AddStringToObject(trial_args,"confirm_probe_window","short_8");
    assert(!decode("/api/motion","pool_trial_start",trial_args,&trial_command));
    cJSON_ReplaceItemInObjectCaseSensitive(trial_args,"trial_id",cJSON_CreateNumber(6));
    assert(decode("/api/motion","pool_trial_start",trial_args,&trial_command));
    cJSON_ReplaceItemInObjectCaseSensitive(trial_args,"trial_id",cJSON_CreateNumber(7));
    assert(!decode("/api/motion","pool_trial_start",trial_args,&trial_command));
    cJSON_ReplaceItemInObjectCaseSensitive(trial_args,"confirm_probe_window",cJSON_CreateString("neutral_6"));
    assert(decode("/api/motion","pool_trial_start",trial_args,&trial_command));
    cJSON_DeleteItemFromObjectCaseSensitive(trial_args,"confirm_probe_window");
    assert(!decode("/api/motion","pool_trial_start",trial_args,&trial_command));
    cJSON_ReplaceItemInObjectCaseSensitive(trial_args,"trial_id",cJSON_CreateNumber(5));
    cJSON_DeleteItemFromObjectCaseSensitive(trial_args,"confirm_yaw_probe");
    assert(!decode("/api/motion","pool_trial_start",trial_args,&trial_command));
    cJSON_Delete(trial_args);

    fresh(0);assert(servo_test_start()==ESP_OK);all_stopped();
    control_snapshot_t snap;control_get(&snap);
    char air[768];
    snprintf(air,sizeof air,"{\"operation\":\"servo.air_direction\",\"arguments\":{\"action\":\"air_direction\",\"servo\":1,\"unloaded\":true,\"expected_revision\":%u,\"parameter_revision\":%u},\"control\":{\"device_id\":\"fixture00001\",\"boot_id\":17,\"expected_revision\":%u,\"command_id\":\"000000000000000000000000000000ab\"}}",s_program.revision,s_motion.parameter_revision,snap.revision);
    httpd_req_t air_post=request(air);
    assert(post(&air_post)==ESP_OK && air_post.status==200 && s_program.air_end_ms);
    assert(s_program.active && s_program.servo==1);
    servo_test_stop("manual");all_stopped();
    air_post=request(air);
    assert(post(&air_post)==ESP_OK && strstr(air_post.response,"\"duplicate\":true"));all_stopped();
    control_get(&snap);
    /* Synchronous set executes once, and an invalid device state keeps revision. */
    httpd_req_t fast=request("{\"operation\":\"servo.set\",\"arguments\":{\"servo\":0,\"pulse_us\":1500},\"control\":{\"device_id\":\"fixture00001\",\"boot_id\":17,\"expected_revision\":0,\"command_id\":\"aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa\"}}");
    assert(post(&fast)==ESP_OK && fast.status==200 && strstr(fast.response,"completed"));
    assert(s_state.enabled && s_state.servo==0);
    servo_test_stop("test");control_get(&snap);
    control_command_t invalid={.op=CONTROL_MOTION_FREQUENCY,.expected_revision=0};
    strcpy(invalid.id,"bbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbb");
    control_receipt_t failed;uint32_t before=snap.revision;
    assert(control_execute(&invalid,&failed)!=ESP_OK);control_get(&snap);assert(snap.revision==before);
    char body[2048];snprintf(body,sizeof(body),"{\"operation\":\"servo.enable\",\"arguments\":{\"servo\":0,\"pulse_us\":1500},\"control\":{\"device_id\":\"fixture00001\",\"boot_id\":17,\"async\":true,\"expected_revision\":%u,\"command_id\":\"00000000000000000000000000000001\"}}",snap.revision);
    httpd_req_t req=request(body);assert(post(&req)==ESP_OK);assert(req.status==202);all_stopped();
    assert(strstr(req.response,"queued"));control_service_step();assert(s_state.enabled);
    req=(httpd_req_t){.query="command_id=00000000000000000000000000000001",.status=200};
    assert(get(&req)==ESP_OK&&req.status==200&&strstr(req.response,"completed"));
    unsigned commands=s_state.accepted_commands;req=request(body);post(&req);
    assert(strstr(req.response,"\"duplicate\":true"));control_service_step();assert(commands==s_state.accepted_commands);
    servo_test_stop("test");all_stopped();
    reject("{\"operation\":\"servo.enable\",\"arguments\":{\"servo\":0,\"pulse_us\":1500}}");
    reject("{\"operation\":\"stop\",\"operation\":\"servo.enable\",\"arguments\":{}}");
    reject("{\"operation\":\"servo.enable\",\"arguments\":{\"servo\":0,\"servo\":1,\"pulse_us\":1500}}");
    reject("{\"operation\":\"servo.enable\",\"arguments\":{\"servo\":true,\"pulse_us\":1500}}");
    reject("{\"operation\":\"servo.enable\",\"arguments\":{\"servo\":0.5,\"pulse_us\":1500}}");
    reject("{\"operation\":\"group.move\",\"arguments\":{\"pulse_us\":[1500]}}");
    reject("{\"operation\":\"sweep.start\",\"arguments\":{\"half_period_s\":1e999}}");
    reject("{\"operation\":\"stop\",\"arguments\":{}} trailing");
    char *boot=strstr(body,"\"boot_id\":17");assert(boot);boot[strlen("\"boot_id\":1")]='8';reject(body);boot[strlen("\"boot_id\":1")]='7';
    char *device=strstr(body,"fixture00001");device[0]='X';reject(body);device[0]='f';
    /* A legacy non-stop cannot bypass the common mailbox. */
    req=request("{\"action\":\"enable\",\"servo\":0,\"pulse_us\":1500}");control_receipt_t r;
    assert(control_http_request(&req,"/api/servo",&r)==ESP_ERR_INVALID_STATE);assert(!strcmp(r.result,"use_async_control"));all_stopped();
    req=request("{\"action\":\"stop\"}");assert(control_http_request(&req,"/api/servo",&r)==ESP_OK);all_stopped();
    failed_stop_channel=2;
    for(unsigned i=0;i<5;i++)duties[i]=100;
    req=request("{\"action\":\"stop\"}");
    assert(control_http_request(&req,"/api/servo",&r)!=ESP_OK);
    assert(!strcmp(r.result,"pwm_stop_unconfirmed"));
    control_get(&snap);assert(snap.pwm_enabled);
    for(unsigned i=0;i<5;i++)assert(duties[i]==(i==2?100:0));
    failed_stop_channel=-1;
    req=request("{\"action\":\"stop\"}");assert(control_http_request(&req,"/api/servo",&r)==ESP_OK);all_stopped();
    req=(httpd_req_t){.query="command_id=ffffffffffffffffffffffffffffffff",.status=200};get(&req);assert(strstr(req.response,"unknown"));
    control_get(&snap);
    for(unsigned hz=50;hz<=100;hz+=50){
        snprintf(body,sizeof(body),"{\"operation\":\"pwm.frequency\",\"arguments\":{\"frequency_hz\":%u},\"control\":{\"device_id\":\"fixture00001\",\"boot_id\":17,\"async\":true,\"expected_revision\":%u,\"command_id\":\"00000000000000000000000000000002\"}}",hz,snap.revision);
        reject(body);assert(timer_frequency==200);all_stopped();
    }
    snprintf(body,sizeof(body),"{\"operation\":\"pwm.frequency\",\"arguments\":{\"frequency_hz\":200},\"control\":{\"device_id\":\"fixture00001\",\"boot_id\":17,\"async\":true,\"expected_revision\":%u,\"command_id\":\"00000000000000000000000000000002\"}}",snap.revision);
    req=request(body);assert(post(&req)==ESP_OK && req.status==202);assert(timer_frequency==200);
    control_service_step();assert(timer_frequency==200 && s_state.pwm_frequency_hz==200);all_stopped();
    req=(httpd_req_t){.query="command_id=00000000000000000000000000000002",.status=200};
    assert(get(&req)==ESP_OK && req.status==200 && strstr(req.response,"completed"));
    snprintf(body,sizeof(body),"{\"operation\":\"pwm.frequency\",\"arguments\":{\"frequency_hz\":75},\"control\":{\"device_id\":\"fixture00001\",\"boot_id\":17,\"async\":true,\"expected_revision\":%u,\"command_id\":\"00000000000000000000000000000003\"}}",snap.revision);
    reject(body);assert(timer_frequency==200);
    /* A PID overlay uses the same guarded mailbox as manual commands. It must
     * expire on the board even when the station never sends another packet. */
    motion_config_t c=motion_defaults();c.frequency_hz=.75f;c.inertial_assist=false;
    for(unsigned i=0;i<4;i++)c.channel[i]=i;
    fresh(100);test_nav.sensor_ready=true;test_nav.samples=10;test_nav.updated_ms=test_now;
    test_nav.attitude_quaternion[0]=1;assert(servo_motion_start(&c)==ESP_OK);
    fresh(20);test_nav.updated_ms=test_now;tick();control_get(&snap);
    snprintf(body,sizeof(body),"{\"operation\":\"motion.pool_frequency\",\"arguments\":{\"session_id\":%u,\"parameter_revision\":%u,\"sample_ms\":%llu,\"frequency_hz\":0.8},\"control\":{\"device_id\":\"fixture00001\",\"boot_id\":17,\"async\":true,\"expected_revision\":%u,\"command_id\":\"00000000000000000000000000000004\"}}",s_motion.session_id,s_motion.parameter_revision,(unsigned long long)test_now,snap.revision);
    req=request(body);assert(post(&req)==ESP_OK && req.status==202);
    control_service_step();assert(s_motion.pool_sample_ms==test_now && s_motion.config.frequency_hz==.75f);
    fresh(20);test_nav.updated_ms=test_now;tick();assert(s_motion.current_frequency_hz==.80f);
    fresh(980);test_nav.updated_ms=test_now;tick();
    assert(s_motion.active && s_motion.pool_expired && s_motion.current_frequency_hz==.75f);
    servo_test_stop("fixture");all_stopped();
    installation_motion_preserve(&trial_config,&verified);
    assert(servo_parameters_apply(&trial_config,s_motion.parameter_revision)==ESP_OK);
    test_water_readback(upload_fixture);
    cJSON_Delete(upload_fixture);
    assert(lock_depth==0);
    puts("PASS production HTTP/JSON: async identity and receipt guards, fixed 200Hz carrier with rejected 50/100/75Hz, bounded pool overlay and board-local fallback without network");
    return 0;
}
