/* Production JSON/HTTP/dispatcher/service, fake sockets and hardware, real cJSON. */
#ifdef NDEBUG
#error "Protocol tests require assertions enabled"
#endif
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
static int httpd_resp_sendstr(httpd_req_t *r,const char *v)
{assert(strlen(v)<sizeof r->response);snprintf(r->response,sizeof(r->response),"%s",v);return ESP_OK;}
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

static size_t max_water_request,max_water_report;

static void post_water(const char *op,const cJSON *args,unsigned serial)
{
    char *json=cJSON_PrintUnformatted(args);
    char body[2048];
    int n=snprintf(body,sizeof body,"{\"operation\":\"motion.%s\",\"arguments\":%s,"
        "\"control\":{\"device_id\":\"fixture00001\",\"boot_id\":17,\"expected_revision\":0,"
        "\"command_id\":\"%032x\"}}",op,json,serial);
    cJSON_free(json);
    assert(n>0 && (size_t)n<sizeof body);
    if((size_t)n>max_water_request)max_water_request=(size_t)n;
    httpd_req_t req=request(body);
    control_receipt_t receipt;
    assert(control_http_request(&req,"/api/control",&receipt)==ESP_OK);
    assert(!receipt.duplicate && !strcmp(receipt.phase,"completed"));
}

static void check_trial_model(const cJSON *water,bool c5)
{
    bool c4=s_pool_trial.water.task.grasp_c4 || s_pool_trial.water.c4_folded;
    const cJSON *map=cJSON_GetObjectItemCaseSensitive(water,"map");
    const cJSON *provider=cJSON_GetObjectItemCaseSensitive(water,"model_provider");
    const cJSON *source=cJSON_GetObjectItemCaseSensitive(water,"model_source");
    assert(cJSON_IsString(map) && !strcmp(map->valuestring,WATER_CONTROLLER_ID));
    assert(cJSON_IsString(provider) && !strcmp(provider->valuestring,WATER_CONTROLLER_ID));
    assert(cJSON_IsString(source) && !strcmp(source->valuestring,c4?WATER_C4_ID:c5?WATER_C5_ID:"sq35-nine-v1"));
    const cJSON *sha=cJSON_GetObjectItemCaseSensitive(water,"model_sha256");
    assert(cJSON_IsString(sha) && !strcmp(sha->valuestring,c4?C4_SHA:c5?C5_SHA:PILOT9_SHA));
    assert(cJSON_IsFalse(cJSON_GetObjectItemCaseSensitive(water,"prior_only")));
}

static uint32_t check_water_report(const char *key,unsigned id,const water_task_t *expected,cJSON *launch)
{
    httpd_req_t req=request("");
    assert(motion_get(&req)==ESP_OK);
    if(strlen(req.response)>max_water_report)max_water_report=strlen(req.response);
    cJSON *status=cJSON_Parse(req.response);
    assert(status && unique_keys(status));
    assert(!strcmp(cJSON_GetObjectItemCaseSensitive(status,"water_maneuver")->valuestring,"r66-maneuver-v1"));
    assert(!strcmp(cJSON_GetObjectItemCaseSensitive(status,"water_fast_stroke")->valuestring,WATER_FAST_ID));
    assert(!strcmp(cJSON_GetObjectItemCaseSensitive(status,"water_wrist_assist")->valuestring,"r66-wrist-v2"));
    assert(!strcmp(cJSON_GetObjectItemCaseSensitive(status,"water_wrist_aggression")->valuestring,"r66-wrist-aggression-v1"));
    assert(!strcmp(cJSON_GetObjectItemCaseSensitive(status,"water_wrist_variable")->valuestring,"r66-wrist-variable-v1"));
    assert(!strcmp(cJSON_GetObjectItemCaseSensitive(status,"water_wrist_grasp")->valuestring,"r66-wrist-grasp-v3"));
    const cJSON *controller=cJSON_GetObjectItemCaseSensitive(status,"water_controller");
    assert(cJSON_IsString(controller) && !strcmp(controller->valuestring,"r66-pilot9-adaptive-v1"));
    assert(!strcmp(cJSON_GetObjectItemCaseSensitive(status,"water_allocator")->valuestring,"r66-coord-v1"));
    assert(cJSON_GetObjectItemCaseSensitive(status,"water_task_version")->valueint==3);
    assert(!strcmp(cJSON_GetObjectItemCaseSensitive(status,"water_task_sha256")->valuestring,WATER_TASK_SHA256));
    const cJSON *plan=cJSON_GetObjectItemCaseSensitive(status,key);
    assert(plan && cJSON_GetObjectItemCaseSensitive(plan,"id")->valuedouble==id);
    if(expected->wrist_grasp)assert(id==16 && cJSON_GetNumberValue(cJSON_GetObjectItemCaseSensitive(plan,"wrist"))==2);
    const cJSON *task=cJSON_GetObjectItemCaseSensitive(plan,"task");
    assert(!cJSON_GetObjectItemCaseSensitive(plan,"water_controller") && !cJSON_GetObjectItemCaseSensitive(task,"water_controller"));
    assert(!strcmp(cJSON_GetObjectItemCaseSensitive(status,"water_grasp_lift")->valuestring,"c4-grasp-v1"));
    if(!launch)check_trial_model(plan,expected->c5 || s_pool_trial.water.c4_folded);
    if(expected->c5){
        assert(!strcmp(cJSON_GetObjectItemCaseSensitive(status,"water_c5")->valuestring,WATER_C5_ID));
        assert(!strcmp(cJSON_GetObjectItemCaseSensitive(status,"water_c5_proof")->valuestring,C5_PROOF));
        assert(!strcmp(cJSON_GetObjectItemCaseSensitive(status,"water_c5_sha256")->valuestring,C5_SHA));
        if(!launch){
            unsigned pulse=expected->wrist_assist && s_motion.active?s_pool_trial.water.wrist_pwm_us:500;
            assert(cJSON_GetNumberValue(cJSON_GetObjectItemCaseSensitive(status,"water_s2_us"))==pulse);
        }
    }
    if(!launch && s_motion.active && s_motion.unified.allocations){
        const cJSON *actual=cJSON_GetObjectItemCaseSensitive(plan,"pilot9_gait");
        assert(cJSON_GetArraySize(actual)==9 && !cJSON_GetObjectItemCaseSensitive(status,"side_warp"));
        assert(!strcmp(cJSON_GetObjectItemCaseSensitive(status,"model_reference_sha256")->valuestring,
                       (expected->grasp_c4 || s_pool_trial.water.c4_folded)?C4_SHA:expected->c5?C5_SHA:PILOT9_SHA));
        assert(!strcmp(cJSON_GetObjectItemCaseSensitive(status,"yaw_controller_id")->valuestring,WATER_CONTROLLER_ID));
        if(expected->c5){
            assert(!strcmp(cJSON_GetObjectItemCaseSensitive(status,"geometry_inventory_sha256")->valuestring,C5_GEOMETRY_SHA256));
            assert(!strcmp(cJSON_GetObjectItemCaseSensitive(status,"motion_source_sha256")->valuestring,C5_MOTION_SHA256));
            assert(!strcmp(cJSON_GetObjectItemCaseSensitive(status,"kinematic_reference_sha256")->valuestring,C5_REFERENCE_SHA256));
        }
        pilot9_gait_t g=pilot9_unpack(s_motion.unified.q);
        float gait[]={g.f,g.a,g.b,g.c,g.d,g.r0,g.rp,g.l0,g.lp};
        for(int k=0;k<9;k++)assert(fabs(cJSON_GetNumberValue(cJSON_GetArrayItem(actual,k))-gait[k])<1.e-5);
    }
    const cJSON *flag=cJSON_GetObjectItemCaseSensitive(task,"maneuver");
    assert(expected->maneuver?cJSON_IsTrue(flag):!flag);
    flag=cJSON_GetObjectItemCaseSensitive(task,"fast_stroke");
    assert(expected->fast_stroke?cJSON_IsTrue(flag):!flag);
    flag=cJSON_GetObjectItemCaseSensitive(task,"wrist_variable");
    assert(expected->wrist_variable && !expected->c5?cJSON_IsTrue(flag):!flag);
    flag=cJSON_GetObjectItemCaseSensitive(task,"wrist_grasp");
    assert(expected->wrist_grasp?cJSON_IsTrue(flag):!flag);
    water_task_t readback;
    assert(decode_water_task(task,&readback,true));
    assert(readback.c5==expected->c5 && readback.c5_beta_pct==expected->c5_beta_pct);
    assert(readback.grasp_c4==expected->grasp_c4 && readback.grasp_beta_pct==expected->grasp_beta_pct);
    assert(readback.stop_at_end==expected->stop_at_end);
    assert(readback.grasp_lead_cm==expected->grasp_lead_cm);
    assert(readback.fast_stroke==expected->fast_stroke);
    assert(readback.stroke_ratio==expected->stroke_ratio && readback.lift_ratio==expected->lift_ratio);
    assert(has_wrist_options(task)==(water_wrist_active(expected) || expected->route_kind));
    assert(readback.route_kind==expected->route_kind);
    for(unsigned j=0;j<4;j++)assert(readback.route_cm[j]==expected->route_cm[j] && readback.route_yaw[j]==expected->route_yaw[j]);
#define CHECK_CONTACT(k,lo,hi,def) assert(readback.k==expected->k);
    GRASP_CONTACT_FIELDS(CHECK_CONTACT)
#undef CHECK_CONTACT
    assert(readback.wrist_grasp==expected->wrist_grasp && readback.grasp_auto_release==expected->grasp_auto_release &&
           readback.grasp_release_cm==expected->grasp_release_cm && readback.grasp_close_ms==expected->grasp_close_ms &&
           readback.grasp_travel_cm==expected->grasp_travel_cm);
    assert(readback.wrist_delay_s==expected->wrist_delay_s);
    assert(readback.w480_delay_set==expected->w480_delay_set);
    assert(readback.wrist_variable==expected->wrist_variable);
    assert(readback.wrist_aggression_set==expected->wrist_aggression_set &&
           readback.wrist_aggression==expected->wrist_aggression);
    assert(readback.wrist_assist==expected->wrist_assist && readback.wrist_reverse==expected->wrist_reverse &&
           readback.wrist_hz==expected->wrist_hz && readback.wrist_close_pct==expected->wrist_close_pct &&
           readback.wrist_hold_pct==expected->wrist_hold_pct && readback.wrist_amp_pct==expected->wrist_amp_pct);
    const cJSON *phase=cJSON_GetObjectItemCaseSensitive(plan,"wrist_phase");
    if(water_wrist_active(expected) && !launch){
        const water_result_t *r=&s_pool_trial.water;
        const char *name=r->wrist_phase && *r->wrist_phase?r->wrist_phase:"ready";
        double v;
        assert(cJSON_IsString(phase) && !strcmp(phase->valuestring,name));
        assert(real(plan,"wrist_strokes",&v) && v==r->wrist_strokes);
        assert(real(plan,"wrist_pwm_us",&v) && v==r->wrist_pwm_us);
        assert(real(plan,"wrist_trim_mn",&v) && v==r->wrist_trim_mn);
    }else{
        assert(!phase && !cJSON_GetObjectItemCaseSensitive(plan,"wrist_strokes") &&
               !cJSON_GetObjectItemCaseSensitive(plan,"wrist_pwm_us") && !cJSON_GetObjectItemCaseSensitive(plan,"wrist_trim_mn"));
    }
    if(expected->wrist_variable && !launch){
        const water_result_t *r=&s_pool_trial.water;
        uint32_t ms;
        double pct;
        assert(integer(plan,"wrist_close_ms",&ms,UINT32_MAX) && ms==r->wrist_close_ms);
        assert(integer(plan,"wrist_cycle_ms",&ms,UINT32_MAX) && ms==r->wrist_cycle_ms);
        assert(real(plan,"wrist_stroke_pct",&pct) && pct==round(10.0*r->wrist_stroke_pct)/10.0);
    }else{
        assert(!cJSON_GetObjectItemCaseSensitive(plan,"wrist_close_ms") &&
               !cJSON_GetObjectItemCaseSensitive(plan,"wrist_cycle_ms") &&
               !cJSON_GetObjectItemCaseSensitive(plan,"wrist_stroke_pct"));
    }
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

static void check_required_wrist_keys(cJSON *water,const char *const *keys,size_t count)
{
    cJSON *task=cJSON_GetObjectItemCaseSensitive(water,"water_task");
    control_command_t cmd;
    water_task_t t;
    cJSON *legacy=cJSON_Parse("{\"operation\":\"motion.heartbeat\",\"arguments\":{\"session_id\":1}}");
    cJSON *args=cJSON_GetObjectItemCaseSensitive(legacy,"arguments");
    assert(control_decode("/api/control",legacy,&cmd));
    for(size_t i=0;i<count;i++){
        const char *k=keys[i];
        cJSON *field=cJSON_DetachItemFromObjectCaseSensitive(task,k);
        assert(field && !decode_water_task(task,&t,true));
        cJSON_AddItemToObject(task,k,cJSON_Duplicate(field,true));
        cJSON_AddItemToObject(task,k,field);
        assert(!unique_keys(water) && !decode_water_task(task,&t,true));
        cJSON_DeleteItemFromObjectCaseSensitive(task,k);
        cJSON_AddItemToObject(args,k,cJSON_Duplicate(field,true));
        assert(!control_decode("/api/control",legacy,&cmd));
        cJSON_DeleteItemFromObjectCaseSensitive(args,k);
    }
    cJSON_AddBoolToObject(legacy,keys[0],true);
    assert(!control_decode("/api/control",legacy,&cmd));
    cJSON_Delete(legacy);
}

static void reject_task_field(cJSON *task,const char *key,const char *json)
{
    water_task_t t;
    cJSON *saved=cJSON_DetachItemFromObjectCaseSensitive(task,key);
    cJSON_AddItemToObject(task,key,cJSON_Parse(json));
    assert(!decode_water_task(task,&t,true));
    cJSON_DeleteItemFromObjectCaseSensitive(task,key);
    if(saved)cJSON_AddItemToObject(task,key,saved);
}

static void test_wrist_options(cJSON *water)
{
    cJSON *task=cJSON_GetObjectItemCaseSensitive(water,"water_task");
    control_command_t cmd;
    assert(decode("/api/motion","water_upload",water,&cmd));
    water_task_t t=cmd.args.pool_trial.task;
    assert(t.wrist_assist && !t.wrist_reverse && !t.log_enabled && t.wrist_hz==1 &&
           t.wrist_close_pct==20 && t.wrist_hold_pct==9 && t.wrist_amp_pct==85);
    const char *keys[]={"wrist_assist","wrist_hz","wrist_close_pct","wrist_hold_pct","wrist_amp_pct","wrist_reverse"};
    check_required_wrist_keys(water,keys,sizeof keys/sizeof *keys);
    cJSON_AddBoolToObject(water,"wrist_variable",true);
    assert(!decode("/api/motion","water_upload",water,&cmd));
    cJSON_DeleteItemFromObjectCaseSensitive(water,"wrist_variable");
    cJSON_AddBoolToObject(task,"wrist_variable",true);
    cJSON_AddBoolToObject(task,"wrist_variable",true);
    assert(!unique_keys(water) && !decode_water_task(task,&t,true));
    cJSON_DeleteItemFromObjectCaseSensitive(task,"wrist_variable");
    cJSON_DeleteItemFromObjectCaseSensitive(task,"wrist_variable");
    const struct {const char *key,*json;} bad[]={
        {"forward_pct","1e-50"},{"b_deg","39.999999"},
        {"wrist_grasp","true"},{"grasp_auto_release","false"},
        {"wrist_assist","false"},{"wrist_assist","1"},{"wrist_reverse","0"},{"wrist_reverse","null"},
        {"wrist_variable","false"},{"wrist_variable","1"},{"wrist_variable","0"},{"wrist_variable","null"},
        {"wrist_variable","\"true\""},{"wrist_variable","[]"},{"wrist_variable","{}"},
        {"wrist_hz","\"1\""},{"wrist_hz","0.19"},{"wrist_hz","1.51"},{"wrist_hz","1.001"},{"wrist_hz","1.00000001"},
        {"wrist_close_pct","9"},{"wrist_close_pct","71"},{"wrist_close_pct","20.0000001"},
        {"wrist_hold_pct","-1"},{"wrist_hold_pct","31"},{"wrist_hold_pct","0.5"},
        {"wrist_amp_pct","0"},{"wrist_amp_pct","101"},{"wrist_amp_pct","85.5"},{"wrist_amp_pct","true"}
    };
    for(unsigned i=0;i<sizeof bad/sizeof *bad;i++)reject_task_field(task,bad[i].key,bad[i].json);
    for(unsigned i=20;i<=150;i++){
        cJSON_ReplaceItemInObjectCaseSensitive(task,"wrist_hz",cJSON_CreateNumber(i/100.));
        assert(decode_water_task(task,&t,true) && t.wrist_hz==i/100.f);
        cJSON *report=cJSON_CreateObject();
        report_task(report,&t);
        double hz;
        assert(real(cJSON_GetObjectItemCaseSensitive(report,"task"),"wrist_hz",&hz) && hz==i/100.);
        cJSON_Delete(report);
    }
    cJSON_ReplaceItemInObjectCaseSensitive(task,"wrist_hz",cJSON_CreateNumber(1));
    t.wrist_close_pct=10;t.wrist_hold_pct=0;t.wrist_amp_pct=1;
    assert(water_task_valid(&t));
    t.wrist_close_pct=60;t.wrist_hold_pct=30;t.wrist_amp_pct=100;
    assert(water_task_valid(&t));
    t.wrist_close_pct=61;assert(!water_task_valid(&t));
    t.wrist_close_pct=60;t.wrist_hold_pct=5.5f;assert(!water_task_valid(&t));
    t.wrist_hold_pct=30;t.wrist_hz=1.325f;assert(!water_task_valid(&t));
    t.wrist_hz=NAN;assert(!water_task_valid(&t));
    t.wrist_hz=1;t.maneuver=true;assert(!water_task_valid(&t));
    t.maneuver=false;t.wrist_assist=false;assert(!water_task_valid(&t));
    cJSON_AddBoolToObject(task,"maneuver",false);
    assert(!decode_water_task(task,&t,true));
    cJSON_ReplaceItemInObjectCaseSensitive(task,"maneuver",cJSON_CreateTrue());
    assert(!decode_water_task(task,&t,true));
    cJSON_DeleteItemFromObjectCaseSensitive(task,"maneuver");
    cJSON_ReplaceItemInObjectCaseSensitive(task,"forward_pct",cJSON_CreateNumber(100));
    assert(!decode("/api/motion","water_upload",water,&cmd));
    cJSON_ReplaceItemInObjectCaseSensitive(water,"trial_id",cJSON_CreateNumber(WATER_DIRECT));
    assert(!decode("/api/motion","water_upload",water,&cmd));
    cJSON_ReplaceItemInObjectCaseSensitive(water,"trial_id",cJSON_CreateNumber(WATER_COORD));
    cJSON_ReplaceItemInObjectCaseSensitive(task,"forward_pct",cJSON_CreateNumber(0));
    cJSON_ReplaceItemInObjectCaseSensitive(task,"b_deg",cJSON_CreateNumber(39));
    assert(!decode("/api/motion","water_upload",water,&cmd));
    cJSON_ReplaceItemInObjectCaseSensitive(task,"b_deg",cJSON_CreateNumber(40));
    cJSON_ReplaceItemInObjectCaseSensitive(water,"wrist",cJSON_CreateNumber(WATER_FOLDED));
    cJSON_DeleteItemFromObjectCaseSensitive(water,"w4_extra_um");
    assert(!decode("/api/motion","water_upload",water,&cmd));
    cJSON_ReplaceItemInObjectCaseSensitive(water,"wrist",cJSON_CreateNumber(WATER_OPEN));
    cJSON_AddNumberToObject(water,"w4_extra_um",680);
    assert(decode("/api/motion","water_upload",water,&cmd));
    cJSON *direct=cJSON_Duplicate(task,true);
    cJSON_DeleteItemFromObjectCaseSensitive(direct,"ballast_g");
    cJSON_DeleteItemFromObjectCaseSensitive(direct,"log_enabled");
    assert(!decode_water_task(direct,&t,false));
    cJSON_Delete(direct);
}

static uint32_t upload_and_launch(const cJSON *water,unsigned id,const water_task_t *expected,unsigned serial)
{
    probe_tick(5);
    post_water("water_upload",water,serial);
    all_stopped();
    cJSON *launch=cJSON_CreateObject();
    uint32_t token=check_water_report("water_plan",id,expected,launch);
    if(water_wrist_active(expected)){
        control_command_t cmd;
        cJSON_AddBoolToObject(launch,"wrist_reverse",!expected->wrist_reverse);
        assert(!decode("/api/motion","water_launch",launch,&cmd));
        cJSON_DeleteItemFromObjectCaseSensitive(launch,"wrist_reverse");
        cJSON_AddNumberToObject(launch,"wrist_aggression",75);
        assert(!decode("/api/motion","water_launch",launch,&cmd));
        cJSON_DeleteItemFromObjectCaseSensitive(launch,"wrist_aggression");
        cJSON_AddBoolToObject(launch,"wrist_variable",true);
        assert(!decode("/api/motion","water_launch",launch,&cmd));
        cJSON_DeleteItemFromObjectCaseSensitive(launch,"wrist_variable");
        cJSON_AddBoolToObject(launch,"grasp_auto_release",!expected->grasp_auto_release);
        assert(!decode("/api/motion","water_launch",launch,&cmd));
        cJSON_DeleteItemFromObjectCaseSensitive(launch,"grasp_auto_release");
    }
    post_water("water_launch",launch,serial+1);
    cJSON_Delete(launch);
    assert(check_water_report("water",id,expected,NULL)==token);
    return token;
}

static void test_wrist_readback(const cJSON *legacy)
{
    cJSON *water=cJSON_Duplicate(legacy,true);
    cJSON *task=cJSON_GetObjectItemCaseSensitive(water,"water_task");
    cJSON_ReplaceItemInObjectCaseSensitive(water,"trial_id",cJSON_CreateNumber(WATER_COORD));
    cJSON_ReplaceItemInObjectCaseSensitive(task,"forward_pct",cJSON_CreateNumber(0));
    water_task_t expected;
    assert(decode_water_task(task,&expected,true));
    expected.wrist_variable=true;
    assert(!water_task_valid(&expected));
    cJSON_AddBoolToObject(task,"wrist_variable",true);
    assert(!decode_water_task(task,&expected,true));
    cJSON_DeleteItemFromObjectCaseSensitive(task,"wrist_variable");
    cJSON_AddBoolToObject(task,"wrist_assist",true);
    cJSON_AddNumberToObject(task,"wrist_hz",1);
    cJSON_AddNumberToObject(task,"wrist_close_pct",20);
    cJSON_AddNumberToObject(task,"wrist_hold_pct",9);
    cJSON_AddNumberToObject(task,"wrist_amp_pct",85);
    cJSON_AddBoolToObject(task,"wrist_reverse",false);
    assert(!decode_water_task(task,&expected,true));
    const double seconds[]={0,-1,1.5,16,1,15};
    for(unsigned j=0;j<sizeof seconds/sizeof *seconds;j++){
        cJSON_AddNumberToObject(task,"wrist_delay_s",seconds[j]);
        assert(decode_water_task(task,&expected,true)==(j>=4));
        if(j>=4)assert(expected.wrist_delay_s==seconds[j]);
        cJSON_DeleteItemFromObjectCaseSensitive(task,"wrist_delay_s");
    }
    cJSON_AddNumberToObject(task,"wrist_delay_s",1);
    test_wrist_options(water);
    const double levels[]={-1,100.01,101,12.5,0,50,100};
    for(unsigned j=0;j<sizeof levels/sizeof *levels;j++){
        cJSON_AddNumberToObject(task,"wrist_aggression",levels[j]);
        assert(decode_water_task(task,&expected,true)==(j>=4));
        if(j>=4)assert(expected.wrist_aggression_set && expected.wrist_aggression==levels[j]);
        cJSON_DeleteItemFromObjectCaseSensitive(task,"wrist_aggression");
    }
    cJSON_AddBoolToObject(task,"wrist_aggression",false);
    assert(!decode_water_task(task,&expected,true));
    cJSON_DeleteItemFromObjectCaseSensitive(task,"wrist_aggression");
    for(unsigned i=0;i<4;i++){
        bool variable=i%2!=0, tuned=i>=2;
        if(variable)cJSON_AddBoolToObject(task,"wrist_variable",true);
        if(i==2){
            cJSON_ReplaceItemInObjectCaseSensitive(task,"log_enabled",cJSON_CreateTrue());
            cJSON_ReplaceItemInObjectCaseSensitive(task,"wrist_reverse",cJSON_CreateTrue());
            cJSON_ReplaceItemInObjectCaseSensitive(task,"wrist_hz",cJSON_CreateNumber(1.23));
            cJSON_ReplaceItemInObjectCaseSensitive(task,"wrist_close_pct",cJSON_CreateNumber(70));
            cJSON_ReplaceItemInObjectCaseSensitive(task,"wrist_hold_pct",cJSON_CreateNumber(20));
            cJSON_ReplaceItemInObjectCaseSensitive(task,"wrist_amp_pct",cJSON_CreateNumber(100));
            cJSON_AddNumberToObject(task,"wrist_aggression",0);
            cJSON_ReplaceItemInObjectCaseSensitive(task,"wrist_delay_s",cJSON_CreateNumber(15));
        }
        assert(decode_water_task(task,&expected,true));
        assert(expected.wrist_assist && expected.wrist_reverse==tuned && expected.log_enabled==tuned);
        assert(wrist_pulse_us(&expected,0)==(tuned?2500:500) && wrist_pulse_us(&expected,1)==(tuned?500:2500));
        assert(expected.wrist_variable==variable && expected.wrist_aggression_set==tuned);
        uint32_t token=upload_and_launch(water,WATER_COORD,&expected,120+2*i);
        if(variable)assert(!s_pool_trial.water.wrist_close_ms && !s_pool_trial.water.wrist_cycle_ms &&
                           s_pool_trial.water.wrist_stroke_pct==0);
        /* Inject published controller snapshots, not a simulated actuator trajectory. */
        const char *phases[]={NULL,"","ready","delay","prepare","close","hold","open","recover"};
        for(unsigned j=0;j<sizeof phases/sizeof *phases;j++){
            s_pool_trial.water.wrist_phase=phases[j];
            s_pool_trial.water.wrist_strokes=100+j;
            s_pool_trial.water.wrist_pwm_us=tuned?2500:500;
            s_pool_trial.water.wrist_trim_mn=12.75f;
            s_pool_trial.water.wrist_close_ms=tuned?569:287;
            s_pool_trial.water.wrist_cycle_ms=tuned?813:1087;
            s_pool_trial.water.wrist_stroke_pct=tuned?87.21f:63.37f;
            publish();
            assert(check_water_report("water",WATER_COORD,&expected,NULL)==token);
        }
        assert(servo_test_stop("fixture")==ESP_OK);
        all_stopped();
        if(variable)cJSON_DeleteItemFromObjectCaseSensitive(task,"wrist_variable");
    }
    cJSON_Delete(water);
    assert(decode_water_task(cJSON_GetObjectItemCaseSensitive(legacy,"water_task"),&expected,true));
    assert(!expected.wrist_assist && !expected.wrist_variable && !expected.wrist_reverse && expected.wrist_hz==0 &&
           expected.wrist_close_pct==0 && expected.wrist_hold_pct==0 && expected.wrist_amp_pct==0);
}

static void test_grasp_options(cJSON *water)
{
    cJSON *task=cJSON_GetObjectItemCaseSensitive(water,"water_task");
    const char *keys[]={"wrist_grasp","wrist_reverse","grasp_release_cm","grasp_close_ms","grasp_travel_cm","grasp_auto_release"};
    check_required_wrist_keys(water,keys,sizeof keys/sizeof *keys);
    const struct {const char *key,*json;} bad[]={
        {"wrist_grasp","false"},{"wrist_grasp","1"},{"wrist_grasp","null"},
        {"wrist_reverse","true"},{"wrist_delay_s","1"},{"wrist_reverse","1"},{"grasp_auto_release","0"},{"grasp_auto_release","\"false\""},
        {"grasp_stop_mm_s","16"},{"grasp_break_mm_s","4"},{"grasp_drift_mm","6"},
        {"grasp_dwell_ms","99"},{"grasp_dwell_ms","600.5"},{"grasp_band_mm","0"},
        {"grasp_recent_ms","5001"},{"grasp_min_cm","31"},{"grasp_margin_cm","0"},
        {"grasp_release_cm","9"},{"grasp_release_cm","101"},{"grasp_release_cm","20.5"},
        {"grasp_close_ms","999"},{"grasp_close_ms","6001"},{"grasp_close_ms","2000.001"},
        {"grasp_travel_cm","9"},{"grasp_travel_cm","201"},{"grasp_travel_cm","80.5"},
        {"forward_pct","1"},{"forward_pct","1e-50"},{"b_deg","39"},{"b_deg","39.999999"},
        {"wrist_assist","true"},{"wrist_variable","true"},{"wrist_aggression","0"},{"wrist_hz","1"},
        {"wrist_close_pct","20"},{"wrist_hold_pct","0"},{"wrist_amp_pct","85"},
        {"maneuver","false"},{"maneuver","true"},{"fast_stroke","true"}
    };
    for(unsigned i=0;i<sizeof bad/sizeof *bad;i++)reject_task_field(task,bad[i].key,bad[i].json);
    control_command_t cmd;
    cJSON_ReplaceItemInObjectCaseSensitive(water,"trial_id",cJSON_CreateNumber(WATER_DIRECT));
    assert(!decode("/api/motion","water_upload",water,&cmd));
    cJSON_ReplaceItemInObjectCaseSensitive(water,"trial_id",cJSON_CreateNumber(WATER_COORD));
    cJSON_ReplaceItemInObjectCaseSensitive(water,"wrist",cJSON_CreateNumber(WATER_FOLDED));
    cJSON_DeleteItemFromObjectCaseSensitive(water,"w4_extra_um");
    assert(!decode("/api/motion","water_upload",water,&cmd));
    cJSON_ReplaceItemInObjectCaseSensitive(water,"wrist",cJSON_CreateNumber(WATER_OPEN));
    cJSON_AddNumberToObject(water,"w4_extra_um",680);
    assert(decode("/api/motion","water_upload",water,&cmd));
    assert(!decode("/api/motion","pool_trial_start",water,&cmd));
}

static void test_grasp_readback(const cJSON *legacy)
{
    const struct {unsigned release_cm,close_ms,travel_cm;bool automatic;} cases[]={
        {20,1200,80,false},{10,1000,10,true},{100,6000,200,true}
    };
    /* Published snapshots only: these are commands, not proof of contact or capture. */
    const struct {const char *phase;unsigned strokes,pwm;} reports[]={
        {"seek",0,500},{"touch",0,500},{"grasp",0,1500},{"secure",1,2500},{"lift",1,2500},
        {"arrived",1,2500},{"release",1,1500},{"done",1,500},{"missed",0,500}
    };
    for(unsigned i=0;i<sizeof cases/sizeof *cases;i++){
        cJSON *water=cJSON_Duplicate(legacy,true);
        cJSON *task=cJSON_GetObjectItemCaseSensitive(water,"water_task");
        cJSON_ReplaceItemInObjectCaseSensitive(water,"trial_id",cJSON_CreateNumber(WATER_COORD));
        cJSON_ReplaceItemInObjectCaseSensitive(task,"forward_pct",cJSON_CreateNumber(0));
        cJSON_ReplaceItemInObjectCaseSensitive(task,"wait_s",cJSON_CreateNumber(20));
        cJSON_ReplaceItemInObjectCaseSensitive(task,"min_hz",cJSON_CreateNumber(.2));
        cJSON_ReplaceItemInObjectCaseSensitive(task,"a_deg",cJSON_CreateNumber(42));
        cJSON_AddBoolToObject(task,"wrist_grasp",true);
#define ADD_CONTACT(k,lo,hi,def) cJSON_AddNumberToObject(task,#k,def);
        GRASP_CONTACT_FIELDS(ADD_CONTACT)
#undef ADD_CONTACT
        if(i==1)cJSON_ReplaceItemInObjectCaseSensitive(task,"grasp_dwell_ms",cJSON_CreateNumber(1250));
        cJSON_AddBoolToObject(task,"wrist_reverse",false);
        cJSON_AddNumberToObject(task,"grasp_release_cm",cases[i].release_cm);
        cJSON_AddNumberToObject(task,"grasp_close_ms",cases[i].close_ms);
        cJSON_AddNumberToObject(task,"grasp_travel_cm",cases[i].travel_cm);
        cJSON_AddBoolToObject(task,"grasp_auto_release",cases[i].automatic);
        if(!i){test_grasp_options(water);reject_task_field(task,"grasp_lead_cm","5");}
        if(i==1){
            reject_task_field(task,"grasp_lead_cm","6");
            reject_task_field(task,"grasp_lead_cm","0.5");
            cJSON_AddNumberToObject(task,"grasp_lead_cm",5);
        }
        if(i==1){
            cJSON_ReplaceItemInObjectCaseSensitive(task,"log_enabled",cJSON_CreateTrue());
            cJSON_ReplaceItemInObjectCaseSensitive(water,"parameter_revision",cJSON_CreateNumber(s_motion.parameter_revision));
            cJSON_ReplaceItemInObjectCaseSensitive(water,"prior_session",cJSON_CreateNumber(s_motion.session_id));
            cJSON_ReplaceItemInObjectCaseSensitive(task,"max_hz",cJSON_CreateNumber(1.5));
            cJSON_AddNumberToObject(task,"grasp_c4_beta_pct",50);
            cJSON_AddStringToObject(water,"c4_sha256",C4_SHA);
        }
        water_task_t expected;
        assert(decode_water_task(task,&expected,true));
        assert(expected.wrist_grasp && !expected.wrist_reverse && !expected.wrist_assist && !expected.wrist_variable &&
               !expected.wrist_aggression_set && expected.grasp_auto_release==cases[i].automatic &&
               expected.grasp_release_cm==cases[i].release_cm && expected.grasp_close_ms==cases[i].close_ms &&
               expected.grasp_travel_cm==cases[i].travel_cm);
        assert(wrist_pulse_us(&expected,0)==500 && wrist_pulse_us(&expected,1)==2500);
        uint32_t token=upload_and_launch(water,WATER_COORD,&expected,130+2*i);
        for(unsigned j=0;j<sizeof reports/sizeof *reports;j++){
            if(!expected.grasp_auto_release && (!strcmp(reports[j].phase,"release") || !strcmp(reports[j].phase,"done")))continue;
            s_pool_trial.water.c4_folded=expected.grasp_c4 &&
                reports[j].pwm!=500;
            s_pool_trial.water.wrist_phase=reports[j].phase;
            s_pool_trial.water.wrist_strokes=reports[j].strokes;
            s_pool_trial.water.wrist_pwm_us=reports[j].pwm;
            s_pool_trial.water.wrist_trim_mn=13.25f;
            publish();
            assert(check_water_report("water",WATER_COORD,&expected,NULL)==token);
        }
        assert(servo_test_stop("fixture")==ESP_OK);
        all_stopped();
        cJSON_Delete(water);
    }
}

static void test_trial_frequencies(const cJSON *legacy)
{
    cJSON *water=cJSON_Duplicate(legacy,true);
    cJSON *task=cJSON_GetObjectItemCaseSensitive(water,"water_task");
    cJSON_ReplaceItemInObjectCaseSensitive(task,"a_deg",cJSON_CreateNumber(32));
    cJSON_ReplaceItemInObjectCaseSensitive(task,"start_hz",cJSON_CreateNumber(.8));
    cJSON_ReplaceItemInObjectCaseSensitive(task,"max_hz",cJSON_CreateNumber(.8));
    cJSON_ReplaceItemInObjectCaseSensitive(task,"min_hz",cJSON_CreateNumber(.2));
    reject_task_field(task,"min_hz","0.19");
    reject_task_field(task,"start_hz","0.79");
    reject_task_field(task,"max_hz","0.79");
    reject_task_field(task,"water_controller","\"r66-pilot9-adaptive-v1\"");
    const unsigned ids[]={WATER_HOLD,WATER_FORWARD,WATER_DIRECT,WATER_COORD};
    const double floors[]={.2,.8};
    for(unsigned i=0;i<sizeof ids/sizeof *ids;i++){
        cJSON_ReplaceItemInObjectCaseSensitive(water,"trial_id",cJSON_CreateNumber(ids[i]));
        for(unsigned j=0;j<sizeof floors/sizeof *floors;j++){
            cJSON_ReplaceItemInObjectCaseSensitive(task,"min_hz",cJSON_CreateNumber(floors[j]));
            water_task_t expected;
            assert(decode_water_task(task,&expected,true) && expected.min_hz==(float)floors[j]);
            assert(expected.start_hz==.8f && expected.max_hz==.8f);
            uint32_t token=upload_and_launch(water,ids[i],&expected,140+4*i+2*j);
            probe_tick((unsigned)(expected.wait_s*1000));
            for(int k=0;k<40;k++)probe_tick(5);
            assert(s_motion.active && s_motion.unified.allocations>0);
            assert(check_water_report("water",ids[i],&expected,NULL)==token);
            assert(servo_test_stop("fixture")==ESP_OK);
            all_stopped();
        }
    }
    cJSON_Delete(water);
}

static void test_unplanned_water_reports(void)
{
    water_result_t saved=s_pool_trial.water;
    for(unsigned id=WATER_HOLD;id<=WATER_COORD;id++){
        s_pool_trial.water=(water_result_t){.id=id,.wrist=WATER_OPEN,.network=water_trial(id)};
        publish();
        httpd_req_t req=request("");
        assert(motion_get(&req)==ESP_OK);
        cJSON *status=cJSON_Parse(req.response);
        const cJSON *water=cJSON_GetObjectItemCaseSensitive(status,"water");
        assert(cJSON_GetNumberValue(cJSON_GetObjectItemCaseSensitive(water,"id"))==id);
        if(id>=WATER_PAIR && id<=WATER_ZERO){
            const cJSON *map=cJSON_GetObjectItemCaseSensitive(water,"map");
            assert(cJSON_IsString(map) && !strcmp(map->valuestring,R66_CFD_ID));
            assert(cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(water,"prior_only")));
            assert(!cJSON_GetObjectItemCaseSensitive(water,"model_provider") &&
                   !cJSON_GetObjectItemCaseSensitive(water,"model_source") &&
                   !cJSON_GetObjectItemCaseSensitive(water,"model_support"));
        }else check_trial_model(water,false);
        cJSON_Delete(status);
    }
    s_pool_trial.water=saved;
    publish();
}

static void test_c5_readback(const cJSON *legacy)
{
    cJSON *water=cJSON_Duplicate(legacy,true);
    cJSON *task=cJSON_GetObjectItemCaseSensitive(water,"water_task");
    cJSON_ReplaceItemInObjectCaseSensitive(water,"trial_id",cJSON_CreateNumber(WATER_COORD));
    cJSON_ReplaceItemInObjectCaseSensitive(task,"log_enabled",cJSON_CreateTrue());
    cJSON_ReplaceItemInObjectCaseSensitive(task,"a_deg",cJSON_CreateNumber(54.9));
    cJSON_ReplaceItemInObjectCaseSensitive(task,"b_deg",cJSON_CreateNumber(54.9));
    cJSON_AddNumberToObject(task,"c5_beta_pct",0);
    control_command_t cmd;
    assert(!decode("/api/motion","water_upload",water,&cmd));
    cJSON_ReplaceItemInObjectCaseSensitive(water,"clearance_sha256",cJSON_CreateString(C5_PROOF));
    assert(!decode("/api/motion","water_upload",water,&cmd));
    cJSON_DeleteItemFromObjectCaseSensitive(task,"c5_beta_pct");
    cJSON_AddNumberToObject(task,"w480_beta_pct",0);
    reject_task_field(task,"c5_up_mn","480");
    reject_task_field(task,"a_deg","54.900001");
    reject_task_field(task,"b_deg","55");
    reject_task_field(task,"w480_beta_pct","101");
    reject_task_field(task,"w480_beta_pct","0.5");
    reject_task_field(task,"log_enabled","false");
    reject_task_field(task,"maneuver","false");
    for(int beta=0;beta<=100;beta+=50){
        cJSON_ReplaceItemInObjectCaseSensitive(water,"parameter_revision",cJSON_CreateNumber(s_motion.parameter_revision));
        cJSON_ReplaceItemInObjectCaseSensitive(water,"prior_session",cJSON_CreateNumber(s_motion.session_id));
        cJSON_ReplaceItemInObjectCaseSensitive(task,"w480_beta_pct",cJSON_CreateNumber(beta));
        assert(decode("/api/motion","water_upload",water,&cmd));
        water_task_t expected=cmd.args.pool_trial.task;
        assert(expected.c5 && expected.c5_beta_pct==beta);
        uint32_t token=upload_and_launch(water,WATER_COORD,&expected,300+beta);
        probe_tick((unsigned)(expected.wait_s*1000));
        for(int k=0;k<200;k++){
            probe_tick(5);
            assert(s_motion.active && s_group.pulse_us[2]==500);
        }
        assert(check_water_report("water",WATER_COORD,&expected,NULL)==token);
        assert(servo_test_stop("fixture")==ESP_OK);
        all_stopped();
    }
    cJSON_ReplaceItemInObjectCaseSensitive(task,"forward_pct",cJSON_CreateNumber(0));
    cJSON_ReplaceItemInObjectCaseSensitive(task,"run_s",cJSON_CreateNumber(7));
    cJSON_ReplaceItemInObjectCaseSensitive(task,"depth_kp",cJSON_CreateNumber(1.8));
    cJSON_ReplaceItemInObjectCaseSensitive(task,"depth_ki",cJSON_CreateNumber(.04));
    cJSON_ReplaceItemInObjectCaseSensitive(task,"depth_kd",cJSON_CreateNumber(4));
    reject_task_field(task,"w480_delay_s","5");
    cJSON_AddNumberToObject(task,"w480_wrist_hz",1);
    for(const char **bad=(const char *[]){"0","16","2.5","true","null",NULL}; *bad; ++bad)
        reject_task_field(task,"w480_delay_s",*bad);
    assert(!decode("/api/motion","water_upload",water,&cmd));
    cJSON_AddStringToObject(water,"c4_sha256",C4_SHA);
    reject_task_field(task,"w480_wrist_hz","1.01");
    reject_task_field(task,"w480_wrist_hz","0.353");
    reject_task_field(task,"forward_pct","1");
    reject_task_field(task,"wrist_amp_pct","80");
    reject_task_field(task,"stop_at_end","1");
    reject_task_field(task,"stop_at_end","false");
    for(unsigned n=0;n<4;n++){
        bool guard=n&1,timed=n&2;
        s_group.protection.enabled=guard;
        if(n==2)cJSON_AddTrueToObject(task,"stop_at_end");
        cJSON_ReplaceItemInObjectCaseSensitive(water,"parameter_revision",cJSON_CreateNumber(s_motion.parameter_revision));
        cJSON_ReplaceItemInObjectCaseSensitive(water,"prior_session",cJSON_CreateNumber(s_motion.session_id));
        cJSON_ReplaceItemInObjectCaseSensitive(task,"w480_beta_pct",cJSON_CreateNumber(n%3*50));
        assert(decode("/api/motion","water_upload",water,&cmd));
        water_task_t expected=cmd.args.pool_trial.task;
        assert(expected.stop_at_end==timed && expected.wrist_assist && expected.c5);
        test_depth.depth_m=.85;
        uint32_t token=upload_and_launch(water,WATER_COORD,&expected,420+2*n);
        assert(s_pool_trial.sequence.manual_stop_only==!timed);
        probe_tick((unsigned)(expected.wait_s*1000));
        bool closed=false,reopened=false,fast=false,wide=false;
        uint16_t prev=500;
        for(unsigned i=1;i<1400;i++){
            float time=.005f*i;
            /* A rise pulse during contraction, then a rebound beyond 15 cm. */
            test_depth.depth_m=.85f-.52f*unified_clip((time-1.32f),0,1)
                                   +.07f*unified_clip(time-4,0,1);
            probe_tick(5);
            assert(s_motion.active && s_group.protection.enabled==guard);
            unified_state_t *u=&s_motion.unified;
            if(i==100)assert(fabsf(u->target[2]-.48f)<1e-6f);
            if(s_motion.depth_rate_mps<-.35f)fast=true;
            assert(u->target[2]>=0 && u->q[U_A]>=0 && u->wrench[2]>=0);
            unsigned pulse=s_group.pulse_us[2];
            assert(abs((int)pulse-prev)<=50);
            prev=pulse;
            if(pulse==2500 && !closed){
                assert(check_water_report("water",WATER_COORD,&expected,NULL)==token);
                closed=true;
            }
            if(closed && pulse==500)reopened=true;
            if(reopened)assert(pulse==500);
            if(pulse!=500){
                assert(water_endpoint_pulses(&s_motion.config,s_group.pulse_us));
                assert(s_water_work.transient && !s_water_work.adaptive.beat.samples);
            }
            assert(!!(u->flags&WATER_C4_FOLDED)==(pulse!=500));
            if(u->q[U_B]>40 && pulse!=500){
                wide=true;
            }
        }
        assert(fast && closed && reopened && wide && s_pool_trial.water.wrist_strokes==1);
        /* A larger sustained downward displacement must dispatch a second full stroke unless time ran out. */
        for(unsigned j=0;j<540;j++){
            test_depth.depth_m=.40f+.35f*unified_clip(.005f*j/.8f,0,1);
            probe_tick(5);
            if(s_group.enabled && s_group.pulse_us[2]!=500)
                assert(water_endpoint_pulses(&s_motion.config,s_group.pulse_us));
        }
        if(timed)assert(s_pool_trial.sequence.state==POOL_TRIAL_COMPLETE);
        else{
            assert(s_motion.active && s_pool_trial.sequence.state==POOL_TRIAL_RUNNING);
            assert(s_pool_trial.water.wrist_strokes>=2);
            assert(servo_test_stop("fixture")==ESP_OK);
        }
        all_stopped();
    }
    /* Only 1.8 s remains after delay and preparation. Do not start a 5 s
     * stroke, but still allow the shorter stroke when it can finish. */
    cJSON_ReplaceItemInObjectCaseSensitive(task,"run_s",cJSON_CreateNumber(3));
    for(unsigned fast=0;fast<2;fast++){
        cJSON_ReplaceItemInObjectCaseSensitive(task,"w480_wrist_hz",cJSON_CreateNumber(fast?1:.2));
        cJSON_ReplaceItemInObjectCaseSensitive(water,"parameter_revision",cJSON_CreateNumber(s_motion.parameter_revision));
        cJSON_ReplaceItemInObjectCaseSensitive(water,"prior_session",cJSON_CreateNumber(s_motion.session_id));
        assert(decode("/api/motion","water_upload",water,&cmd));
        water_task_t expected=cmd.args.pool_trial.task;
        assert(expected.stop_at_end);
        test_depth.depth_m=.85f;
        upload_and_launch(water,WATER_COORD,&expected,442+2*fast);
        probe_tick((unsigned)(expected.wait_s*1000));
        bool closed=false;
        for(unsigned i=1;i<600;i++){
            probe_tick(5);
            assert(s_motion.active);
            if(s_group.pulse_us[2]==2500)closed=true;
            if(!fast)assert(s_group.pulse_us[2]==500);
        }
        assert(closed==!!fast && s_pool_trial.water.wrist_strokes==fast && s_group.pulse_us[2]==500);
        for(unsigned i=0;i<540;i++)probe_tick(5);
        assert(s_pool_trial.sequence.state==POOL_TRIAL_COMPLETE);
        all_stopped();
    }
    cJSON_DeleteItemFromObjectCaseSensitive(task,"stop_at_end");
    cJSON_ReplaceItemInObjectCaseSensitive(task,"run_s",cJSON_CreateNumber(60));
    const unsigned delays[]={1,5,8,15};
    for(unsigned k=0;k<4;++k){
        unsigned seconds=delays[k];
        cJSON_AddNumberToObject(task,"w480_delay_s",seconds);
        cJSON_ReplaceItemInObjectCaseSensitive(water,"parameter_revision",cJSON_CreateNumber(s_motion.parameter_revision));
        cJSON_ReplaceItemInObjectCaseSensitive(water,"prior_session",cJSON_CreateNumber(s_motion.session_id));
        assert(decode("/api/motion","water_upload",water,&cmd));
        water_task_t expected=cmd.args.pool_trial.task;
        assert(expected.w480_delay_set && expected.wrist_delay_s==seconds);
        test_depth.depth_m=.94f;
        upload_and_launch(water,WATER_COORD,&expected,450+2*k);
        probe_tick((unsigned)(expected.wait_s*1000));
        bool closed=false,fin=false;
        for(unsigned i=1;i<=200*(seconds+2);i++){
            probe_tick(5);
            assert(s_motion.active);
            if(i<seconds*200){
                assert(s_group.pulse_us[2]==500 && !s_pool_trial.water.c4_folded);
                assert(!strcmp(s_pool_trial.water.wrist_phase,"delay"));
                if(s_motion.unified.target[2]>.4f && s_group.pulse_us[0]!=1500)fin=true;
            }else if(s_group.pulse_us[2]==2500)closed=true;
        }
        assert(fin && closed && s_group.pulse_us[2]==500);
        assert(servo_test_stop("fixture")==ESP_OK);
        all_stopped();
        cJSON_DeleteItemFromObjectCaseSensitive(task,"w480_delay_s");
    }
    for(unsigned kind=1;kind<=2;kind++){
        bool cycle=kind==1;
        cJSON_ReplaceItemInObjectCaseSensitive(water,"parameter_revision",cJSON_CreateNumber(s_motion.parameter_revision));
        cJSON_ReplaceItemInObjectCaseSensitive(water,"prior_session",cJSON_CreateNumber(s_motion.session_id));
        cJSON_ReplaceItemInObjectCaseSensitive(task,"forward_pct",cJSON_CreateNumber(15));
        cJSON_AddNumberToObject(task,"route_kind",kind);
        cJSON_AddItemToObject(task,"route_cm",cJSON_Parse(cycle?"[70,10,80,10]":"[80]"));
        cJSON_AddItemToObject(task,"route_yaw",cJSON_Parse(cycle?"[0,15,-15,0]":"[-30]"));
        if(cycle){
            assert(!decode("/api/motion","water_upload",water,&cmd));
            cJSON_AddNumberToObject(task,"w480_delay_s",1);
            cJSON_ReplaceItemInObjectCaseSensitive(task,"w480_wrist_hz",cJSON_CreateNumber(1));
            reject_task_field(task,"route_cm","[70,10,20,10]");
            reject_task_field(task,"route_yaw","[0,10,20,181]");
        }else{
            cJSON_DeleteItemFromObjectCaseSensitive(water,"c4_sha256");
            cJSON_DeleteItemFromObjectCaseSensitive(task,"w480_wrist_hz");
            cJSON_DeleteItemFromObjectCaseSensitive(task,"w480_delay_s");
            reject_task_field(task,"forward_pct","0");
        }
        reject_task_field(task,"route_cm","[0]");
        reject_task_field(task,"route_yaw","[0.5]");
        assert(decode("/api/motion","water_upload",water,&cmd));
        water_task_t expected=cmd.args.pool_trial.task;
        test_depth.depth_m=.10f;
        upload_and_launch(water,WATER_COORD,&expected,480+2*kind);
        probe_tick((unsigned)(expected.wait_s*1000));
        float origin=s_motion.target_yaw_deg;
        bool pulled[4]={false},cruised=false;
        for(unsigned i=1;i<=6400;i++){
            float time=i*.005f;
            float d=cycle?(time<6?.10f+.10f*time:time<12?.70f-.10f*(time-6):
                           time<19?.10f+.10f*(time-12):time<26?.80f-.10f*(time-19):.10f):
                          (time<7?.10f+.10f*time:time<14?.80f:fmaxf(.65f,.80f-.10f*(time-14)));
            fresh(5);test_nav.updated_ms=test_now;
            if(i%20==0){test_depth.depth_m=d;test_depth.sample_time_ms=test_now;}
            test_depth.age_ms=(i%20)*5;
            tick();
            assert(s_motion.active && s_motion.depth_target_m==s_pool_trial.sequence.target_m);
            const water_result_t *r=&s_pool_trial.water;
            unsigned n=r->route_step,leg=cycle?(n<4?n:3):0;
            assert(fabsf(s_motion.depth_target_m-expected.route_cm[leg]/100)<1e-5f);
            assert(fabsf(motion_wrap_deg(s_motion.target_yaw_deg-origin-expected.route_yaw[leg]))<.001f);
            assert(r->c4_folded==(s_group.pulse_us[2]!=500));
            if(cycle){
                if(!(n%2) || test_now-r->route_since_ms<1000)assert(s_group.pulse_us[2]==500);
                if(s_group.pulse_us[2]==2500)pulled[leg]=true;
                assert((s_motion.unified.forward_request_n>0)==(n<4));
            }else{
                assert(s_group.pulse_us[2]==500);
                assert((s_motion.unified.forward_request_n>0)==(fabsf(s_motion.depth_m-.8f)<=.050001f));
                cruised|=s_motion.unified.forward_request_n>0;
            }
        }
        assert(cycle?(pulled[1] && pulled[3] && s_pool_trial.water.route_step==4):
                     (cruised && s_pool_trial.water.route_step==0));
        test_depth.age_ms=0;
        assert(servo_test_stop("fixture")==ESP_OK);all_stopped();
        cJSON_DeleteItemFromObjectCaseSensitive(task,"route_kind");
        cJSON_DeleteItemFromObjectCaseSensitive(task,"route_cm");
        cJSON_DeleteItemFromObjectCaseSensitive(task,"route_yaw");
    }
    puts("PASS W480 routes: 70/10/80/10, both pulls, yaw, final hold, cruise band and exit");
    puts("PASS W480 manual delay 1/5/8/15s: upload, readback, fins only, full stroke");
    test_depth.depth_m=1;
    cJSON_Delete(water);
    puts("PASS W480 HTTP: beta, cap, complete pulse, anti-reversal, fin-only hysteresis and re-arm, current guard x timed stop, deadline admission");
}

static void test_water_readback(cJSON *water)
{
    cJSON *task=cJSON_GetObjectItemCaseSensitive(water,"water_task");
    test_depth_override=true;
    test_depth.valid=test_depth.zeroed=true;test_depth.depth_m=1;test_depth.config.rate_hz=10;
    test_unplanned_water_reports();
    test_trial_frequencies(water);
    test_c5_readback(water);
    test_wrist_readback(water);
    test_grasp_readback(water);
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
        water_task_t expected;
        assert(decode_water_task(task,&expected,true) && expected.maneuver==(i>=4 || i%2!=0));
        assert(expected.fast_stroke==(i>=4));
        upload_and_launch(water,id,&expected,100+2*i);
        assert(servo_test_stop("fixture")==ESP_OK);
        all_stopped();
    }
    test_depth_override=false;
    printf("PASS V1 wrist upload/launch, 131 frequencies, live phases and legacy isolation; peak request/report %zu/%zu bytes\n",
           max_water_request,max_water_report);
    puts("PASS variable wrist opt-in with/without aggression, zero and latched command feedback, fixed-task isolation");
    puts("PASS V3 #16 grasp: required fields, ranges, exclusivity, 500/2500 endpoints, hold/release and nine reported phases");
    puts("PASS #10/11/15/16 pilot9 map, sq35-nine-v1 source, 0.2/0.8 Hz floors, 0.8 Hz start/max and #12-14 probe isolation");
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
