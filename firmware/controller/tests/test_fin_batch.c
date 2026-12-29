/* Executes the REAL servo loop, batch hooks and HTTP mutation handlers with
 * host peripherals. Synthetic angles are never a hardware calibration. */
#define FIN_BATCH_HOST_TEST 1
#include "test_fin_bench.c"
#include "../main/fin_batch.c"

static cJSON *bp(const char *action){
    control_snapshot_t ctrl;control_get(&ctrl);cJSON *o=cJSON_CreateObject();
    cJSON_AddStringToObject(o,"device_id","board0000001");cJSON_AddNumberToObject(o,"boot_id",17);
    cJSON_AddNumberToObject(o,"expected_revision",ctrl.revision);cJSON_AddStringToObject(o,"run_id",bj.run);
    cJSON_AddStringToObject(o,"action",action);return o;
}
static void bsubmit(cJSON *o){assert(b_handle(o));cJSON_Delete(o);}
static void brun(unsigned ms,bool markers){
    static unsigned worker_tick;
    for(unsigned i=0;i<ms/5;i++){
        fresh(5);test_power.updated_ms=test_now-test_now%100;
        test_power.adc_valid[1]=false;test_power.midpoint_connected=false;
        test_power.midpoint_v=test_power.upper_cell_v=NAN; /* External supply has no battery midpoint. */
        test_power.ina_poll_ms=POWER_INA_ACTIVE_POLL_MS;
        for(unsigned j=0;j<5;j++)test_power.channels[j].updated_ms=test_now-test_now%200;
        navigation_snapshot_t nav={.sensor_ready=true,.updated_ms=test_now,.accel_mps2={0,0,9.81}};
        fin_batch_imu(esp_timer_get_time(),&nav);
        tick();if(++worker_tick%5==0)bench_step();
        if(markers){uint8_t rgb[3];char id[33];int mark=fin_bench_light(rgb,20,id);if(mark>=0)fin_bench_light_sent(mark,id,esp_timer_get_time());}
    }
}
static void barm(void){
    fresh(5);tick();cJSON *o=bp("arm");cJSON_AddNumberToObject(o,"delay_s",10);
    cJSON_AddNumberToObject(o,"supply_lo_v",7.7);cJSON_AddNumberToObject(o,"supply_hi_v",8.3);bsubmit(o);assert(bj.state==B_DELAY);
}
static void barchive(void){
    bench_step();cJSON *o=bp("archive");bsubmit(o);all_stopped();
}
static void b_wait_run(void){
    for(unsigned i=0;i<2200&&bj.state!=B_RUN;i++)brun(5,true);
    if(bj.state!=B_RUN||!s_state.enabled)fprintf(stderr,"not running: state=%s reason=%s servo=%s at=%llu arm=%llu revision=%u/%u markers=%llu/%llu\n",b_names[bj.state],bj.reason,s_state.reason,(unsigned long long)esp_timer_get_time(),(unsigned long long)b.armed_us,b.revision,s_motion.parameter_revision,(unsigned long long)b.marks[0],(unsigned long long)b.marks[1]);
    assert(bj.state==B_RUN&&s_state.enabled);
}
static void bload(const char *run,const char *manifest,const uint16_t *data,unsigned count,unsigned groups,unsigned dt,cJSON *descriptors){
    cJSON *o=bp("begin");cJSON_ReplaceItemInObject(o,"run_id",cJSON_CreateString(run));
    unsigned char raw[32];char hex[65];assert(!mbedtls_sha256((const unsigned char *)data,count*10,raw,0));
    for(unsigned i=0;i<32;i++)sprintf(hex+2*i,"%02x",raw[i]);
    cJSON_AddStringToObject(o,"manifest_sha256",manifest);cJSON_AddStringToObject(o,"wave_sha256",hex);
    cJSON_AddNumberToObject(o,"count",count);cJSON_AddNumberToObject(o,"groups",groups);cJSON_AddNumberToObject(o,"dt_ms",dt);
    b_alloc_fail=true;assert(!b_handle(o));b_alloc_fail=false;bsubmit(o);
    for(unsigned i=0;i<groups;i++){
        cJSON *g=cJSON_GetArrayItem(descriptors,(int)i);o=bp("group");
        const char *keys[]={"index","offset","count","condition","begin_us","end_us","period_us","activation_us"};
        for(unsigned j=0;j<8;j++)cJSON_AddNumberToObject(o,keys[j],b_num(g,keys[j]));bsubmit(o);
    }
    o=bp("chunk");cJSON_AddNumberToObject(o,"offset",1);cJSON_AddArrayToObject(o,"rows");assert(!b_handle(o));cJSON_Delete(o);
    for(unsigned off=0;off<count;off+=64){
        o=bp("chunk");cJSON_AddNumberToObject(o,"offset",off);cJSON *rows=cJSON_AddArrayToObject(o,"rows");
        for(unsigned i=off;i<count&&i<off+64;i++){int values[5];for(unsigned j=0;j<5;j++)values[j]=data[5*i+j];cJSON_AddItemToArray(rows,cJSON_CreateIntArray(values,5));}
        assert(b_handle(o));assert(!b_handle(o));cJSON_Delete(o);
    }
    char first=bj.wave[0];bj.wave[0]=first=='0'?'1':'0';o=bp("seal");assert(!b_handle(o));bj.wave[0]=first;bsubmit(o);
    assert(bj.state==B_READY&&b.sealed);
}
static void small_batch(unsigned sequence){
    assert(servo_group_set_pwm_frequency(200)==ESP_OK);fresh(5);tick();reset();
    /* A 600 ms window needs another 2 s of trailing neutral frames. */
    enum { rows=521 };
    uint16_t data[2*rows][5];
    for(unsigned i=0;i<2*rows;i++)for(unsigned j=0;j<5;j++)
        data[i][j]=lroundf(s_motion.config.center_us[j]+s_motion.config.trim_us[j]);
    data[1][s_motion.config.channel[0]]=1510;
    cJSON *groups=cJSON_CreateArray();
    for(unsigned i=0;i<2;i++){
        cJSON *g=cJSON_CreateObject();cJSON_AddItemToArray(groups,g);
        cJSON_AddNumberToObject(g,"index",i);cJSON_AddNumberToObject(g,"offset",i*rows);cJSON_AddNumberToObject(g,"count",rows);
        cJSON_AddNumberToObject(g,"condition",1);cJSON_AddNumberToObject(g,"begin_us",100000);cJSON_AddNumberToObject(g,"end_us",600000);
        cJSON_AddNumberToObject(g,"period_us",100000);cJSON_AddNumberToObject(g,"activation_us",0);
    }
    char run[33],hash[65];snprintf(run,sizeof run,"%032x",sequence);snprintf(hash,sizeof hash,"%064x",sequence);
    bload(run,hash,(uint16_t *)data,2*rows,2,5,groups);cJSON_Delete(groups);
}
static cJSON *load_json(const char *path){
    FILE *f=fopen(path,"rb");assert(f);fseek(f,0,SEEK_END);long n=ftell(f);rewind(f);
    char *buf=calloc(n+1,1);assert(buf&&fread(buf,1,n,f)==(size_t)n);fclose(f);
    cJSON *o=cJSON_Parse(buf);free(buf);assert(o);return o;
}
static FILE *outfile(const char *root,const char *name){char path[1024];snprintf(path,sizeof path,"%s/collected/%s",root,name);FILE *f=fopen(path,"wb");assert(f);return f;}
static void dump(const char *root){
    cJSON *o=b_status();char *json=cJSON_Print(o);FILE *f=outfile(root,"board.json");fputs(json,f);fclose(f);cJSON_free(json);cJSON_Delete(o);
    f=outfile(root,"frames.csv");fputs("frame_index,time_us,s0_us,s1_us,s2_us,s3_us,s4_us\n",f);
    for(unsigned i=0;i<b.frames;i++)fprintf(f,"%u,%llu,%u,%u,%u,%u,%u\n",i,(unsigned long long)(b.armed_us+b.frame_us[i]),b.wave[5*i],b.wave[5*i+1],b.wave[5*i+2],b.wave[5*i+3],b.wave[5*i+4]);fclose(f);
    f=outfile(root,"events.csv");fputs("observed_us,event_type,group,value,nominal_group_us\n",f);
    for(unsigned i=0;i<b.nevents;i++){b_event_t *e=&b.events[i];fprintf(f,"%llu,%u,%u,%u,%u\n",(unsigned long long)e->us,e->kind,e->group,e->value,e->target_us);}fclose(f);
    f=outfile(root,"power.csv");fputs("observed_us,adc_sample_ms,pack_v,cell0_v,cell1_v,valid_mask",f);
    for(unsigned j=0;j<5;j++)fprintf(f,",s%u_sample_ms,s%u_bus_v,s%u_current_a",j,j,j);fputs("\n",f);
    for(unsigned i=0;i<b.npower;i++){
        b_power_t *p=&b.power[i];fprintf(f,"%llu,%llu,%.8g,%.8g,%.8g,%u",(unsigned long long)p->us,(unsigned long long)p->adc_ms,p->pack,p->cell[0],p->cell[1],p->valid);
        for(unsigned j=0;j<5;j++)fprintf(f,",%llu,%.8g,%.8g",(unsigned long long)p->rail_ms[j],p->bus[j],p->current[j]);fputs("\n",f);
    }fclose(f);
}
static void test_pages(void){
    httpd_req_t req={.method=HTTP_GET};char query[100];
    const char *kinds[]={"frames","power","events","imu"};unsigned totals[]={b.frames,b.npower,b.nevents,b.nimu};
    for(unsigned k=0;k<4;k++)for(unsigned part=0;part<3;part++){
        unsigned off=part==0?0:part==1?totals[k]-1:totals[k];
        snprintf(query,sizeof query,"kind=%s&offset=%u&count=64",kinds[k],off);http_query=query;
        assert(b_log_http(&req)==ESP_OK);cJSON *o=cJSON_Parse(http_response);assert(o);
        assert(b_num(o,"offset")==off&&b_num(o,"total")==totals[k]);
        unsigned remaining=totals[k]-off;
        assert((unsigned)cJSON_GetArraySize(cJSON_GetObjectItemCaseSensitive(o,"rows"))==(remaining<64?remaining:64));
        assert(!strcmp(b_str(o,"run_id"),bj.run));cJSON_Delete(o);
    }
    http_query="kind=frames&offset=-1&count=64";assert(b_log_http(&req)!=ESP_OK);
    http_query="offset=0&count=64";
}
int main(int argc,char **argv){
    setvbuf(stdout,NULL,_IONBF,0);
    assert(argc==3);fresh(0);assert(servo_test_start()==ESP_OK);tick();assert(fin_bench_register(NULL)==ESP_OK);
    char path[1024];snprintf(path,sizeof path,"%s/manifest.json",argv[1]);cJSON *manifest=load_json(path);
    motion_config_t cfg;assert(parameter_decode(cJSON_GetObjectItemCaseSensitive(manifest,"config"),&cfg));
    s_motion.config=cfg;s_motion.parameter_revision++;publish();
    assert(servo_group_set_external_supply(true)==ESP_OK);
    unsigned dt=(unsigned)b_num(manifest,"dt_ms");assert(servo_group_set_pwm_frequency(1000/dt)==ESP_OK);
    unsigned count=(unsigned)b_num(manifest,"count");uint16_t *data=malloc(count*10);assert(data);
    snprintf(path,sizeof path,"%s/wave.u16le",argv[1]);FILE *file=fopen(path,"rb");assert(file&&fread(data,10,count,file)==count);fclose(file);
    cJSON *groups=cJSON_GetObjectItemCaseSensitive(manifest,"groups");
    unsigned n=(unsigned)cJSON_GetArraySize(groups);assert(n==83||n==4);
    bload(b_str(manifest,"run_id"),argv[2],data,count,n,dt,groups);free(data);cJSON_Delete(manifest);
    barm();b_wait_run();
    control_command_t conflict=intent(CONTROL_GROUP_TEST);control_receipt_t receipt;assert(control_execute(&conflict,&receipt)!=ESP_OK);
    bool delayed_at_200_hz = false;
    for(unsigned i=0;i<2000000/5&&fin_batch_live();i++){
        if(dt==5 && bj.state==B_RUN && b.current==1 && b.groups[1].written==34){
            fresh(10);tick();
            assert(bj.state==B_RUN && b.groups[1].written==35 && !b.drops);
            delayed_at_200_hz = true;
            continue;
        }
        brun(5,true);
        if(bj.state==B_GAP)all_stopped();
    }
    assert(dt!=5 || delayed_at_200_hz);
    bench_step();assert(bj.state==B_DONE&&bj.completed==n&&b.frames==b.count&&!b.dirty&&!b.drops);all_stopped();
    assert(b.nimu>1000 && b.nimu<B_IMU && !b.imu_dropped && b.imu[0].accel_mm_s2[2]==9810);
    for(unsigned i=0;i<n+2;i++)assert(b.marks[i]);
    for(unsigned i=1;i<n;i++)assert(b.groups[i].start_us-b.groups[i-1].stop_us>=10000000);
    assert(b.count*14+B_POWER*sizeof(b_power_t)+B_EVENTS*sizeof(b_event_t)<6*1024*1024);
    test_pages();dump(argv[1]);printf("PASS %u groups: %u frames, %u events, %u power snapshots, %u IMU samples, %u ACKed markers, all PWM-off intervals >= 10s\n",n,b.frames,b.nevents,b.npower,b.nimu,n+2);barchive();
    small_batch(101);assert(servo_group_set_external_supply(false)==ESP_OK);cJSON *o=bp("arm");cJSON_AddNumberToObject(o,"delay_s",10);cJSON_AddNumberToObject(o,"supply_lo_v",7.7);cJSON_AddNumberToObject(o,"supply_hi_v",8.3);assert(!b_handle(o));cJSON_Delete(o);assert(servo_group_set_external_supply(true)==ESP_OK);barchive();
    small_batch(102);barm();control_command_t stop=intent(CONTROL_STOP);assert(control_execute(&stop,&receipt)==ESP_OK);brun(32000,true);assert(bj.state==B_FAILED&&!b.frames);all_stopped();barchive();
    small_batch(103);barm();b_wait_run();servo_test_stop("manual");unsigned written=b.frames;brun(32000,true);assert(bj.state==B_FAILED&&b.frames==written);all_stopped();barchive();
    small_batch(104);barm();b_wait_run();brun(3000,true);assert(bj.state==B_GAP);servo_test_stop("manual");brun(15000,true);assert(bj.state==B_FAILED&&b.current==0);all_stopped();barchive();
    small_batch(105);barm();b_wait_run();fresh(100);tick();assert(bj.state==B_FAILED&&b.drops==1);all_stopped();barchive();
    small_batch(118);barm();b_wait_run();
    b_group_t *late_group = &b.groups[b.current];
    assert(late_group->written == 1);
    fresh(10);tick();
    assert(bj.state == B_RUN && late_group->written == 2 && !b.drops);
    assert(b.frame_us[1] + b.armed_us == (uint64_t)esp_timer_get_time());
    assert(s_group.pulse_us[s_motion.config.channel[0]] == 1510);
    brun(3000, true);
    assert(bj.state == B_GAP && late_group->written == late_group->count && !b.drops);
    servo_test_stop("manual");brun(5,true);barchive();
    small_batch(106);barm();b_wait_run();failed_channel=2;brun(25,true);failed_channel=-1;assert(bj.state==B_FAILED);all_stopped();barchive();
    small_batch(107);barm();b_wait_run();fresh(5);test_power.pack_v=7.5;tick();assert(bj.state==B_FAILED);all_stopped();barchive();
    small_batch(108);barm();b_wait_run();fresh(5);test_power.channels[1].current_a=5;tick();
    assert(bj.state==B_RUN && !s_group.protection.latched);servo_test_stop("manual");brun(5,true);all_stopped();barchive();
    small_batch(119);assert(servo_group_set_current_protection(false)==ESP_OK);
    assert(servo_group_set_external_supply(false)==ESP_OK);barm();b_wait_run();
    fresh(5);test_power.samples=0;test_power.pack_v=NAN;test_power.channels[2].error=ESP_FAIL;tick();
    assert(bj.state==B_RUN && s_state.enabled);servo_test_stop("manual");brun(5,true);all_stopped();barchive();
    assert(servo_group_set_external_supply(true)==ESP_OK);assert(servo_group_set_current_protection(true)==ESP_OK);
    small_batch(109);barm();b_wait_run();fresh(5);test_power.adc_valid[0]=false;tick();assert(bj.state==B_FAILED);all_stopped();barchive();
    small_batch(110);barm();brun(12000,false);assert(bj.state==B_FAILED&&!b.frames);all_stopped();barchive();
    small_batch(111);barm();b_wait_run();brun(14000,false);assert(bj.state==B_FAILED&&b.current==0);all_stopped();barchive();
    small_batch(112);barm();b_wait_run();b.npower=B_POWER;brun(150,true);assert(bj.state==B_FAILED);all_stopped();barchive();
    small_batch(113);barm();b_wait_run();b.nevents=B_EVENTS;brun(150,true);assert(bj.state==B_FAILED);all_stopped();barchive();
    small_batch(114);barm();assert(fin_batch_register(NULL)==ESP_OK);brun(32000,true);assert(bj.state==B_FAILED&&!b.wave&&!strcmp(bj.reason,"reboot_no_resume_logs_lost"));all_stopped();barchive();
    small_batch(116);barm();b_wait_run();fresh(5);test_power.channels[2].updated_ms=test_now-2000;tick();assert(bj.state==B_FAILED);all_stopped();barchive();
    small_batch(117);barm();b_wait_run();s_motion.parameter_revision++;publish();brun(5,true);assert(bj.state==B_FAILED);all_stopped();barchive();
    small_batch(115);nvs_error=1;o=bp("arm");cJSON_AddNumberToObject(o,"delay_s",10);cJSON_AddNumberToObject(o,"supply_lo_v",7.7);cJSON_AddNumberToObject(o,"supply_hi_v",8.3);assert(!b_handle(o));cJSON_Delete(o);brun(12000,true);all_stopped();assert(!fin_batch_live());
    puts("PASS fault injection: allocation/SHA/duplicate upload, wrong supply mode, manual stop in delay/run/gap, skipped PWM frame, LEDC failure, supply sag, 5A monitoring, stale ADC, missing initial/inter-group markers, log capacities, reboot no resume, NVS arm failure. No network during execution.");return 0;
}
