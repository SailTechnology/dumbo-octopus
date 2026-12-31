#include <math.h>
#include <string.h>
#include "control_codec.h"
#include "parameter_codec.h"
#include "servo_pwm_rates.h"
#include "yaw_probe.h"
#include "r66_water.h"

static bool real(const cJSON *o,const char *key,double *v)
{
    const cJSON *n=cJSON_GetObjectItemCaseSensitive(o,key);
    if(!cJSON_IsNumber(n)||!isfinite(n->valuedouble))return false;
    *v=n->valuedouble;return true;
}
static bool integer(const cJSON *o,const char *key,uint32_t *v,uint32_t max)
{
    double n;if(!real(o,key,&n)||n<0||n>max||n!=floor(n))return false;
    *v=(uint32_t)n;return true;
}
static bool vector(const cJSON *o,const char *key,float *v,unsigned count,double low,double high,bool whole)
{
    const cJSON *a=cJSON_GetObjectItemCaseSensitive(o,key);
    if(!cJSON_IsArray(a)||cJSON_GetArraySize(a)!=(int)count)return false;
    for(unsigned i=0;i<count;i++){
        const cJSON *n=cJSON_GetArrayItem(a,i);
        if(!cJSON_IsNumber(n)||!isfinite(n->valuedouble)||n->valuedouble<low||n->valuedouble>high||
           (whole && n->valuedouble!=floor(n->valuedouble)))return false;
        v[i]=(float)n->valuedouble;
    }return true;
}
static bool boolean(const cJSON *o,const char *key,bool *v)
{
    const cJSON *n=cJSON_GetObjectItemCaseSensitive(o,key);
    if(!cJSON_IsBool(n))return false;
    *v=cJSON_IsTrue(n);return true;
}

static bool has_wrist_options(const cJSON *o)
{
#define HAS_CONTACT(k,lo,hi,def) if(cJSON_GetObjectItemCaseSensitive(o,#k))return true;
    GRASP_CONTACT_FIELDS(HAS_CONTACT)
#undef HAS_CONTACT
    return cJSON_GetObjectItemCaseSensitive(o,"grasp_lead_cm") || cJSON_GetObjectItemCaseSensitive(o,"route_kind") || cJSON_GetObjectItemCaseSensitive(o,"route_cm") ||
           cJSON_GetObjectItemCaseSensitive(o,"route_yaw") || cJSON_GetObjectItemCaseSensitive(o,"grasp_c4_beta_pct") || cJSON_GetObjectItemCaseSensitive(o,"wrist_assist") || cJSON_GetObjectItemCaseSensitive(o,"wrist_hz") ||
           cJSON_GetObjectItemCaseSensitive(o,"wrist_close_pct") || cJSON_GetObjectItemCaseSensitive(o,"wrist_hold_pct") ||
           cJSON_GetObjectItemCaseSensitive(o,"wrist_amp_pct") || cJSON_GetObjectItemCaseSensitive(o,"wrist_reverse") ||
           cJSON_GetObjectItemCaseSensitive(o,"wrist_delay_s") ||
           cJSON_GetObjectItemCaseSensitive(o,"w480_wrist_hz") ||
           cJSON_GetObjectItemCaseSensitive(o,"w480_delay_s") ||
           cJSON_GetObjectItemCaseSensitive(o,"wrist_aggression") || cJSON_GetObjectItemCaseSensitive(o,"wrist_variable") ||
           cJSON_GetObjectItemCaseSensitive(o,"wrist_grasp") || cJSON_GetObjectItemCaseSensitive(o,"grasp_auto_release") ||
           cJSON_GetObjectItemCaseSensitive(o,"grasp_release_cm") || cJSON_GetObjectItemCaseSensitive(o,"grasp_close_ms") ||
           cJSON_GetObjectItemCaseSensitive(o,"grasp_travel_cm");
}

static bool decode_water_task(const cJSON *o,water_task_t *t,bool upload)
{
    if(!cJSON_IsObject(o))return false;
    *t=(water_task_t){.log_enabled=true,.ballast_g=-1};
    unsigned count=0,expected=0;
    const cJSON *item;
    cJSON_ArrayForEach(item,o)++count;
    double v;
#define DECODE_TASK(k,lo,hi) if(!real(o,#k,&v))return false; t->k=(float)v; ++expected;
    WATER_TASK_FIELDS(DECODE_TASK)
#undef DECODE_TASK
    if(upload){
        uint32_t grams;
        if(!boolean(o,"log_enabled",&t->log_enabled))return false;
        if(!cJSON_IsNull(cJSON_GetObjectItemCaseSensitive(o,"ballast_g"))){
            if(!integer(o,"ballast_g",&grams,5000))return false;
            t->ballast_g=(int)grams;
        }
        expected+=2;
        if(cJSON_GetObjectItemCaseSensitive(o,"w480_beta_pct")){
            uint32_t beta;
            if(!integer(o,"w480_beta_pct",&beta,100) ||
               cJSON_GetNumberValue(cJSON_GetObjectItemCaseSensitive(o,"a_deg"))>54.9 ||
               cJSON_GetNumberValue(cJSON_GetObjectItemCaseSensitive(o,"b_deg"))>54.9)return false;
            t->c5=true;
            t->c5_beta_pct=(uint8_t)beta;
            ++expected;
            if(cJSON_GetObjectItemCaseSensitive(o,"route_kind")){
                uint32_t kind;
                if(!integer(o,"route_kind",&kind,ROUTE_CRUISE) || !kind)return false;
                unsigned count_leg=kind==ROUTE_DIVE_RISE?4:1;
                if(!vector(o,"route_cm",t->route_cm,count_leg,10,200,true) ||
                   !vector(o,"route_yaw",t->route_yaw,count_leg,-180,180,true))return false;
                t->route_kind=(uint8_t)kind;
                expected+=3;
            }
            if(cJSON_GetObjectItemCaseSensitive(o,"w480_wrist_hz")){
                if(!real(o,"w480_wrist_hz",&v) || v<.2 || v>1 || v!=water_wrist_hz_rounded(v) ||
                   (t->route_kind!=ROUTE_DIVE_RISE && cJSON_GetNumberValue(cJSON_GetObjectItemCaseSensitive(o,"forward_pct"))!=0))return false;
                water_full_stroke(t,(float)v);
                ++expected;
                if(cJSON_GetObjectItemCaseSensitive(o,"w480_delay_s")){
                    uint32_t seconds;
                    if(!integer(o,"w480_delay_s",&seconds,15) || seconds<1)return false;
                    t->w480_delay_set=true;
                    t->wrist_delay_s=(uint8_t)seconds;
                    ++expected;
                }
            }
            if(cJSON_GetObjectItemCaseSensitive(o,"stop_at_end")){
                if(!cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(o,"stop_at_end")))return false;
                t->stop_at_end=true;
                ++expected;
            }
        }
        const cJSON *maneuver=cJSON_GetObjectItemCaseSensitive(o,"maneuver");
        if(maneuver){
            if(t->c5 || !cJSON_IsBool(maneuver))return false;
            t->maneuver=cJSON_IsTrue(maneuver);
            ++expected;
        }
        const cJSON *fast=cJSON_GetObjectItemCaseSensitive(o,"fast_stroke");
        if(fast){
            if(!cJSON_IsTrue(fast) || !real(o,"stroke_ratio",&v) || v<1 || v>2)return false;
            t->stroke_ratio=(float)v;
            if(!real(o,"lift_ratio",&v) || v<1 || v>1.8)return false;
            t->lift_ratio=(float)v;
            t->fast_stroke=true;
            expected+=3;
        }
        const cJSON *assist=cJSON_GetObjectItemCaseSensitive(o,"wrist_assist");
        const cJSON *grasp=cJSON_GetObjectItemCaseSensitive(o,"wrist_grasp");
        if(assist || grasp){
            /* Do not round a near miss into an exact wrist selector. */
            if(t->c5 || (assist && grasp) || maneuver || fast || !cJSON_IsTrue(assist?assist:grasp) ||
               cJSON_GetNumberValue(cJSON_GetObjectItemCaseSensitive(o,"forward_pct"))!=t->forward_pct ||
               cJSON_GetNumberValue(cJSON_GetObjectItemCaseSensitive(o,"b_deg"))!=t->b_deg ||
               !boolean(o,"wrist_reverse",&t->wrist_reverse))return false;
            expected+=2;
        }
        if(assist){
            uint32_t close,hold,amp;
            if(!real(o,"wrist_hz",&v) || v!=water_wrist_hz_rounded(v) ||
               !integer(o,"wrist_close_pct",&close,UINT32_MAX) ||
               !integer(o,"wrist_hold_pct",&hold,UINT32_MAX) ||
               !integer(o,"wrist_amp_pct",&amp,UINT32_MAX))return false;
            t->wrist_assist=true;
            t->wrist_hz=(float)v;
            t->wrist_close_pct=(float)close;
            t->wrist_hold_pct=(float)hold;
            t->wrist_amp_pct=(float)amp;
            expected+=4;
            if(cJSON_GetObjectItemCaseSensitive(o,"wrist_aggression")){
                uint32_t level;
                if(!integer(o,"wrist_aggression",&level,100))return false;
                t->wrist_aggression_set=true;
                t->wrist_aggression=(uint8_t)level;
                ++expected;
            }
            if(cJSON_GetObjectItemCaseSensitive(o,"wrist_delay_s")){
                uint32_t seconds;
                if(!integer(o,"wrist_delay_s",&seconds,15) || seconds<1)return false;
                t->wrist_delay_s=(uint8_t)seconds;
                ++expected;
            }
            const cJSON *variable=cJSON_GetObjectItemCaseSensitive(o,"wrist_variable");
            if(variable){
                if(!cJSON_IsTrue(variable))return false;
                t->wrist_variable=true;
                ++expected;
            }
        }else if(grasp){
            uint32_t release_cm,close_ms,travel_cm;
            if(!integer(o,"grasp_release_cm",&release_cm,UINT32_MAX) ||
               !integer(o,"grasp_close_ms",&close_ms,UINT32_MAX) ||
               !integer(o,"grasp_travel_cm",&travel_cm,UINT32_MAX) ||
               !boolean(o,"grasp_auto_release",&t->grasp_auto_release))return false;
            uint32_t value;
#define READ_CONTACT(k,lo,hi,def) if(!integer(o,#k,&value,hi) || value<lo)return false; t->k=(uint16_t)value; ++expected;
            GRASP_CONTACT_FIELDS(READ_CONTACT)
#undef READ_CONTACT
            t->wrist_grasp=true;
            if(cJSON_GetObjectItemCaseSensitive(o,"grasp_lead_cm")){
                if(!integer(o,"grasp_lead_cm",&value,10) || !value)return false;
                t->grasp_lead_cm=(uint8_t)value;
                ++expected;
            }
            if(cJSON_GetObjectItemCaseSensitive(o,"grasp_c4_beta_pct")){
                if(!integer(o,"grasp_c4_beta_pct",&value,100) ||
                   cJSON_GetNumberValue(cJSON_GetObjectItemCaseSensitive(o,"a_deg"))>42)return false;
                t->grasp_c4=true;
                t->grasp_beta_pct=(uint8_t)value;
                ++expected;
            }
            t->grasp_release_cm=release_cm;
            t->grasp_close_ms=close_ms;
            t->grasp_travel_cm=travel_cm;
            expected+=4;
        }
    }
    t->enabled=true;
    /* Every required key was read once; duplicates and unknown keys add to count only. */
    return count==expected && water_task_valid(t);
}

static bool decode(const char *route,const char *action,const cJSON *o,control_command_t *c)
{
    if(!cJSON_IsObject(o)||!action)return false;
    if(!strcmp(action,"stop")){c->op=CONTROL_STOP;return true;}
    if(has_wrist_options(o) || cJSON_GetObjectItemCaseSensitive(o,"c5_beta_pct") ||
       cJSON_GetObjectItemCaseSensitive(o,"w480_beta_pct") ||
       cJSON_GetObjectItemCaseSensitive(o,"stop_at_end") ||
       cJSON_GetObjectItemCaseSensitive(o,"fast_stroke") ||
       cJSON_GetObjectItemCaseSensitive(o,"stroke_ratio") || cJSON_GetObjectItemCaseSensitive(o,"lift_ratio"))return false;
    /* A misrouted wrist command must not become an unguarded legacy start. */
    bool upload=!strcmp(action,"water_upload");
    if((strcmp(route,"/api/motion") || (strcmp(action,"pool_trial_start") && !upload)) &&
       (cJSON_GetObjectItemCaseSensitive(o,"water_task") ||
        cJSON_GetObjectItemCaseSensitive(o,"confirm_water") ||
        cJSON_GetObjectItemCaseSensitive(o,"wrist") ||
        cJSON_GetObjectItemCaseSensitive(o,"w4_extra_um") ||
        cJSON_GetObjectItemCaseSensitive(o,"w4_extra_mm") ||
        cJSON_GetObjectItemCaseSensitive(o,"clearance_checked") ||
        cJSON_GetObjectItemCaseSensitive(o,"clearance_sha256")))return false;
    if(!strcmp(route,"/api/servo")){
        if(strcmp(action,"enable") && strcmp(action,"move") && strcmp(action,"set"))return false;
        c->op=!strcmp(action,"enable")?CONTROL_SERVO_ENABLE:!strcmp(action,"set")?CONTROL_SERVO_SET:CONTROL_SERVO_MOVE;
        if(!integer(o,"servo",&c->args.servo.servo,4)||!integer(o,"pulse_us",&c->args.servo.pulse_us,4096))return false;
        const cJSON *probe=cJSON_GetObjectItemCaseSensitive(o,"probe");
        if(probe && !cJSON_IsBool(probe))return false;
        c->args.servo.probe=cJSON_IsTrue(probe);
        if(c->op==CONTROL_SERVO_SET && c->args.servo.probe)return false;
        if(c->args.servo.probe){
            double contact;if(!integer(o,"lease_ms",&c->args.servo.lease_ms,3000)||c->args.servo.lease_ms<200||
               !real(o,"contact_current_a",&contact)||contact<.1||contact>.8)return false;
            c->args.servo.contact_a=(float)contact;
        }return true;
    }
    if(!strcmp(route,"/api/servos")){
        if(!strcmp(action,"test")){c->op=CONTROL_GROUP_TEST;return true;}
        if(!strcmp(action,"enable")||!strcmp(action,"move")){
            c->op=!strcmp(action,"enable")?CONTROL_GROUP_ENABLE:CONTROL_GROUP_MOVE;
            float values[5];if(!vector(o,"pulse_us",values,5,0,4096,true))return false;
            for(unsigned i=0;i<5;i++)c->args.pulses[i]=(uint16_t)values[i];
            return true;
        }
        if(!strcmp(action,"reset_fault")){c->op=CONTROL_FAULT_RESET;return true;}
        if(!strcmp(action,"current_protection")){c->op=CONTROL_CURRENT_ENABLE;return boolean(o,"enabled",&c->args.enabled);}
        if(!strcmp(action,"pwm_frequency")){
            c->op=CONTROL_PWM_FREQUENCY;
            return integer(o,"frequency_hz",&c->args.number,SERVO_PWM_MAX_HZ) &&
                servo_pwm_rate_supported(c->args.number);
        }
        if(!strcmp(action,"power_mode")){
            c->op=CONTROL_POWER_MODE;const char *mode=cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(o,"mode"));
            if(!mode||(strcmp(mode,"battery")&&strcmp(mode,"external_supply")))return false;
            c->args.enabled=!strcmp(mode,"external_supply");return true;
        }
        if(!strcmp(action,"configure")){
            c->op=CONTROL_CURRENT_LIMITS;
            if(!vector(o,"current_limit_a",c->args.guard.limits,5,0,3e38,false)||
               !integer(o,"hold_ms",&c->args.guard.hold_ms,500)||c->args.guard.hold_ms<50)return false;
            for(unsigned i=0;i<5;i++)if(c->args.guard.limits[i]<=0)return false;
            return true;
        }return false;
    }
    if(!strcmp(route,"/api/servo-program")){
        if(!strcmp(action,"air_direction")){
            bool unloaded=false;
            c->op=CONTROL_AIR_DIRECTION;
            return boolean(o,"unloaded",&unloaded) && unloaded &&
                integer(o,"servo",&c->args.air.servo,4) &&
                integer(o,"expected_revision",&c->args.air.revision,UINT32_MAX) &&
                integer(o,"parameter_revision",&c->args.air.parameter_revision,UINT32_MAX);
        }
        uint32_t revision;double seconds,seconds_down,hold_a=0,hold_b=0;
        if(!integer(o,"expected_revision",&revision,UINT32_MAX)||!real(o,"half_period_s",&seconds)||seconds<.02)return false;
        const cJSON *down=cJSON_GetObjectItemCaseSensitive(o,"half_period_down_s");
        if(down){if(!real(o,"half_period_down_s",&seconds_down)||seconds_down<.02)return false;}
        else seconds_down=seconds;
        const cJSON *ha=cJSON_GetObjectItemCaseSensitive(o,"hold_a_s");
        const cJSON *hb=cJSON_GetObjectItemCaseSensitive(o,"hold_b_s");
        if(ha && (!real(o,"hold_a_s",&hold_a)||hold_a<0))return false;
        if(hb && (!real(o,"hold_b_s",&hold_b)||hold_b<0))return false;
        if(!strcmp(action,"set_speed")){
            c->op=CONTROL_SWEEP_SPEED;c->args.update.revision=revision;
            c->args.update.value=seconds;c->args.update.value_down=seconds_down;
            c->args.update.hold_a=hold_a;c->args.update.hold_b=hold_b;
            return integer(o,"session_id",&c->args.update.session,UINT32_MAX)&&c->args.update.session;
        }
        if(strcmp(action,"start"))return false;
        c->op=CONTROL_SWEEP_START;c->args.sweep.revision=revision;
        c->args.sweep.seconds=seconds;c->args.sweep.seconds_down=seconds_down;
        c->args.sweep.hold_a=hold_a;c->args.sweep.hold_b=hold_b;
        if(!integer(o,"servo",&c->args.sweep.servo,4))return false;
        const cJSON *p=cJSON_GetObjectItemCaseSensitive(o,"parameters");uint32_t v[6];
        const char *keys[]={"min_angle","neutral","max_angle","min_pulse_us","max_pulse_us","inversion"};
        for(unsigned i=0;i<6;i++)if(!integer(p,keys[i],v+i,i==5?1:4096))return false;
        c->args.sweep.config=(servo_program_config_t){v[0],v[1],v[2],v[3],v[4],v[5]!=0};
        return servo_program_valid(&c->args.sweep.config,seconds,seconds_down,hold_a,hold_b);
    }
    if(!strcmp(route,"/api/motion")){
        const cJSON *axis=cJSON_GetObjectItemCaseSensitive(o,"confirm_yaw_probe");
        const cJSON *window=cJSON_GetObjectItemCaseSensitive(o,"confirm_probe_window");
        if((axis || window) && strcmp(action,"pool_trial_start"))return false;
        if((!strcmp(action,"start") || !strcmp(action,"pool_trial_start")) &&
           cJSON_GetObjectItemCaseSensitive(o,"maneuver"))return false;
        if(!strcmp(action,"start")){
            c->op=CONTROL_MOTION_START;
            return parameter_decode(cJSON_GetObjectItemCaseSensitive(o,"config"),&c->args.parameters.config) &&
                   !c->args.parameters.config.unified_yaw_recheck;
        }
        if(!strcmp(action,"water_launch")){
            const cJSON *item;
            cJSON_ArrayForEach(item,o){
                const char *k=item->string;
                if(!k || cJSON_GetObjectItemCaseSensitive(o,k)!=item)return false;
                if(strcmp(k,"plan_id") && strcmp(k,"parameter_revision") && strcmp(k,"prior_session") &&
                   strcmp(k,"device_id") && strcmp(k,"boot_id") && strcmp(k,"action"))return false;
            }
            c->op=CONTROL_WATER_LAUNCH;
            return integer(o,"plan_id",&c->args.pool_trial.plan_id,UINT32_MAX) && c->args.pool_trial.plan_id &&
                integer(o,"parameter_revision",&c->args.pool_trial.revision,UINT32_MAX) &&
                integer(o,"prior_session",&c->args.pool_trial.session,UINT32_MAX);
        }
        if(upload || !strcmp(action,"pool_trial_start")){
            c->op=upload?CONTROL_WATER_UPLOAD:CONTROL_POOL_TRIAL_START;
            uint32_t trial_id;
            if(!integer(o,"trial_id",&trial_id,WATER_COORD)||trial_id<1 ||
               (trial_id==WATER_COORD && !upload))return false;
            c->args.pool_trial.trial_id=(uint8_t)trial_id;
            const cJSON *water=cJSON_GetObjectItemCaseSensitive(o,"confirm_water");
            const cJSON *proof=cJSON_GetObjectItemCaseSensitive(o,"clearance_sha256");
            const cJSON *task=cJSON_GetObjectItemCaseSensitive(o,"water_task");
            if(upload && (!task || !water_trial(trial_id)))return false;
            if(task && !water_profile(trial_id))return false;
            if(water_profile(trial_id)){
                const char *required=upload?WATER_TASK_SHA256:WATER_CLEARANCE_SHA256;
                if(upload && cJSON_GetObjectItemCaseSensitive(task,"w480_beta_pct"))required=C5_PROOF;
                if(!cJSON_IsString(water) || strcmp(water->valuestring,WATER_PROTOCOL) ||
                   !cJSON_IsString(proof) || strcmp(proof->valuestring,required))return false;
                const cJSON *c4=cJSON_GetObjectItemCaseSensitive(o,"c4_sha256");
                bool endpoint=upload && (cJSON_GetObjectItemCaseSensitive(task,"grasp_c4_beta_pct") ||
                                         cJSON_GetObjectItemCaseSensitive(task,"w480_wrist_hz"));
                if(endpoint?(!cJSON_IsString(c4) || strcmp(c4->valuestring,C4_SHA)):c4!=NULL)return false;
                const cJSON *item;
                cJSON_ArrayForEach(item,o){
                    const char *k=item->string;
                    if(!k || cJSON_GetObjectItemCaseSensitive(o,k)!=item)return false;
                    if(strcmp(k,"c4_sha256") && strcmp(k,"trial_id") && strcmp(k,"confirm_water") && strcmp(k,"weight_mn") &&
                       strcmp(k,"wrist") && strcmp(k,"w4_extra_um") && strcmp(k,"water_task") &&
                       strcmp(k,"clearance_checked") && strcmp(k,"clearance_sha256") &&
                       strcmp(k,"parameter_revision") && strcmp(k,"prior_session") && strcmp(k,"boot_id") &&
                       strcmp(k,"device_id") && strcmp(k,"action"))return false;
                }
                if(!integer(o,"wrist",&c->args.pool_trial.wrist,WATER_OPEN))return false;
                c->args.pool_trial.w4_extra_um=0;
                if(c->args.pool_trial.wrist==WATER_OPEN){
                    if(!integer(o,"w4_extra_um",&c->args.pool_trial.w4_extra_um,WATER_W4_EXTRA_MAX_UM))return false;
                }else if(cJSON_GetObjectItemCaseSensitive(o,"w4_extra_um"))return false;
                const cJSON *checked=cJSON_GetObjectItemCaseSensitive(o,"clearance_checked");
                if((task || trial_id==WATER_DIRECT) ? checked!=NULL : !cJSON_IsTrue(checked))return false;
                if(!integer(o,"weight_mn",&c->args.pool_trial.weight_mn,task?150:95) ||
                   c->args.pool_trial.weight_mn<(task?20u:60u))return false;
                c->args.pool_trial.task=(water_task_t){0};
                if(task && (!decode_water_task(task,&c->args.pool_trial.task,upload) ||
                    (!upload && c->args.pool_trial.task.a_deg>water_amplitude(c->args.pool_trial.wrist,trial_id)) ||
                    !water_task_allowed(&c->args.pool_trial.task,trial_id,c->args.pool_trial.wrist,
                        c->args.pool_trial.weight_mn,c->args.pool_trial.w4_extra_um)))return false;
                if(!task && trial_id==WATER_DIRECT && !water_direct_preset(c->args.pool_trial.wrist,
                    c->args.pool_trial.weight_mn,c->args.pool_trial.w4_extra_um))return false;
                return water_clearance_valid(c->args.pool_trial.wrist,c->args.pool_trial.w4_extra_um) &&
                    integer(o,"parameter_revision",&c->args.pool_trial.revision,UINT32_MAX) &&
                    integer(o,"prior_session",&c->args.pool_trial.session,UINT32_MAX);
            }
            if(water || proof || cJSON_GetObjectItemCaseSensitive(o,"wrist") ||
               cJSON_GetObjectItemCaseSensitive(o,"w4_extra_um") || cJSON_GetObjectItemCaseSensitive(o,"w4_extra_mm") ||
               cJSON_GetObjectItemCaseSensitive(o,"clearance_checked") || trial_id>POOL_TRIAL_NEUTRAL ||
               !parameter_decode(cJSON_GetObjectItemCaseSensitive(o,"config"),&c->args.pool_trial.config))return false;
            const cJSON *confirm=cJSON_GetObjectItemCaseSensitive(o,"confirm_yaw_recheck");
            if(c->args.pool_trial.config.unified_yaw_recheck){
                if((trial_id!=1 && trial_id!=3) || !cJSON_IsTrue(confirm))return false;
            }else if(confirm)return false;
            const cJSON *force=cJSON_GetObjectItemCaseSensitive(o,"forward_force_demands_n");
            if(trial_id==POOL_TRIAL_SHORT_PROBE || trial_id==POOL_TRIAL_NEUTRAL){
                const char *required=trial_id==POOL_TRIAL_SHORT_PROBE?"short_8":"neutral_6";
                if(!cJSON_IsString(window) || strcmp(window->valuestring,required))return false;
            }else if(window)return false;
            if(pool_trial_probe(trial_id)){
                const motion_config_t *cfg=&c->args.pool_trial.config;
                if(force || !cJSON_IsString(axis) || !yaw_probe_config(cfg) ||
                   strcmp(axis->valuestring,cfg->unified_yaw_disable_eq?"DW":"EQ"))return false;
            }else if(axis)return false;
            if(c->args.pool_trial.trial_id==3){
                if(!cJSON_IsArray(force)||cJSON_GetArraySize(force)!=(int)POOL_TRIAL_FORWARD_LEVELS)return false;
                for(unsigned i=0;i<POOL_TRIAL_FORWARD_LEVELS;i++){const cJSON *v=cJSON_GetArrayItem(force,i);if(!cJSON_IsNumber(v)||!isfinite(v->valuedouble)||v->valuedouble<0.0||v->valuedouble>10.0)return false;c->args.pool_trial.forward_force_n[i]=(float)v->valuedouble;}
                if(!(c->args.pool_trial.forward_force_n[0]<c->args.pool_trial.forward_force_n[1]))return false;
            }
            return true;
        }
        if(!strcmp(action,"pool_trial_stop")){c->op=CONTROL_POOL_TRIAL_STOP;return true;}
        if(!strcmp(action,"pool_frequency")){
            double ms;c->op=CONTROL_POOL_FREQUENCY;
            if(!real(o,"sample_ms",&ms)||ms<1||ms>9007199254740991.||ms!=floor(ms))return false;
            c->args.pool.sample_ms=(uint64_t)ms;
            return integer(o,"session_id",&c->args.pool.session,UINT32_MAX)&&c->args.pool.session &&
                integer(o,"parameter_revision",&c->args.pool.revision,UINT32_MAX)&&c->args.pool.revision &&
                real(o,"frequency_hz",&c->args.pool.hz)&&c->args.pool.hz>=.65&&c->args.pool.hz<=.85;
        }
        if(!integer(o,"session_id",&c->args.update.session,UINT32_MAX)||!c->args.update.session)return false;
        if(!strcmp(action,"heartbeat")){c->op=CONTROL_MOTION_HEARTBEAT;return true;}
        c->op=CONTROL_MOTION_FREQUENCY;return !strcmp(action,"set_frequency")&&real(o,"frequency_hz",&c->args.update.value)&&
            c->args.update.value>0&&c->args.update.value<=3e38;
    }
    if(!strcmp(route,"/api/parameters")){
        if(!strcmp(action,"save")){c->op=CONTROL_PARAMETERS_SAVE;return integer(o,"revision",&c->args.number,UINT32_MAX)&&c->args.number;}
        c->op=CONTROL_PARAMETERS_APPLY;
        const cJSON *save=cJSON_GetObjectItemCaseSensitive(o,"save_nvs");
        if(save && !cJSON_IsBool(save))return false;
        c->args.parameters.save_nvs=cJSON_IsTrue(save);
        return !strcmp(action,"apply")&&integer(o,"revision",&c->args.parameters.revision,UINT32_MAX)&&c->args.parameters.revision&&
            parameter_decode(cJSON_GetObjectItemCaseSensitive(o,"config"),&c->args.parameters.config);
    }
    if(!strcmp(route,"/api/imu/mount")){c->op=CONTROL_MOUNT_SAVE;return vector(o,"angles_deg",c->args.mount,3,-360,360,false);}
    return false;
}

bool control_decode(const char *route,const cJSON *o,control_command_t *c)
{
    if(!route||!c||!cJSON_IsObject(o))return false;
    *c=(control_command_t){0};
    if(!strcmp(route,"/api/control")){
        const char *op=cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(o,"operation"));
        const cJSON *args=cJSON_GetObjectItemCaseSensitive(o,"arguments");
        static const char *const routes[]={
#define CONTROL_COMMAND(symbol,name,route,action) route,
#include "control_catalog.inc"
#undef CONTROL_COMMAND
        };
        static const char *const actions[]={
#define CONTROL_COMMAND(symbol,name,route,action) action,
#include "control_catalog.inc"
#undef CONTROL_COMMAND
        };
        if(!op || (strcmp(op,"stop") && has_wrist_options(o)))return false;
        for(unsigned i=0;i<CONTROL_OP_COUNT;i++)if(!strcmp(op,control_op_name(i)))return decode(routes[i],actions[i],args,c);
        return false;
    }
    const char *action=!strcmp(route,"/api/imu/mount")?"save":cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(o,"action"));
    return decode(route,action,o,c);
}
