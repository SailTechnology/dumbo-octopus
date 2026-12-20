#include <string.h>
#include "control_command.h"
#include "servo_test.h"
#include "fin_bench.h"

static control_snapshot_t state={.revision=1,.mode="idle"};
static struct { bool used; uint8_t digest[32]; control_receipt_t receipt; } history[CONTROL_RECEIPTS];
static unsigned history_next;
static const char *const names[]={
#define CONTROL_COMMAND(symbol,name,route,action) name,
#include "control_catalog.inc"
#undef CONTROL_COMMAND
};

const char *control_op_name(control_op_t op)
{return (unsigned)op<CONTROL_OP_COUNT?names[op]:"invalid";}

void control_invalidate_locked(void)
{
    /* Exhaustion requires a new boot; never wrap back to an old command token. */
    if(state.revision<UINT32_MAX)++state.revision;
}

static esp_err_t apply(const control_command_t *c)
{
    switch(c->op){
    case CONTROL_STOP:return servo_test_stop("manual_control_stop");
    case CONTROL_SERVO_SET:return servo_test_set_channel(c->args.servo.servo,c->args.servo.pulse_us);
    case CONTROL_SERVO_ENABLE:case CONTROL_SERVO_MOVE:
        if(c->args.servo.probe)return servo_probe_command(c->args.servo.servo,c->op==CONTROL_SERVO_ENABLE,
            c->args.servo.pulse_us,c->args.servo.lease_ms,c->args.servo.contact_a);
        return servo_test_command_channel(c->args.servo.servo,c->op==CONTROL_SERVO_ENABLE,c->args.servo.pulse_us,0);
    case CONTROL_GROUP_ENABLE:case CONTROL_GROUP_MOVE:return servo_group_command(c->op==CONTROL_GROUP_ENABLE,c->args.pulses,0);
    case CONTROL_GROUP_TEST:return servo_group_test_start();
    case CONTROL_AIR_DIRECTION:return servo_air_direction(c->args.air.servo,c->args.air.revision,
        c->args.air.parameter_revision);
    case CONTROL_SWEEP_START:return servo_program_start(c->args.sweep.servo,&c->args.sweep.config,
        c->args.sweep.seconds,c->args.sweep.seconds_down,c->args.sweep.hold_a,c->args.sweep.hold_b,
        c->args.sweep.revision);
    case CONTROL_SWEEP_SPEED:return servo_program_set_speed(c->args.update.session,c->args.update.revision,
        c->args.update.value,c->args.update.value_down,c->args.update.hold_a,c->args.update.hold_b);
    case CONTROL_MOTION_START:return servo_motion_start(&c->args.parameters.config);
    case CONTROL_WATER_UPLOAD:
        return servo_water_upload(&(water_plan_t){
            .id=c->args.pool_trial.trial_id,.wrist=c->args.pool_trial.wrist,
            .weight_mn=c->args.pool_trial.weight_mn,.w4_extra_um=c->args.pool_trial.w4_extra_um,
            .revision=c->args.pool_trial.revision,.session=c->args.pool_trial.session,
            .task=c->args.pool_trial.task});
    case CONTROL_WATER_LAUNCH:
        return servo_water_launch(c->args.pool_trial.plan_id,c->args.pool_trial.revision,c->args.pool_trial.session);
    case CONTROL_POOL_TRIAL_START:
        if(water_profile(c->args.pool_trial.trial_id))
            return servo_water_task_start(c->args.pool_trial.trial_id,c->args.pool_trial.wrist,c->args.pool_trial.weight_mn,
                c->args.pool_trial.w4_extra_um,c->args.pool_trial.revision,c->args.pool_trial.session,
                c->args.pool_trial.task.enabled?&c->args.pool_trial.task:NULL);
        return servo_pool_trial_start(c->args.pool_trial.trial_id,
        &c->args.pool_trial.config,c->args.pool_trial.forward_force_n);
    case CONTROL_POOL_TRIAL_STOP:return servo_test_stop("pool_trial_manual_stop");
    case CONTROL_MOTION_FREQUENCY:return servo_motion_set_frequency(c->args.update.session,(float)c->args.update.value);
    case CONTROL_POOL_FREQUENCY:return servo_pool_frequency(c->args.pool.session,c->args.pool.revision,c->args.pool.sample_ms,(float)c->args.pool.hz);
    case CONTROL_MOTION_HEARTBEAT:return servo_motion_refresh(c->args.update.session);
    case CONTROL_PARAMETERS_APPLY:return c->args.parameters.save_nvs ?
        servo_parameters_apply_save(&c->args.parameters.config,c->args.parameters.revision) :
        servo_parameters_apply(&c->args.parameters.config,c->args.parameters.revision);
    case CONTROL_PARAMETERS_SAVE:return servo_parameters_save(c->args.number);
    case CONTROL_MOUNT_SAVE:return servo_imu_mount_save(c->args.mount);
    case CONTROL_CURRENT_LIMITS:return servo_group_configure(c->args.guard.limits,c->args.guard.hold_ms);
    case CONTROL_FAULT_RESET:return servo_group_reset_fault();
    case CONTROL_CURRENT_ENABLE:return servo_group_set_current_protection(c->args.enabled);
    case CONTROL_POWER_MODE:return servo_group_set_external_supply(c->args.enabled);
    case CONTROL_PWM_FREQUENCY:return servo_group_set_pwm_frequency(c->args.number);
    default:return ESP_ERR_INVALID_ARG;
    }
}

esp_err_t control_execute(const control_command_t *c,control_receipt_t *r)
{
    if(!r)return ESP_ERR_INVALID_ARG;
    *r=(control_receipt_t){.error=ESP_ERR_INVALID_ARG,.result="invalid_command",.phase="rejected"};
    if(!c || (unsigned)c->op>=CONTROL_OP_COUNT || !memchr(c->id,0,sizeof(c->id)))return r->error;
    r->op=c->op;memcpy(r->id,c->id,sizeof(r->id));
    if(!servo_control_enter()){r->error=ESP_ERR_INVALID_STATE;r->result="not_ready";return r->error;}
    r->revision=state.revision;
    if(c->id[0])for(unsigned i=0;i<CONTROL_RECEIPTS;i++)if(history[i].used && !strcmp(c->id,history[i].receipt.id)){
        if(c->op==history[i].receipt.op && !memcmp(c->digest,history[i].digest,32)){
            *r=history[i].receipt;r->duplicate=true;++state.duplicates;
        }else{r->error=ESP_ERR_INVALID_ARG;r->result="command_id_conflict";++state.rejected;}
        servo_control_leave();return r->error;
    }
    /* Staged tasks have their own single-use plan ID, cleared on STOP.
     * Keep delayed direct actuator commands fenced after STOP or a fault. */
    bool unversioned=c->op==CONTROL_WATER_UPLOAD || c->op==CONTROL_WATER_LAUNCH ||
        (c->expected_revision==0 && (c->op==CONTROL_SERVO_SET || c->op==CONTROL_MOTION_FREQUENCY ||
         c->op==CONTROL_SWEEP_SPEED || c->op==CONTROL_PARAMETERS_APPLY));
    if(c->op!=CONTROL_STOP && (!c->id[0] || (!unversioned && c->expected_revision!=state.revision) || state.revision==UINT32_MAX)){
        r->error=ESP_ERR_INVALID_STATE;r->result="stale_control_revision";++state.rejected;
        servo_control_leave();return r->error;
    }
    r->error=c->op!=CONTROL_STOP && fin_bench_live()?ESP_ERR_INVALID_STATE:apply(c);
    /* Rejected operations leave the control state revision unchanged. */
    if(r->error==ESP_OK)control_invalidate_locked();
    r->revision=state.revision;
    r->result=r->error==ESP_OK?"applied":r->error==ESP_ERR_INVALID_ARG?"invalid_arguments":"state_rejected";
    if(r->error!=ESP_OK && (c->op==CONTROL_STOP || c->op==CONTROL_POOL_TRIAL_STOP))
        r->result="pwm_stop_unconfirmed";
    r->phase=r->error==ESP_OK?"completed":"rejected";
    if(r->error==ESP_OK)++state.accepted;else ++state.rejected;
    state.last=*r;
    if(c->id[0]){
        history[history_next].used=true;history[history_next].receipt=*r;
        memcpy(history[history_next].digest,c->digest,32);history_next=(history_next+1)%CONTROL_RECEIPTS;
    }
    servo_control_leave();return r->error;
}

void control_get(control_snapshot_t *s)
{
    if(!s)return;
    *s=(control_snapshot_t){.mode="unavailable"};
    if(!servo_control_enter())return;
    servo_test_snapshot_t output;servo_test_get(&output);
    servo_group_snapshot_t group;servo_group_get(&group);
    motion_snapshot_t motion;servo_motion_get(&motion);
    servo_program_snapshot_t sweep;servo_program_get(&sweep);
    state.ready=output.ready;state.pwm_enabled=output.enabled;state.locked_out=output.locked_out;
    state.mode=output.locked_out?"locked":sweep.active?"sweep":motion.active?"motion":
        group.group_active?"group":output.enabled?"manual":"idle";
    *s=state;servo_control_leave();
}
