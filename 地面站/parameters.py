"""Parameter transaction service: draft, board RAM and board NVS are distinct."""
import copy
import hashlib
import json
import re
from parameter_contract import SCHEMA, defaults, validate, same, with_recovery_defaults
from motion import SYMMETRIC_CALIBRATION_FIELDS, recovery_wire_config
from installation import HARDWARE_FIELDS, preserve_hardware

class ParameterService:
    def __init__(self,app):self.app=app
    def revision(self):
        return hashlib.sha256(json.dumps(self.app.motion.draft,sort_keys=True).encode()).hexdigest()[:16]
    def board(self):
        a=self.app
        url=a.require_live()
        data=a.transport(url,'/api/parameters',timeout=3)
        if data.get('device_id')!=a.device_id or data.get('parameter_schema')!=SCHEMA['schema_version']:
            raise RuntimeError('参数接口身份或版本不匹配，需要 0.8.0 固件')
        a.motion.accept(data,a.server.monitor)
        return data
    def snapshot(self):
        board=self.app.motion.snapshot()
        draft=preserve_hardware(self.app.motion.draft,board.get('config',{}))
        profiles=self.app.workspace.store.load('parameter_profiles',{})
        for profile in profiles.values():
            # Old full presets remain readable, but installation values come
            # exclusively from this device, never from the selected trial.
            profile['config']=preserve_hardware({**defaults(),**profile['config']},draft)
            profile['config']['unified_yaw_recheck']=False
        return dict(schema=SCHEMA,draft=draft,draft_revision=self.revision(),
                    profiles=profiles,board=board,installation_fields=list(HARDWARE_FIELDS))
    def command(self,body):
        action=body.get('action');a=self.app
        if action=='read':
            board=self.board()
            return {**self.snapshot(),'board':board}
        if body.get('draft_revision')!=self.revision():raise RuntimeError('草稿已被其他页面修改，请重新读取后合并')
        if action=='draft':
            a.motion.save(validate(body.get('config')));return self.snapshot()
        if action=='profile':
            name=body.get('name','').strip()
            if not re.fullmatch(r'[\w\-\u4e00-\u9fff ]{1,48}',name):raise ValueError('方案名称需要 1～48 个汉字、字母、数字、空格或短横线')
            config=validate(body.get('config'))
            profiles=a.workspace.store.load('parameter_profiles',{})
            profiles[name]=dict(schema_version=SCHEMA['schema_version'],
                                config={k:v for k,v in config.items() if k not in HARDWARE_FIELDS})
            a.workspace.store.save('parameter_profiles',profiles)
            return self.snapshot()
        if action not in ('apply','save','save_nvs','save_hardware','load_board'):raise ValueError('未知参数操作')
        hardware_write=action=='save_hardware'
        if hardware_write:action='save_nvs'
        epoch=a.server.stop_epoch
        current=self.board()
        if any(body.get(k)!=current.get(k) for k in ('device_id','boot_id','parameter_revision')):
            raise RuntimeError('主板、启动会话或参数修订已改变，请重新读取')
        if current.get('pool_trial_id') in (5,6,7,10,11,12,13,14,15) and current.get('pool_trial_state') in ('waiting_placement','running','centering'):
            raise RuntimeError('自动辨识尚未停机，临时参数不能写入主板或载入草稿')
        board_config=with_recovery_defaults(current['config'])
        if action=='load_board':
            draft=copy.deepcopy(board_config)
            draft['unified_yaw_recheck']=False
            for key in SYMMETRIC_CALIBRATION_FIELDS:
                draft.setdefault(key, defaults()[key])
            a.motion.save(validate(draft));return {**self.snapshot(),'board':current}
        if board_config['unified_yaw_recheck']:
            raise RuntimeError('主动复核池试期间不能改写参数')
        if any(k not in current.get('config',{}) for k in ('pwm_half_span_us','flap_total_deg')):
            raise RuntimeError('参数写入需要主板 0.8.3-n8r8 或更新的对称舵机标定固件；尚未写入任何参数')
        config=validate(body.get('config')) if action in ('apply','save_nvs') else validate(board_config)
        if hardware_write:
            # An explicit installation save changes only installation fields.
            config=validate(preserve_hardware(board_config,config))
        else:
            config=validate(preserve_hardware(config,current['config']))
        config=recovery_wire_config(config,current)
        if action in ('save','save_nvs') and (current.get('active') or current.get('pwm_enabled')):
            raise RuntimeError('保存到主板前请先停止 PWM；运行中可应用参数到 RAM')
        a.workspace.store.save('parameter_backup_'+a.device_id,current)
        if epoch!=a.server.stop_epoch:raise RuntimeError('已被停止请求取消')
        is_new=bool(getattr(a,'board_session',None) and a.board_session.mode=='new')
        payload=dict(action='apply' if action=='save_nvs' else action,device_id=a.device_id,boot_id=current['boot_id'],revision=current['parameter_revision'])
        if action in ('apply','save_nvs'):payload['config']=config
        if action=='save_nvs' and is_new:payload['save_nvs']=True
        result=a.transport(a.server.monitor.url,'/api/parameters',payload,timeout=4)
        if result.get('accepted') is not True:raise RuntimeError('主板拒绝参数事务')
        check=self.board()
        if check.get('boot_id')!=current['boot_id'] or (not is_new and check.get('parameter_revision')!=result.get('parameter_revision')) or not same(config,check.get('config',{})):
            raise RuntimeError('参数写后独立读回不一致；请读取当前状态，不会自动重发')
        if action=='save_nvs' and not is_new:
            if epoch!=a.server.stop_epoch:raise RuntimeError('已被停止请求取消；参数已应用但尚未保存')
            saved=a.transport(a.server.monitor.url,'/api/parameters',dict(action='save',device_id=a.device_id,boot_id=check['boot_id'],revision=check['parameter_revision']),timeout=4)
            if saved.get('accepted') is not True:raise RuntimeError('参数已应用但保存未确认')
            check=self.board()
            if check.get('boot_id')!=current['boot_id'] or not same(config,check.get('config',{})):
                raise RuntimeError('保存后的独立读回不一致')
        if action in ('save','save_nvs') and check.get('parameters_saved') is not True:raise RuntimeError('NVS 保存未确认')
        if action in ('apply','save_nvs'):a.motion.save(with_recovery_defaults(check['config']))
        a.workspace.event('参数已应用' if action=='apply' else '参数已保存到主板',detail=f"修订 {check['parameter_revision']}；独立读回通过")
        return {**self.snapshot(),'board':check}
