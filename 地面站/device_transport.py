"""One persistent board socket, bounded requests and priority for commands."""
import http.client
import json
import threading
import time
from collections import deque
from urllib.parse import urlsplit
from control_client import ControlClient
from control_catalog import operation
from pool_download import decode_binary_page
from movement_wire import decode_page as decode_motion_page


class BoardHTTPError(RuntimeError):
    def __init__(self,status,data):
        self.status=status;self.data=data
        super().__init__(f'主板 HTTP {status}: '+str(data.get('receipt',{}).get('result') or data.get('error') or data)[:160])


class BoardLink:
    def __init__(self, url):
        self.url=url;self.condition=threading.Condition();self.busy=False
        self.commands_waiting=0;self.connection=None;self.retired=False
        self.requests=0;self.errors=0;self.last_ms=0;self.last_error=''
        self.stop_waiting=0;self.stop_generation=0;self.cancelled=0;self.samples=deque(maxlen=64);self.last_received=0

    def __call__(self, endpoint, payload=None, timeout=3, *, priority=False, expected_stop_generation=None):
        posting=payload is not None
        actual_stop=posting and (payload.get('operation')=='stop' or payload.get('action')=='stop')
        urgent=actual_stop
        command=posting or priority
        if actual_stop:
            with self.condition:
                if self.retired: raise RuntimeError('主板连接已切换')
                self.stop_generation+=1
                self.condition.notify_all()
            return self._stop_connection(endpoint,payload,timeout)
        deadline=time.monotonic()+timeout
        with self.condition:
            generation=self.stop_generation
            if expected_stop_generation is not None and generation != expected_stop_generation:
                raise RuntimeError('等待发送的命令已被停止请求取消')
            if command:self.commands_waiting+=1
            if urgent:self.stop_waiting+=1
            self.condition.notify_all()
            try:
                while self.busy or (not urgent and self.stop_waiting) or (not command and self.commands_waiting):
                    if self.retired:raise RuntimeError('主板连接已切换')
                    remaining=deadline-time.monotonic()
                    if remaining<=0:raise TimeoutError('主板通信队列繁忙')
                    self.condition.wait(remaining)
                if self.retired:raise RuntimeError('主板连接已切换')
                if posting and not urgent and generation!=self.stop_generation:
                    self.cancelled+=1;raise RuntimeError('等待发送的命令已被停止请求取消')
                self.busy=True
            finally:
                if command:self.commands_waiting-=1
                if urgent:self.stop_waiting-=1
                self.condition.notify_all()
        started=time.perf_counter();success=False
        try:
            parsed=urlsplit(self.url)
            if self.connection is None:
                self.connection=http.client.HTTPConnection(parsed.hostname,parsed.port or 80,timeout=timeout)
            self.connection.timeout=timeout
            if self.connection.sock:self.connection.sock.settimeout(timeout)
            self.connection.request('POST' if posting else 'GET',endpoint,
                body=json.dumps(payload) if posting else None,
                headers={'Content-Type':'application/json','Connection':'keep-alive'})
            response=self.connection.getresponse();body=response.read(1_048_577)
            if len(body)>1_048_576:raise ValueError('设备响应超过限制')
            try:
                if (response.status == 200 and endpoint.startswith('/api/eyes/frames?') and
                        response.getheader('Content-Type', '').startswith('application/octet-stream')):
                    from joint_capture import decode_optical_binary_batch
                    data = decode_optical_binary_batch(body)
                elif (response.status == 200 and endpoint.startswith('/api/pool-sample?') and
                        response.getheader('Content-Type', '').startswith('application/octet-stream')):
                    data = decode_binary_page(body, response.getheader('X-Pool-Page'))
                elif (response.status == 200 and endpoint.startswith('/api/movement-log?') and
                        response.getheader('Content-Type','').startswith('application/octet-stream')):
                    data = decode_motion_page(body, response.getheader('X-Motion-Page'))
                else:
                    data = json.loads(body)
            except ValueError:
                if response.status!=200:raise BoardHTTPError(response.status,{'error':body.decode('utf-8',errors='replace')[:160]})
                raise
            if not isinstance(data,dict):raise ValueError('设备响应应为 JSON 对象')
            if response.status not in (200,202):raise BoardHTTPError(response.status,data)
            self.last_error=''
            success=True;self.last_received=time.monotonic()
            return data
        except Exception as error:
            self.errors+=1;self.last_error=str(error)
            if self.connection:self.connection.close()
            self.connection=None
            raise  # An ambiguous POST is never retried.
        finally:
            self.requests+=1;self.last_ms=round((time.perf_counter()-started)*1000,1)
            with self.condition:
                self.samples.append((success,self.last_ms))
                if self.retired and self.connection:
                    self.connection.close();self.connection=None
                self.busy=False;self.condition.notify_all()

    def _stop_connection(self, endpoint, payload, timeout):
        """停止使用独立短连接；不等候正常连接上的慢请求。"""
        parsed=urlsplit(self.url)
        connection=http.client.HTTPConnection(parsed.hostname,parsed.port or 80,timeout=timeout)
        try:
            connection.request('POST',endpoint,body=json.dumps(payload),
                               headers={'Content-Type':'application/json','Connection':'close'})
            response=connection.getresponse();body=response.read(1_048_577)
            if len(body)>1_048_576: raise ValueError('设备响应超过限制')
            try: data=json.loads(body)
            except ValueError:
                if response.status not in (200,202): raise BoardHTTPError(response.status,{'error':body.decode('utf-8',errors='replace')[:160]})
                raise
            if not isinstance(data,dict): raise ValueError('设备响应应为 JSON 对象')
            if response.status not in (200,202): raise BoardHTTPError(response.status,data)
            return data
        finally:
            connection.close()

    def retire(self):
        with self.condition:
            self.retired=True
            if not self.busy and self.connection:
                self.connection.close();self.connection=None
            self.condition.notify_all()


class DeviceTransport:
    movement_binary=True

    def __init__(self, fallback):
        self.fallback=fallback;self.link=None;self.command_client=None

    def bind(self, url, device_id='', control_protocol=''):
        if self.link is None or self.link.url!=url:
            previous=self.link;self.link=BoardLink(url)
            self.command_client=None
            if previous:previous.retire()
        if control_protocol=='dumbo_control_v1':
            if self.command_client is None or self.command_client.device_id!=device_id:
                self.command_client=ControlClient(self.link,device_id)
        else:self.command_client=None

    def close(self):
        previous=self.link;self.link=None;self.command_client=None
        if previous:previous.retire()

    def __call__(self, url, endpoint, payload=None, timeout=3, *, priority=True):
        link=self.link
        if link is not None and link.url==url:
            if self.command_client and payload is not None and operation(endpoint,payload):
                if self.command_client.fast_state is not None:
                    return self.command_client.send_fast(endpoint,payload,timeout)
                return self.command_client.send(endpoint,payload,timeout)
            return link(endpoint,payload,timeout,priority=priority)
        return self.fallback(url,endpoint,payload,timeout)

    def snapshot(self):
        link=self.link
        if link is None:return {}
        with link.condition:samples=list(link.samples)
        good=[ms for ok,ms in samples if ok]
        return {'requests':link.requests,'errors':link.errors,'last_request_ms':link.last_ms,
            'last_error':link.last_error,'commands_waiting':link.commands_waiting,'cancelled':link.cancelled,
            'sample_count':len(samples),'success_percent':round(100*len(good)/len(samples),1) if samples else None,
            'mean_rtt_ms':round(sum(good)/len(good),1) if good else None,
            'max_rtt_ms':round(max(good),1) if good else None,
            'receive_age_ms':round((time.monotonic()-link.last_received)*1000) if link.last_received else None,
            'control':self.command_client.snapshot() if self.command_client else {'protocol':'legacy'}}

    def reconcile(self):
        if self.command_client:self.command_client.reconcile()
