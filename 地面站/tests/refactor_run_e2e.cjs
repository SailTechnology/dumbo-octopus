const { spawn } = require('child_process');
const http = require('http');
const path = require('path');
const scratch = process.env.DUMBO_TEST_SCRATCH || 'H:\\Temp\\Codex\\小飞象章鱼仿生\\refactor_20261130';
const env = { ...process.env, DUMBO_TEST_SCRATCH: scratch, TEMP: scratch, TMP: scratch, PYTHONDONTWRITEBYTECODE: '1' };
const installation = process.argv.includes('--installation');
const protocol = process.argv.includes('--protocol') || installation;
const fixtureName = protocol ? 'refactor_protocol_fixture.py' : 'refactor_fixture_app.py';
const testName = installation ? 'installation_e2e.cjs' : protocol ? 'refactor_protocol_e2e.cjs' : 'refactor_real_app.cjs';
const fixture = spawn(env.DUMBO_TEST_PYTHON || 'python', ['-X', 'utf8', path.join(__dirname, fixtureName)], { env, stdio: ['ignore', 'pipe', 'pipe'] });
let output = '';
fixture.stderr.on('data', chunk => process.stderr.write(chunk));
function stopServer() {
  return new Promise(resolve => {
    const request = http.request('http://127.0.0.1:18870/api/shutdown', { method: 'POST', headers: { 'Content-Type': 'application/json' } }, response => { response.resume(); response.on('end', resolve); });
    request.on('error', resolve); request.setTimeout(2000, () => request.destroy()); request.end('{}');
  });
}
(async () => {
  try {
    await new Promise((resolve, reject) => {
      const timer = setTimeout(() => reject(Error('测试服务启动超时')), 15000);
      fixture.stdout.on('data', chunk => { output += chunk; if (output.includes('READY')) { clearTimeout(timer); resolve(); } });
      fixture.once('error', error => { clearTimeout(timer); reject(error); });
      fixture.once('exit', code => { clearTimeout(timer); reject(Error('测试服务提前退出: ' + code)); });
    });
    const result = await new Promise((resolve, reject) => {
      const test = spawn(process.execPath, [path.join(__dirname, testName)], { env, stdio: 'inherit' });
      test.once('error', reject); test.once('exit', code => resolve(code));
    });
    if (result !== 0) process.exitCode = result || 1;
  } catch (error) { console.error(error); process.exitCode = 1; }
  finally {
    if (output.includes('READY')) await stopServer();
    if (fixture.exitCode === null) {
      await Promise.race([new Promise(resolve => fixture.once('exit', resolve)), new Promise(resolve => setTimeout(resolve, 3000))]);
      if (fixture.exitCode === null) fixture.kill();
    }
  }
})();
