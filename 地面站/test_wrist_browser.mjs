import assert from 'node:assert/strict';
import {createRequire} from 'node:module';
import {readFileSync} from 'node:fs';
import {tmpdir} from 'node:os';
import {join} from 'node:path';
const {chromium}=createRequire(import.meta.url)('playwright');
const url=new URL(process.argv[2]||'http://127.0.0.1:8876/#wrist');
assert.equal(url.hostname,'127.0.0.1');
const browser=await chromium.launch({headless:true,executablePath:process.env.CHROMIUM_PATH});
try {
  for (const width of [1440,390,320]) {
    const page=await browser.newPage({viewport:{width,height:width>400?940:844}});
    page.setDefaultTimeout(5000);
    const errors=[];
    page.on('pageerror',e=>errors.push(e.message));
    await page.route('**/*',route=>{
      const req=route.request(), u=new URL(req.url());
      if (u.origin!==url.origin || (req.method()!=='GET' && u.pathname!=='/gcs/api/view')) {
        errors.push(req.method()+' '+u.pathname);
        return route.abort();
      }
      return route.continue();
    });
    await page.goto(url.href);
    const metrics=page.locator('.wt-metrics'),mode=name=>page.locator('[data-mode="'+name+'"]').click();
    const check=async name=>{
      await metrics.waitFor();
      const sizes=await page.evaluate(()=>({
        overflow:document.documentElement.scrollWidth-innerWidth,
        pixels:Array.from(document.querySelectorAll('#wt-result canvas'),c=>{
          const d=c.getContext('2d').getImageData(0,0,c.width,c.height).data;
          let n=0;
          for(let i=0;i<d.length;i+=4) if(d[i+3]>130&&Math.abs(d[i]-d[i+2])>45)n++;
          return n;
        })
      }));
      console.log(width,name,JSON.stringify(sizes));
      assert.equal(sizes.overflow,0);
      assert.ok(sizes.pixels.length && sizes.pixels.every(n=>n>60));
    };
    await check('depth');
    await page.screenshot({path:join(tmpdir(),'wrist-'+width+'.png'),fullPage:true});
    assert.match(await metrics.innerText(),/1 次/);
    await page.locator('#wt-result canvas').first().hover();
    assert.match(await page.locator('#wt-point').innerText(),/腕力/);
    await page.fill('[name=enter]','24');
    await metrics.getByText('0 次').waitFor();
    await page.fill('[name=open]','300');
    await page.locator('#wt-result [role=alert]').waitFor();
    assert.ok(await page.isDisabled('#wt-csv'));
    await page.click('#wt-reset');
    await page.selectOption('#wt-preset','startup');
    assert.match(await metrics.innerText(),/0 次/);
    await page.fill('[name=enter]','14');
    await metrics.getByText('1 次').waitFor();
    await page.click('#wt-reset');
    await page.selectOption('#wt-preset','strong');
    assert.match(await page.locator('#wt-result').innerText(),/比纯鳍慢/);
    await mode('fin'); await check('fin');
    await mode('grip'); await check('grip');
    await mode('bench'); await check('bench');
    assert.match(await metrics.innerText(),/544.5 ms/);
    await page.selectOption('[name=curve]','smooth');
    await page.click('#wt-transfer');
    assert.equal(await page.inputValue('[name=close]'),'545');
    assert.equal(await page.inputValue('[name=open]'),'1106');
    await check('transfer');
    const download=async id=>{
      const file=page.waitForEvent('download');
      await page.click('#wt-'+id);
      return readFileSync(await (await file).path());
    };
    const buf=await download('export');
    assert.equal(JSON.parse(buf).close,545);
    assert.equal((await download('csv')).toString().split('\n').length,4002);
    await page.click('#wt-reset');
    await page.setInputFiles('#wt-file',{name:'params.json',mimeType:'application/json',buffer:buf});
    await page.waitForFunction(()=>document.querySelector('[name=close]').value==='545');
    await page.reload();
    await metrics.waitFor();
    assert.equal(await page.inputValue('[name=close]'),'545');
    await page.click('[data-page=motion]');
    await page.click('a[href="#wrist"]');
    await check('return');
    assert.deepEqual(errors,[]);
    await page.close();
  }
} finally {await browser.close();}
