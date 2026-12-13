"""Manual browser acceptance. No production dataset is included in the repo."""
import os,sys,threading,socket,time
from pathlib import Path
import uvicorn
from playwright.sync_api import sync_playwright

def main():
    from backend.app import app
    sock=socket.socket()
    sock.bind(('127.0.0.1',0))
    server=uvicorn.Server(uvicorn.Config(app,log_level='error'))
    thread=threading.Thread(target=server.run,kwargs={'sockets':[sock]},daemon=True)
    thread.start()
    out=Path(os.environ.get('SIGNAL_OUTPUT','.local'))
    out.mkdir(exist_ok=True)
    try:
        with sync_playwright() as pw:
            browser=pw.chromium.launch(channel='chrome',headless=True)
            page=browser.new_page(viewport={'width':1540,'height':920})
            page.set_default_timeout(18000)
            errors=[]
            page.on('pageerror',lambda e:errors.append(str(e)))
            page.on('console',lambda m:print('browser',m.text[:200]) if m.type=='error' else None)
            page.goto(f'http://127.0.0.1:{sock.getsockname()[1]}')
            page.locator('input[type=file]').first.set_input_files(os.environ['SIGNAL_REFERENCE'])
            page.wait_for_selector('.js-plotly-plot .scatterlayer .trace')
            assert page.locator('.leaf').count()==24
            page.wait_for_timeout(400)
            page.screenshot(path=str(out/'signals.png'))
            page.get_by_role('button',name='Variance',exact=True).click()
            page.wait_for_selector('.js-plotly-plot .scatterlayer .trace')
            page.wait_for_timeout(300)
            page.screenshot(path=str(out/'variance.png'))
            page.get_by_role('button',name='Statistics',exact=True).click()
            page.wait_for_selector('td')
            page.get_by_role('button',name='Residuals',exact=True).click()
            page.wait_for_selector('.scatterlayer .trace')
            page.get_by_role('button',name='Frequency Analysis').click()
            page.get_by_text('Irregular or missing',exact=False).first.wait_for()
            page.get_by_text('Linear resample').click()
            page.wait_for_selector('.scatterlayer .trace')
            page.get_by_role('button',name='Anomalies').click()
            page.wait_for_selector('td')
            page.locator('td').first.click()
            page.wait_for_timeout(500)
            page.screenshot(path=str(out/'anomalies.png'))
            page.get_by_role('button',name='Test bench').click()
            page.get_by_role('button',name='Generate signal').click()
            page.wait_for_selector('.scatterlayer .trace')
            page.get_by_text('Synthetic · Sine',exact=True).first.wait_for()
            assert not errors,errors
            print('Browser passed')
            browser.close()
    finally:
        server.should_exit=True
        thread.join(timeout=4)
if __name__=='__main__':main()