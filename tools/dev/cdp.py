import asyncio, json, subprocess, time, urllib.request, websockets, os, sys
S=os.path.dirname(os.path.abspath(__file__))
p=subprocess.Popen(["google-chrome","--headless=new","--remote-debugging-port=9333","--no-first-run","--disable-gpu",
  f"--user-data-dir={S}/chrome","--window-size=1400,1000","http://192.168.7.137:8080/"],stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)
try:
    for _ in range(50):
        try: tabs=json.load(urllib.request.urlopen("http://127.0.0.1:9333/json")); break
        except Exception: time.sleep(0.2)
    ws_url=[t for t in tabs if t["type"]=="page"][0]["webSocketDebuggerUrl"]
    async def main():
        async with websockets.connect(ws_url, max_size=50_000_000) as ws:
            i=0
            async def call(m, **params):
                nonlocal i; i+=1; await ws.send(json.dumps({"id":i,"method":m,"params":params}))
                while True:
                    r=json.loads(await ws.recv())
                    if r.get("id")==i: return r
            for k in range(4):
                await asyncio.sleep(4)
                r=await call("Runtime.evaluate", expression="[...document.querySelectorAll('.lbl')].map(e=>e.textContent).join('\\n')+'\\n'+document.getElementById('off').textContent")
                print(r["result"]["result"].get("value"), "\n--")
            r=await call("Page.captureScreenshot")
            import base64; open(f"{S}/viewer.png","wb").write(base64.b64decode(r["result"]["data"]))
    asyncio.run(main())
finally:
    p.terminate()
