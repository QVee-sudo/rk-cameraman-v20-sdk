import http from 'node:http';
import {readFile,realpath,stat} from 'node:fs/promises';
import {resolve,extname,sep} from 'node:path';
import {fileURLToPath} from 'node:url';
const TYPES={'.html':'text/html; charset=utf-8','.js':'text/javascript; charset=utf-8','.mjs':'text/javascript; charset=utf-8','.css':'text/css; charset=utf-8','.json':'application/json; charset=utf-8','.png':'image/png','.svg':'image/svg+xml','.u16':'application/octet-stream'};

export function createViewerServer(root,{onRequest=()=>{}}={}) {
  root=resolve(root);
  return http.createServer(async(req,res)=>{
    onRequest();res.setHeader('Cache-Control','no-store');res.setHeader('X-Content-Type-Options','nosniff');res.setHeader('Cross-Origin-Resource-Policy','same-origin');
    res.setHeader('Content-Security-Policy',"default-src 'self'; img-src 'self' data: blob:; style-src 'self'; script-src 'self'; connect-src 'self'; object-src 'none'; frame-ancestors 'none'");
    if(!['GET','HEAD'].includes(req.method)){res.writeHead(405,{'Allow':'GET, HEAD'});res.end('Read-only viewer');return;}
    try {
      const pathname=decodeURIComponent(new URL(req.url,'http://127.0.0.1').pathname);
      const path=resolve(root,`.${pathname==='/'?'/index.html':pathname}`);
      if(path!==root&&!path.startsWith(root+sep))throw new Error('Outside bundle');
      const actual=await realpath(path),actualRoot=await realpath(root);
      if(!actual.startsWith(actualRoot+sep)||!(await stat(actual)).isFile())throw new Error('Not a bundle file');
      const bytes=await readFile(actual);res.setHeader('Content-Type',TYPES[extname(actual)]||'application/octet-stream');res.setHeader('Content-Length',bytes.length);res.writeHead(200);res.end(req.method==='HEAD'?undefined:bytes);
    } catch {res.writeHead(404);res.end('Not found');}
  });
}
async function main(){
  const args=process.argv.slice(2),option=(name,fallback)=>{const i=args.indexOf(name);return i<0?fallback:args[i+1];};
  const root=resolve(option('--dir','artifacts/experiment-viewer/p23')),port=Number(option('--port','8091'));
  const manifest=JSON.parse(await readFile(resolve(root,'manifest.json'),'utf8'));if(!['experiment-viewer/1','experiment-diagnosis/1','experiment-stability/1'].includes(manifest.schema))throw new Error('不是实验回放包');
  let last=Date.now();const server=createViewerServer(root,{onRequest:()=>{last=Date.now();}});
  await new Promise((ok,no)=>{server.once('error',no);server.listen(port,'127.0.0.1',ok);});
  const origin=`http://127.0.0.1:${server.address().port}/`;console.log(`实验结果回放：${origin}\n只读本地服务；闲置30分钟或运行2小时后自动关闭。Ctrl+C立即关闭。`);
  const timer=setInterval(()=>{if(Date.now()-last>30*60*1000){console.log('闲置关闭');server.close();clearInterval(timer);}},15000);timer.unref();
  const lifetime=setTimeout(()=>{console.log('达到本地预览时限');server.close();clearInterval(timer);},2*60*60*1000);lifetime.unref();
  for(const signal of ['SIGINT','SIGTERM'])process.once(signal,()=>{clearInterval(timer);clearTimeout(lifetime);server.close();});
}
if(process.argv[1]&&resolve(process.argv[1])===fileURLToPath(import.meta.url))main().catch(e=>{console.error(`查看器启动失败：${e.message}`);process.exitCode=1;});
