function file = phase26_browser(study)
% Export actual 5 Hz poses without using MATLAB figures, WebGL or timers.
% From the extracted project root: file = phase26_browser(study26);
root=fileparts(mfilename('fullpath'));
addpath(fullfile(root,'visualization'),fullfile(root,'utilities'),'-begin');
s=study.scene;
D.t=s.t(:); D.dt=D.t(2)-D.t(1);
assert(D.t(1)==0 && max(abs(diff(D.t)-D.dt))<1e-7,'Expected uniform sampling.');
D.a=[s.A.enu_m s.A.X(:,7:9) s.A.tas_ms(:)];
D.b=[s.B.enu_m s.B.X(:,7:9) s.B.tas_ms(:)];
D.status=s.status(:);
assert(size(D.a,1)==numel(D.t) && size(D.b,1)==numel(D.t) && ...
    all(isfinite(D.a(:))) && all(isfinite(D.b(:))),'Invalid recorded poses.');
[va,fa]=jet_mesh_visual(zeros(12,1),1);
[vb,fb]=aircraft_mesh_detailed(zeros(12,1),1);
assert(isequal(fa,fb),'Aircraft topology mismatch.');
D.ma=[va(:,2),va(:,1),-va(:,3)];
D.mb=[vb(:,2),vb(:,1),-vb(:,3)];
D.faces=fa-1;
if isfield(s,'speedup33'), D.speedup33=s.speedup33; end
payload=jsonencode(D);
label='Phase 26';
file=fullfile(pwd,'Phase26_Replay.html');
if isfield(study,'mission33')
    label='Phase 33';
    file=fullfile(pwd,'Phase33_Replay.html');
elseif isfield(study,'comparison')
    label='Phase 28';
    file=fullfile(pwd,'Phase28_Replay.html');
end
if isfile(file), file=[tempname(pwd) '.html']; end
[fid,reason]=fopen(file,'w','n','UTF-8');
if fid<0, error('AAR:Write','Cannot write replay: %s',reason); end
guard=onCleanup(@()fclose(fid));
fprintf(fid,'%s\n','<!doctype html>');
fprintf(fid,'%s\n','<html lang="en"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">');
fprintf(fid,'%s\n',['<title>' label ' | Flight replay</title>']);
fprintf(fid,'%s\n','<style>');
fprintf(fid,'%s\n','*{box-sizing:border-box}body{margin:0;background:#081723;color:#e6f2fc;font:15px system-ui,sans-serif}main{max-width:1550px;margin:auto;padding:18px 3%}header,footer,.tools{display:flex;align-items:center;justify-content:space-between;gap:12px;flex-wrap:wrap}h1{font-size:21px;font-weight:600;letter-spacing:-.4px;margin:0}#stamp{font:16px monospace}#scene{width:100%;height:clamp(310px,61vh,850px);display:block;background:#102737;border:1px solid #244054;border-radius:12px;margin:15px 0;touch-action:none;cursor:grab}.data{display:grid;grid-template-columns:1fr 1fr 1fr;gap:12px;font-variant-numeric:tabular-nums}.data div{background:#102737;border-radius:9px;padding:12px}b{display:block;font-size:13px;margin-bottom:6px}span{font-size:14px}input{width:100%;accent-color:#58d5ed;margin:20px 0 14px}button,select{background:#16334a;border:1px solid #375067;color:inherit;padding:8px 14px;border-radius:7px;font:inherit;cursor:pointer}button:hover,select:hover{border-color:#51c8ed}#play{background:#76dcf6;color:#062739;font-weight:650;min-width:90px}small{color:#a3bdd2}label{display:flex;align-items:center;gap:7px}@media(max-width:690px){.data{grid-template-columns:1fr}.data div{padding:7px}b{display:inline;margin-right:10px}#scene{height:42vh}.tools{gap:6px}main{padding:11px}}');
fprintf(fid,'%s\n','</style><main>');
fprintf(fid,'%s\n',['<header><h1>' label ' &nbsp;/&nbsp; Cooperative flight replay</h1><div id="stamp"></div></header>']);
fprintf(fid,'%s\n','<canvas id="scene" aria-label="Aircraft in the shared East, North and altitude frame"></canvas>');
fprintf(fid,'%s\n','<div class="data"><div><b style="color:#57daf8">Tanker</b><span id="ta"></span></div><div><b style="color:#ffbc59">Receiver</b><span id="rb"></span></div><div><b>Separation</b><span id="dist"></span></div></div>');
fprintf(fid,'%s\n','<input aria-label="Flight time" id="time" type="range" step="0.01" min="0" value="0">');
fprintf(fid,'%s\n','<footer><div class="tools"><button id="play">Pause</button><button id="reset">Restart</button>');
fprintf(fid,'%s\n','<label>Speed<select id="speed"><option value="1">1x</option><option value="4">4x</option><option value="10">10x</option><option value="30">30x</option><option selected value="60">60x</option><option value="120">120x</option></select></label>');
fprintf(fid,'%s\n','<label>View<select id="view"><option>Both aircraft</option><option>Top</option><option>Side</option><option>Tanker</option><option>Receiver</option></select></label></div><small>Drag to rotate. Aircraft enlarged for visibility.</small></footer>');
fprintf(fid,'%s\n','<noscript>Open this file in a browser with JavaScript enabled.</noscript></main>');
fprintf(fid,'%s\n','<script>');
fprintf(fid,'%s\n','''use strict'';');
fprintf(fid,'const D=%s;\n',payload);
fprintf(fid,'%s\n','const el=id=>document.getElementById(id), canvas=el(''scene''), c=canvas.getContext(''2d''), seek=el(''time'');');
fprintf(fid,'%s\n','let end=D.t[D.t.length-1], time=0, last=performance.now(), running=true, az=.56, tilt=.43, drag=null, W,H;');
fprintf(fid,'%s\n','seek.max=end;');
fprintf(fid,'%s\n','function size(){let r=canvas.getBoundingClientRect(),d=Math.min(2,window.devicePixelRatio||1);W=r.width;H=r.height;canvas.width=Math.round(W*d);canvas.height=Math.round(H*d);c.setTransform(d,0,0,d,0,0)}');
fprintf(fid,'%s\n','function line(p,q,color,w=1){c.beginPath();c.moveTo(p[0],p[1]);c.lineTo(q[0],q[1]);c.strokeStyle=color;c.lineWidth=w;c.stroke()}');
fprintf(fid,'%s\n','function label(word,p,color){c.font=''600 13px system-ui'';c.fillStyle=color;c.fillText(word,Math.max(9,Math.min(W-94,p[0])),Math.max(20,Math.min(H-10,p[1])))}');
fprintf(fid,'%s\n','function clock(s){return [Math.floor(s/3600),Math.floor(s/60)%60,Math.floor(s)%60].map(n=>String(n).padStart(2,''0'')).join('':'')}');
fprintf(fid,'%s\n','function draw(){');
fprintf(fid,'%s\n',' const k=Math.min(D.t.length-1,Math.max(0,Math.round(time/D.dt))),A=D.a[k],B=D.b[k],mode=el(''view'').selectedIndex;');
fprintf(fid,'%s\n',' const ca=Math.cos(az),sa=Math.sin(az),st=Math.sin(tilt),ct=Math.cos(tilt);');
fprintf(fid,'%s\n',' const org=[0,1,2].map(i=>mode===3?A[i]:mode===4?B[i]:(A[i]+B[i])/2);');
fprintf(fid,'%s\n',' function project(q){let x=q[0]-org[0],y=q[1]-org[1],z=q[2]-org[2];return [ca*x-sa*y,-st*(sa*x+ca*y)-ct*z,ct*(sa*x+ca*y)-st*z]}');
fprintf(fid,'%s\n',' const pa=project(A),pb=project(B),fit=mode>2?Math.min(W,H)/170:Math.min(.32*W/Math.max(90,Math.abs(pa[0]),Math.abs(pb[0])),.33*H/Math.max(90,Math.abs(pa[1]),Math.abs(pb[1])),Math.min(W,H)/1000);');
fprintf(fid,'%s\n',' function xy(q){let p=project(q);return [W/2+fit*p[0],H/2+fit*p[1],p[2]]}');
fprintf(fid,'%s\n',' c.fillStyle=''#102737'';c.fillRect(0,0,W,H);');
fprintf(fid,'%s\n',' let raw=70/fit,pow=10**Math.floor(Math.log10(raw)),step=[1,2,5,10].find(v=>v*pow>=raw)*pow,lim=Math.ceil(1.3*Math.max(W,H)/fit/step),cx=Math.round(org[0]/step)*step,cy=Math.round(org[1]/step)*step;');
fprintf(fid,'%s\n',' if(st>.05){for(let i=-lim;i<=lim;i++){let p=cx+i*step,q=cy+i*step;');
fprintf(fid,'%s\n',' line(xy([p,cy-lim*step,org[2]]),xy([p,cy+lim*step,org[2]]),''#1d3b50'');line(xy([cx-lim*step,q,org[2]]),xy([cx+lim*step,q,org[2]]),''#1d3b50'');}}');
fprintf(fid,'%s\n',' else{for(let x=0;x<W;x+=step*fit)line([x,0],[x,H],''#1d3b50'');for(let y=0;y<H;y+=step*fit)line([0,y],[W,y],''#1d3b50'')}');
fprintf(fid,'%s\n',' label(''Grid  ''+step+'' m'',[14,23],''#9ebdce'');');
fprintf(fid,'%s\n',' const colors=[''#55d8f9'',''#ffb54a''];');
fprintf(fid,'%s\n',' function trail(rows,col){c.beginPath();let j=Math.max(0,k-Math.round(60/D.dt));for(;j<=k;j++){let p=xy(rows[j]);c.lineTo(p[0],p[1])}c.strokeStyle=col+''a0'';c.lineWidth=2;c.stroke()}');
fprintf(fid,'%s\n',' function plane(row,mesh,id){');
fprintf(fid,'%s\n',' const [x,y,z,r,p,h]=row,cr=Math.cos(r),sr=Math.sin(r),cp=Math.cos(p),sp=Math.sin(p),ch=Math.cos(h),sh=Math.sin(h);');
fprintf(fid,'%s\n',' const scale=mode>2?1:Math.min(W,H)*(id ? .13 : .18)/((id?10:14.4)*fit);');
fprintf(fid,'%s\n',' const pts=mesh.map(([u,v,w])=>{const Y=cr*v-sr*w,Z=sr*v+cr*w,X=cp*u+sp*Z;');
fprintf(fid,'%s\n',' return xy([x+scale*(sh*X+ch*Y),y+scale*(ch*X-sh*Y),z+scale*(sp*u-cp*Z)])});');
fprintf(fid,'%s\n',' const faces=D.faces.map(f=>f.map(i=>pts[i])).sort((f,g)=>g[0][2]+g[1][2]+g[2][2]-f[0][2]-f[1][2]-f[2][2]);');
fprintf(fid,'%s\n',' for(let [a,b,d] of faces){let light=50+19*Math.min(1,Math.abs((b[0]-a[0])*(d[1]-a[1])-(d[0]-a[0])*(b[1]-a[1]))/85);');
fprintf(fid,'%s\n',' c.fillStyle=''hsl(''+(id?37:192)+'',90%,''+light+''%)'';c.beginPath();c.moveTo(a[0],a[1]);c.lineTo(b[0],b[1]);c.lineTo(d[0],d[1]);c.closePath();c.fill();c.strokeStyle=id?''#824613'':''#136384'';c.lineWidth=.5;c.stroke()}');
fprintf(fid,'%s\n',' let q=xy(row);label(id?''Receiver'':''Tanker'',[q[0]+8,q[1]-Math.min(W,H)*.105],colors[id]);');
fprintf(fid,'%s\n',' }');
fprintf(fid,'%s\n',' if(mode!==4)trail(D.a,colors[0]);if(mode!==3)trail(D.b,colors[1]);');
fprintf(fid,'%s\n',' if(mode!==4)plane(A,D.ma,0);if(mode!==3)plane(B,D.mb,1);');
fprintf(fid,'%s\n',' const read=q=>q[2].toFixed(1)+'' m  /  ''+q[6].toFixed(2)+'' m/s  /  ''+((q[5]*180/Math.PI%360+360)%360).toFixed(1)+''\u00b0'';');
fprintf(fid,'%s\n',' el(''ta'').textContent=read(A);el(''rb'').textContent=read(B);');
fprintf(fid,'%s\n',' let range=Math.hypot(A[0]-B[0],A[1]-B[1],A[2]-B[2]);');
fprintf(fid,'%s\n',' el(''dist'').textContent=range.toFixed(1)+'' m  /  ''+[''Normal'',''Caution'',''Warning''][D.status[k]];');
fprintf(fid,'%s\n',' el(''stamp'').textContent=clock(D.t[k])+'' / ''+clock(end);seek.value=time;');
fprintf(fid,'%s\n','}');
fprintf(fid,'%s\n','function state(b){running=b;last=performance.now();el(''play'').textContent=b?''Pause'':time>=end?''Replay'':''Play''}');
fprintf(fid,'%s\n','el(''play'').onclick=()=>{if(time>=end)time=0;state(!running);draw()};');
fprintf(fid,'%s\n','el(''reset'').onclick=()=>{time=0;state(true);draw()};');
fprintf(fid,'%s\n','seek.oninput=()=>{time=Number(seek.value);state(false);draw()};');
fprintf(fid,'%s\n','el(''view'').onchange=()=>{let m=el(''view'').selectedIndex;az=m===1?0:m===2?Math.PI/2:.56;tilt=m===1?Math.PI/2:m===2?0:.43;draw()};');
fprintf(fid,'%s\n','canvas.onpointerdown=e=>{drag=[e.clientX,e.clientY,az,tilt];canvas.setPointerCapture(e.pointerId)};');
fprintf(fid,'%s\n','canvas.onpointermove=e=>{if(drag){az=drag[2]+(e.clientX-drag[0])*.009;tilt=Math.max(0,Math.min(Math.PI/2,drag[3]+(e.clientY-drag[1])*.009));draw()}};');
fprintf(fid,'%s\n','canvas.onpointerup=canvas.onpointercancel=()=>{drag=null};');
fprintf(fid,'%s\n','window.onresize=()=>{size();draw()};');
fprintf(fid,'%s\n','function tick(now){if(running){time=Math.min(end,time+Math.max(0,Math.min(100,now-last))*.001*Number(el(''speed'').value));if(time>=end)state(false);draw()}last=now;requestAnimationFrame(tick)}');
fprintf(fid,'%s\n','if(D.speedup33)el(''speed'').value=String(D.speedup33);');
fprintf(fid,'%s\n','size();draw();last=performance.now();requestAnimationFrame(tick);');
fprintf(fid,'%s\n','</script></html>');
[msg,code]=ferror(fid);
clear guard
if code~=0, error('AAR:Write','Could not finish replay: %s',msg); end
fprintf('Saved offline replay: %s\n',file);
fprintf('If needed, download the HTML file from MATLAB Drive and open it locally.\n');
try
    web(file,'-browser');
catch
    fprintf('Automatic launch unavailable. Open the saved page manually.\n');
end
end
