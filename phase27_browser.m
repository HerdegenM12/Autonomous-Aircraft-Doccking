function file = phase27_browser(E)
% PHASE27_BROWSER  Plot saved Phase 27 tables offline, without MATLAB graphics.
% Usage: file = phase27_browser(env27);
% The HTML file includes the numeric data. Keep it local if data are private.
if ~isstruct(E) || ~all(isfield(E,{'grid','bounds','limits','flight'}))
    error('AAR:Input','Supply the env27 structure from phase27_envelope.');
end
G=E.grid; B=E.bounds; L=E.limits; F=E.flight;
D.params=[L.station_m,L.match_ms,L.bankCommand_deg,L.powerFraction,L.climbCommand_ms];
D.source='MATLAB results from env27';
D.grid=[G.Altitude_m/1000,G.TAS_ms,G.Bank_deg,G.Available_N/1000, ...
        G.Required_N/1000,G.Margin_N/1000,G.SpecificExcessPower_ms];
D.bounds=[B.Altitude_m/1000,B.MinLevel_ms,B.MinBank_ms];
D.flight=[];
if ~isempty(F)
    D.flight=[F.Time_s/60,F.Altitude_m/1000,F.TAS_ms,F.PowerBound_ms, ...
              F.Climb_ms,F.ClimbRequest_ms];
end
payload=jsonencode(D);
file=fullfile(pwd,'Phase27_Results.html');
if isfile(file)
    file=[tempname(pwd) '.html'];
end
[fid,reason]=fopen(file,'w','n','UTF-8');
if fid<0
    [fid,reason]=fopen([tempname '.html'],'w','n','UTF-8');
    if fid<0, error('AAR:Write','Unable to create the report: %s',reason); end
    file=fopen(fid);
end
cleanup=onCleanup(@()fclose(fid));
fprintf(fid,'%s\n','<!doctype html>');
fprintf(fid,'%s\n','<html lang="en"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">');
fprintf(fid,'%s\n','<title>Phase 27 | Receiver performance</title>');
fprintf(fid,'%s\n','<style>');
fprintf(fid,'%s\n','*{box-sizing:border-box}body{background:#eff3f6;color:#153047;font:15px Arial,Helvetica,sans-serif;margin:auto;max-width:1460px;padding:24px 3% 36px}header{display:flex;gap:16px;align-items:center;justify-content:space-between;margin-bottom:18px}h1{font-size:clamp(22px,3vw,32px);margin:3px 0 8px;letter-spacing:-.8px}h2{font-size:17px;margin:0 0 6px}#source{color:#455d70;line-height:1.5}main{display:grid;grid-template-columns:1fr 1fr;gap:16px}section{min-width:0;border:1px solid #d5e1ea;border-radius:13px;background:white;padding:17px 18px 9px}canvas{width:100%;display:block}button{padding:11px 16px;white-space:nowrap;border:0;border-radius:8px;background:#134666;color:white;font:600 14px Arial;cursor:pointer}button:hover{background:#0b344e}#msg{color:#922630} @media(max-width:840px){main{grid-template-columns:1fr}header{flex-wrap:wrap}section{padding:12px 9px}}@page{size:landscape;margin:7mm}@media print{button{display:none}body{padding:0;background:white}main{grid-template-columns:1fr 1fr;gap:5px}section{padding:5px;break-inside:avoid}h1{font-size:19px}h2{font-size:13px}header{margin-bottom:6px}#source{font-size:11px}canvas{max-height:37vh;object-fit:contain}}');
fprintf(fid,'%s\n','</style>');
fprintf(fid,'%s\n','<header><div><h1>Phase 27 &nbsp;/&nbsp; Receiver performance</h1><div id="source"></div></div><button onclick="window.print()">Print / Save PDF</button></header>');
fprintf(fid,'%s\n','<div id="msg">Loading the four plots. Open this local file in a browser with JavaScript enabled.</div><main></main>');
fprintf(fid,'%s\n','<script>');
fprintf(fid,'%s\n','''use strict'';');
fprintf(fid,'const D=%s;\n',payload);
fprintf(fid,'%s\n','const [hm,vm,bank,frac,cap]=D.params,F=D.flight,B=D.bounds,G=D.grid;');
fprintf(fid,'%s\n','const level=G.filter(v=>v[2]===0),at=(x,y)=>Math.abs(x-y)<1e-6;');
fprintf(fid,'%s\n','const station=k=>G.filter(r=>at(r[0],hm/1000)&&at(r[2],k)).sort((a,b)=>a[1]-b[1]);');
fprintf(fid,'%s\n','const match=k=>G.filter(r=>at(r[1],vm)&&at(r[2],k)).sort((a,b)=>a[0]-b[0]);');
fprintf(fid,'%s\n','const teal=''#007669'',red=''#bb3c1c'',blue=''#2556bd'',ink=''#153047'',pink=''#bd175b'';');
fprintf(fid,'%s\n','const curve=(name,color,data,dashed=false)=>({name,color,data,dashed});');
fprintf(fid,'%s\n','const points=(rows,x,y)=>rows.map(r=>[r[x],r[y]]);');
fprintf(fid,'%s\n','const high=(rows,i)=>rows.reduce((a,r)=>Math.max(a,r[i]||0),0);');
fprintf(fid,'%s\n','document.querySelector(''#source'').textContent=D.source+''  |  ''+G.length.toLocaleString(''en-US'')+'' grid samples''+(F.length?''  |  ''+F[F.length-1][0].toFixed(1)+'' min of flight'':''  |  Steady flight only'');');
fprintf(fid,'%s\n','function chart(title,xname,yname,xx,yy,series,heat=false){');
fprintf(fid,'%s\n',' const sec=document.createElement(''section''),h=document.createElement(''h2''),c=document.createElement(''canvas'');');
fprintf(fid,'%s\n',' h.textContent=title;sec.append(h,c);document.querySelector(''main'').append(sec);');
fprintf(fid,'%s\n',' c.width=1800;c.height=954;c.setAttribute(''aria-label'',title);');
fprintf(fid,'%s\n',' const a=c.getContext(''2d'');a.scale(3,3);a.fillStyle=''#fff'';a.fillRect(0,0,600,318);');
fprintf(fid,'%s\n',' const l=68,r=583,t=37,b=heat?235:264;');
fprintf(fid,'%s\n',' const X=v=>l+(v-xx[0])*(r-l)/(xx[1]-xx[0]),Y=v=>b-(v-yy[0])*(b-t)/(yy[1]-yy[0]);');
fprintf(fid,'%s\n',' function label(s,x,y,align=''left'',color=''#40576b''){a.fillStyle=color;a.font=''14px Arial'';a.textAlign=align;a.fillText(s,x,y)}');
fprintf(fid,'%s\n',' function bar(x1,y1,x2,y2,color,w=1,dash=false){a.beginPath();a.setLineDash(dash?[7,4]:[]);a.strokeStyle=color;a.lineWidth=w;a.moveTo(x1,y1);a.lineTo(x2,y2);a.stroke();a.setLineDash([])}');
fprintf(fid,'%s\n',' const ramp=v=>''hsl(''+(225-65*v)+'',57%,''+(30+47*v)+''%)'';');
fprintf(fid,'%s\n',' if(heat){');
fprintf(fid,'%s\n',' const H=[...new Set(level.map(r=>r[0]))].sort((a,b)=>a-b),V=[...new Set(level.map(r=>r[1]))].sort((a,b)=>a-b);');
fprintf(fid,'%s\n',' const edge=(list,z,d)=>{const i=list.indexOf(z);return (z+(list[i+d]??z))/2};');
fprintf(fid,'%s\n',' let mx=high(level,5),mn=level.reduce((v,e)=>e[5]==null?v:Math.min(v,e[5]),0);');
fprintf(fid,'%s\n',' for(let [h,v,k,av,req,m] of level){if(m==null)continue;let x=X(edge(V,v,-1)),y=Y(edge(H,h,1));a.fillStyle=ramp((m-mn)/(mx-mn));a.fillRect(x,y,X(edge(V,v,1))-x+.32,Y(edge(H,h,-1))-y+.32)}');
fprintf(fid,'%s\n',' for(let i=0;i<150;i++){a.fillStyle=ramp(i/149);a.fillRect(285+i,297,1.1,10)}');
fprintf(fid,'%s\n',' label(''Level thrust margin (kN)'',69,307);label(mn.toFixed(1),276,307,''right'');label(mx.toFixed(1),445,307);');
fprintf(fid,'%s\n',' }');
fprintf(fid,'%s\n',' const grid=heat?''rgba(235,241,248,.3)'':''#dfe7ed'';');
fprintf(fid,'%s\n',' for(let v=xx[0];v<xx[1]+1e-7;v+=xx[2]){bar(X(v),t,X(v),b,grid);label(+v.toFixed(2),X(v),b+19,''center'')}');
fprintf(fid,'%s\n',' for(let v=yy[0];v<yy[1]+1e-7;v+=yy[2]){bar(l,Y(v),r,Y(v),grid);label(+v.toFixed(2),l-9,Y(v)+5,''right'')}');
fprintf(fid,'%s\n',' label(xname,(l+r)/2,b+41,''center'',ink);a.save();a.translate(17,(t+b)/2);a.rotate(-Math.PI/2);label(yname,0,0,''center'',ink);a.restore();');
fprintf(fid,'%s\n',' let lx=25;');
fprintf(fid,'%s\n',' for(const s of series){');
fprintf(fid,'%s\n',' bar(lx,13,lx+23,13,s.color,3,s.dashed);label(s.name,lx+29,18,''left'',ink);lx+=a.measureText(s.name).width+50;');
fprintf(fid,'%s\n',' a.save();a.beginPath();a.rect(l,t,r-l,b-t);a.clip();a.beginPath();let active=false;');
fprintf(fid,'%s\n',' for(let [x,y] of s.data){if(!Number.isFinite(x)||!Number.isFinite(y)){active=false;continue}if(active)a.lineTo(X(x),Y(y));else a.moveTo(X(x),Y(y));active=true}');
fprintf(fid,'%s\n',' if(heat&&s.color===pink){a.strokeStyle=''#fff'';a.lineWidth=5;a.stroke()}');
fprintf(fid,'%s\n',' a.strokeStyle=s.color;a.lineWidth=2.5;a.lineJoin=''round'';a.setLineDash(s.dashed?[8,5]:[]);a.stroke();a.restore();');
fprintf(fid,'%s\n',' }');
fprintf(fid,'%s\n','}');
fprintf(fid,'%s\n','let ranges=[curve(''Level minimum'',ink,points(B,1,0)),curve(bank+''\u00b0 bank minimum'',red,points(B,2,0),true)];');
fprintf(fid,'%s\n','if(F.length)ranges.push(curve(''Receiver'',pink,points(F,2,1)));');
fprintf(fid,'%s\n','chart(''Steady flight envelope'',''True airspeed (m/s)'',''Altitude (km)'',[60,160,20],[0,9.5,1.5],ranges,true);');
fprintf(fid,'%s\n','const st=station(0),sb=station(bank),m=match(0);');
fprintf(fid,'%s\n','chart(''Thrust at ''+hm.toLocaleString(''en-US'')+'' m'',''True airspeed (m/s)'',''Thrust (kN)'',[60,160,20],[1.5,3.25,.25],[curve(''Available'',teal,points(st,1,3)),curve(''Required, level'',blue,points(st,1,4)),curve(''Required, banked'',red,points(sb,1,4),true)]);');
fprintf(fid,'%s\n','chart(''Steady reference at ''+vm.toFixed(2)+'' m/s'',''Altitude (km)'',''Rate (m/s)'',[0,9.5,1.5],[0,22,5],[curve(''Specific excess power'',blue,points(m,0,6)),curve(''Power allowance'',teal,m.map(r=>[r[0],r[6]*frac])),curve(''Capped rate'',red,m.map(r=>[r[0],Math.min(cap,r[6]*frac)]),true)]);');
fprintf(fid,'%s\n','if(F.length){');
fprintf(fid,'%s\n',' const end=high(F,0),step=[.1,.25,.5,1,2,5,10,15,20,30,45,60].find(x=>end<=6*x)||60;');
fprintf(fid,'%s\n',' chart(''Flight and climb command'',''Elapsed time (min)'',''Rate (m/s)'',[0,Math.ceil(end/step)*step,step],[-2,Math.max(22,Math.ceil(high(F,3)+1)),4],[curve(''Power allowance'',teal,points(F,0,3)),curve(''Actual climb'',blue,points(F,0,4)),curve(''Requested climb'',red,points(F,0,5),true)]);');
fprintf(fid,'%s\n','}else chart(''Margin at tanker cruise speed'',''Altitude (km)'',''Thrust margin (kN)'',[0,9.5,1.5],[0,3.5,.5],[curve(''Level'',blue,points(m,0,5)),curve(''Banked'',red,points(match(bank),0,5),true)]);');
fprintf(fid,'%s\n','document.querySelector(''#msg'').remove();');
fprintf(fid,'%s\n','</script></html>');
[message,code]=ferror(fid);
clear cleanup
if code~=0, error('AAR:File','Report write failed: %s',message); end
fprintf('Open this file in Chrome or Safari:\n%s\n',file);
try
    web(file,'-browser');
catch
    fprintf('Open the saved HTML file directly in your browser.\n');
end
end
