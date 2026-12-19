/*
  SpindleEdge - GLYPH ESP32-C3 + A4988 + MPU6050/6500 + ACS712
  Arduino ESP32 board package 3.x. No external libraries.
  Prototype only; NOT a safety-rated controller.
*/
#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <math.h>
#include <time.h>

#define STEP_PIN 6
#define DIR_PIN 7
#define ENABLE_PIN 10
#define CURRENT_PIN 1
#define SDA_PIN 4
#define SCL_PIN 5
const char* AP_SSID = "SpindleEdge";
const char* AP_PASSWORD = "SpindleDemo26"; // Change before use.
constexpr int PPR = 3200; // 200 full steps/rev x 16
constexpr float MIN_RPM = 30, MAX_RPM = 300, SLEW = 30, JUMP = 45;
constexpr uint32_t LINK_TIMEOUT = 6000;
constexpr float SUPPLY_V = 24.0f; // Verify regulated voltage.
constexpr float DIVIDER = 0.5f; // 10k upper, 10k lower
constexpr int N = 1024, FS = 250;
constexpr int BINS = 10, SPEC = 125, MAX_EVENTS = 24, MAX_POINTS = 48;
constexpr float PI_F = 3.14159265358979323846f;
WebServer server(80);
Preferences prefs;

float target=60, driveRPM=0, windowRPM=0;
bool running=false, latched=false, pwmReady=false, mpuReady=false;
bool currentReady=false, currentValid=false, collecting=false;
uint8_t mpuAddr=0, mpuID=0;
uint32_t lastLink=0, lastRamp=0, lastFifo=0, lastADC=0, settledSince=0, lastGoodMPU=0;
uint32_t missed=0, lastWindow=0;
float zeroMV=1293.7f, sensitivity=100, inputCurrent=0, power=0, heatProxy=0, energy=0;
float rms=0, peak=0, crest=0, estimatedRPM=NAN, peakHz=NAN, temperature=NAN, forecast=NAN;
float spectrum[SPEC]={};
float raw[3][N], re[N], im[N], powers[N/2];
int samples=0;
bool windowValid=false;
char health[40]="NOT TRAINED", advice[150]="Collect healthy baseline at each speed.";
char alert[96]="";
int abnormalStreak=0;
bool anomalyLogged=false, thermalLogged=false, forecastLogged=false;
uint32_t syncMillis=0;
uint64_t syncEpoch=0;

struct Stat { uint32_t n; float mean, m2; };
struct Bin { Stat vib, amps, power, tone, temp; };
Bin baseline[BINS]={};
struct Event { uint64_t epoch; uint32_t uptime; char reason[84]; float rpm, vib, temp; };
struct Journal { uint32_t count, head; Event rows[MAX_EVENTS]; } journal={};
struct Point { float heat, speed, measured; uint8_t validation; };
struct Dataset { uint32_t n; Point rows[MAX_POINTS]; } dataset={};
struct Config { float zero, sens, limit; uint8_t calibrated; } cfg={1293.7f,100,0,0};
float coef[3]={}, trainR=NAN, mae=NAN, thermalLimit=0, heatMin=0, heatMax=0, speedMin=0, speedMax=0;
bool fitReady=false, modelValid=false;
int nTrain=0,nVal=0;
int collectBin=-1, collected=0;
Bin pending={};

const char PAGE[] PROGMEM = R"DASHBOARD(
<!doctype html><html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>SpindleEdge | Motor diagnostics</title>
<style>
:root{color-scheme:dark;--bg:#0b1118;--panel:#121d28;--line:#283a48;--text:#edf4f7;--muted:#9bafbe;--green:#41d8a1;--red:#ff777c;--amber:#efbd65;--blue:#6eb1ff}*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--text);font:15px system-ui,sans-serif}main{max-width:1180px;margin:auto;padding:22px}header{display:flex;align-items:center;justify-content:space-between;gap:16px;border-bottom:1px solid var(--line);padding-bottom:18px;margin-bottom:18px}h1{font-size:26px;margin:0;letter-spacing:-.5px}h2{font-size:17px;margin:0 0 14px}p{line-height:1.45;margin:8px 0;color:var(--muted)}small,.sub{color:var(--muted)}.tag{border:1px solid var(--line);border-radius:999px;padding:7px 10px;white-space:nowrap;font-size:12px}.grid{display:grid;grid-template-columns:repeat(4,minmax(0,1fr));gap:12px}.metric,.panel{background:var(--panel);border:1px solid var(--line);border-radius:12px;padding:16px}.metric strong{font-size:30px;display:block;margin:9px 0;letter-spacing:-.6px;font-variant-numeric:tabular-nums}.layout{display:grid;grid-template-columns:1fr 1.5fr;gap:12px;margin-top:12px}.wide{margin-top:12px}.row{display:flex;align-items:center;flex-wrap:wrap;gap:10px}.speed{font-size:32px;font-weight:700}.buttons{display:flex;flex-wrap:wrap;gap:8px;margin:15px 0}button,input,select{font:inherit}button{background:#223746;color:var(--text);border:1px solid #3a5061;border-radius:8px;padding:10px 14px;font-weight:650;cursor:pointer}button:disabled{opacity:.45;cursor:not-allowed}.start{background:#137752;border-color:#268c68}.stop{background:#782d3a;border-color:#be5361}input[type=range]{width:100%;accent-color:var(--blue);margin:15px 0}input[type=number],select{background:#0a1520;color:var(--text);border:1px solid var(--line);border-radius:7px;padding:9px;width:100%}label{display:block;margin:8px 0}.fields{display:grid;grid-template-columns:repeat(2,1fr);gap:12px}.toast{position:fixed;right:18px;top:18px;z-index:9999;max-width:min(360px,calc(100vw - 36px));padding:13px 16px;border-radius:10px;background:#44242d;border:1px solid #ff777c;color:#fff;box-shadow:0 8px 28px #0008;display:none;font-weight:650}.toast.warn{background:#49391f;border-color:#efbd65;color:#ffe0a6}.alert{border:1px solid #9b4653;color:#ffb2b7;background:#44242d;padding:12px 15px;margin:12px 0;border-radius:8px;display:none}.good{color:var(--green)}.warn{color:var(--amber)}.bad{color:var(--red)}canvas{width:100%;height:190px;display:block}.scroll{overflow:auto}table{border-collapse:collapse;width:100%;font-size:13px;white-space:nowrap}th,td{text-align:left;padding:11px 10px;border-bottom:1px solid var(--line)}th{color:var(--muted);font-weight:500}details>summary{cursor:pointer;font-weight:650}details[open]>summary{margin-bottom:12px}.foot{font-size:12px;padding:12px 0;color:var(--muted)}@media(max-width:730px){main{padding:12px}.grid{grid-template-columns:repeat(2,minmax(0,1fr))}.layout{grid-template-columns:1fr}header{align-items:flex-start}h1{font-size:22px}.metric strong{font-size:25px}}
</style></head><body><main>
<header><div><h1>SpindleEdge</h1><p>Local motor control & condition monitoring</p></div><span id="link" class="tag warn">Connecting</span></header>
<div id="alert" class="alert" role="alert"></div><div id="toast" class="toast" role="status" aria-live="assertive"></div>
<div class="grid">
<div class="metric"><small>Drive command</small><strong id="drive">—</strong><small>RPM · not measured</small></div>
<div class="metric"><small>Vibration RPM estimate</small><strong id="est">—</strong><small id="period">Awaiting spectrum</small></div>
<div class="metric"><small>DC input current</small><strong id="current">—</strong><small id="power">Power —</small></div>
<div class="metric"><small>Estimated case temperature</small><strong id="temp">—</strong><small id="forecast">Calibration required</small></div>
</div>
<div class="layout">
<section class="panel"><h2>Motor control</h2><div class="row"><span class="speed" id="setLabel">60 RPM</span><span class="tag" id="motor">STOPPED</span></div>
<label for="speed">Target speed</label><input id="speed" type="range" min="30" max="300" step="5" value="60"><div class="row" style="justify-content:space-between"><small>30 RPM</small><small>300 RPM</small></div>
<div class="buttons"><button class="start" id="start">Start</button><button class="stop" id="stop">Stop</button><button id="reset">Reset fault</button></div><p>Ramp: 30 RPM/s. While running, a requested jump above 45 RPM trips the driver. Stop removes drive torque.</p><p id="status" aria-live="polite"></p>
</section>
<section class="panel"><h2>Vibration spectrum</h2><canvas id="fft" aria-label="Frequency spectrum 0 to 30 Hz"></canvas><div class="row"><span>RMS <b id="rms">—</b> m/s²</span><span>Peak <b id="peak">—</b> m/s²</span><span>Crest <b id="crest">—</b></span></div><p id="quality">Waiting for a complete measurement window.</p></section>
</div>
<section class="panel wide"><h2>Condition assessment</h2><div class="row"><strong id="health" class="warn" style="font-size:22px">NOT TRAINED</strong><span class="tag" id="base">Healthy baseline: 0 windows</span></div><p id="advice"></p><button id="train">Record healthy baseline</button><p id="training">Hold a known healthy motor at a steady speed to collect 8 windows (about 33 seconds). Repeat at each test speed.</p></section>
<section class="panel wide"><div class="row" style="justify-content:space-between"><h2>Fault history</h2><a href="/api/history.csv" download style="color:#6eb1ff">Export CSV</a></div><div class="scroll"><table><thead><tr><th>Time</th><th>Event</th><th>Drive RPM</th><th>RMS m/s²</th><th>Temp °C (est.)</th></tr></thead><tbody id="history"></tbody></table></div><p id="empty">No recorded events.</p></section>
<section class="panel wide"><details><summary>Calibration & model training</summary>
<div class="fields"><div><label for="sens">ACS712 version</label><select id="sens"><option value="185">5 A · 185 mV/A</option><option value="100" selected>20 A · 100 mV/A</option><option value="66">30 A · 66 mV/A</option></select></div><div><label for="limit">Verified case temperature alert limit (°C)</label><input type="number" id="limit" min="0" max="120" step="1" value="0"></div></div>
<div class="buttons"><button id="zero">Save calibration / zero current</button><button id="saveLimit">Save temperature limit</button></div><p>Zero with driver disabled, motor supply and sensor powered. 0 disables the temperature alert. Only use a limit supported by your motor manufacturer's case temperature specification.</p>
<div class="fields"><div><label for="measured">Measured motor case temperature (°C)</label><input type="number" id="measured" min="0" max="120" step="0.1" placeholder="External thermometer"></div><div><label for="kind">Sample purpose</label><select id="kind"><option value="0">Training</option><option value="1">Held-out validation</option></select></div></div>
<div class="buttons"><button id="point">Add measured sample</button><button id="fit">Fit and validate regression</button><button id="clearModel">Clear learned data</button></div><p id="model">No temperature model trained.</p><p>Record actual case temperatures across several speeds and warm-up/cool-down times. Keep some runs exclusively for validation. Regression uses filtered input power and drive speed; it does not measure winding temperature.</p></details></section>
<p class="foot">Prototype monitoring only. Use an independent physical motor-power cutoff, guarding and a verified driver current limit. Estimates and alerts are not safety-rated.</p>
</main><script>
const $=id=>document.getElementById(id);
let state={}, busy=false, touching=false, pending=null, sending=false, lastSend=0, synced=false, initialized=false, previousHealth="";
let toastTimer=null;
function showHealthToast(level){const t=$('toast');t.textContent='Motor health: '+level;t.className='toast '+(level==='WARNING'?'warn':'');t.style.display='block';if(toastTimer)clearTimeout(toastTimer);toastTimer=setTimeout(()=>{t.style.display='none';},4500);}
const f=(v,n=1)=>v==null||!Number.isFinite(+v)?'—':(+v).toFixed(n);
async function post(path,data={}){let r=await fetch(path,{method:'POST',body:new URLSearchParams(data),cache:'no-store'});let t=await r.text();if(!r.ok)throw Error(t||r.statusText);return t;}
function msg(t){$('status').textContent=t;}
async function action(path,data){try{msg(await post(path,data));await poll();}catch(e){msg(e.message);}}
function draw(spec){let c=$('fft'),w=c.clientWidth,h=c.clientHeight,dpr=devicePixelRatio||1;c.width=Math.round(w*dpr);c.height=Math.round(h*dpr);let x=c.getContext('2d');x.scale(dpr,dpr);x.clearRect(0,0,w,h);let l=36,b=h-26,t=13,r=w-12, max=Math.max(...(spec||[0]),0.001);x.font='11px system-ui';x.strokeStyle='#263a4b';x.fillStyle='#9bafbe';for(let i=0;i<=3;i++){let yy=t+(b-t)*i/3;x.beginPath();x.moveTo(l,yy);x.lineTo(r,yy);x.stroke();x.fillText(f(max*(1-i/3),2),2,yy+3);}for(let hz=0;hz<=30;hz+=5){let xx=l+(r-l)*hz/30;x.fillText(hz+'',xx-5,h-8);}x.strokeStyle='#6eb1ff';x.lineWidth=1.5;x.beginPath();(spec||[]).forEach((v,i)=>{let xx=l+(r-l)*(i*250/1024)/30,yy=b-(b-t)*v/max;if(i===0)x.moveTo(xx,yy);else x.lineTo(xx,yy);});x.stroke();x.fillText('Hz',r-12,h-8);}
function render(s){state=s;if(s.latched){pending=null;touching=false;}$('link').textContent='ESP32 connected';$('link').className='tag good';
$('drive').textContent=f(s.drive,0);$('est').textContent=f(s.estimated,1);$('period').textContent=s.estimated?'Period '+f(60/s.estimated,3)+' s':'No confident 1× peak';
$('current').textContent=s.current==null?'—':f(s.current,2)+' A';$('power').textContent='Est. input power '+f(s.power,2)+' W · '+f(s.energy,1)+' J/run';$('temp').textContent=s.temp==null?'—':f(s.temp,1)+' °C';$('forecast').textContent=s.forecast==null?(s.modelValid?'Outside calibrated range':'Calibration required'):'60 s trend: '+f(s.forecast,1)+' °C';
$('motor').textContent=s.latched?'FAULT LATCHED':s.running?'RUNNING':'STOPPED';$('motor').className='tag '+(s.latched?'bad':s.running?'good':'');
$('alert').style.display=s.alert?'block':'none';$('alert').textContent=s.alert||'';
if(!touching&&!sending&&pending===null){$('speed').value=s.target;$('setLabel').textContent=f(s.target,0)+' RPM';}
$('speed').disabled=s.latched;$('start').disabled=s.running||s.latched||!s.mpu;$('reset').disabled=!s.latched;$('train').disabled=!s.running||s.collecting;
$('rms').textContent=f(s.rms,3);$('peak').textContent=f(s.peak,3);$('crest').textContent=f(s.crest,2);$('quality').textContent=(s.window?'4.096 s window · 250 Hz · ':'Awaiting valid window · ')+'sampling restarts: '+s.missed+(s.mpu?'':' · MPU unavailable');
$('health').textContent=s.health;$('health').className=s.health==='NORMAL'?'good':s.health==='CRITICAL'?'bad':'warn';$('base').textContent='Healthy baseline: '+s.baseline+' windows';$('advice').textContent=s.advice;
if((s.health==='WARNING'||s.health==='CRITICAL')&&s.health!==previousHealth)showHealthToast(s.health);previousHealth=s.health;
$('training').textContent=s.collecting?'Recording '+s.collected+'/8 windows — maintain this speed.':'Hold a known healthy motor at a steady speed; train 8 windows at each test speed.';
if(!initialized){$('sens').value=s.sensitivity;$('limit').value=s.limit;initialized=true;}
$('model').textContent='Train '+s.nTrain+' · validation '+s.nVal+' · r '+f(s.r,3)+' · validation MAE '+f(s.mae,2)+' °C · '+(s.modelValid?'Validated for prototype use': 'Not validated')+(s.equation?' · '+s.equation:'');
draw(s.spectrum);
let body=$('history');body.replaceChildren();(s.events||[]).forEach(e=>{let tr=document.createElement('tr');[e.epoch?new Date(e.epoch*1000).toLocaleString():'Uptime '+e.uptime+' s',e.reason,f(e.rpm,0),f(e.vib,3),f(e.temp,1)].forEach(v=>{let td=document.createElement('td');td.textContent=v;tr.append(td);});body.append(tr);});$('empty').style.display=s.events.length?'none':'block';
}
async function poll(){if(busy)return;busy=true;try{if(!synced){await post('/api/time',{epoch:Math.floor(Date.now()/1000)});synced=true;}let r=await fetch('/api/state',{cache:'no-store'});if(!r.ok)throw Error('Device unavailable');render(await r.json());}catch(e){$('link').textContent='Disconnected';$('link').className='tag bad';synced=false;}finally{busy=false;}}
async function flushSpeed(){if(sending||pending===null)return;let v=pending;pending=null;sending=true;lastSend=Date.now();try{msg(await post('/api/speed',{rpm:v}));}catch(e){msg(e.message);}finally{sending=false;}}
$('speed').addEventListener('pointerdown',()=>touching=true);window.addEventListener('pointerup',()=>{touching=false;flushSpeed();});$('speed').addEventListener('input',()=>{$('setLabel').textContent=$('speed').value+' RPM';pending=$('speed').value;if(Date.now()-lastSend>=120)flushSpeed();});$('speed').addEventListener('change',()=>{touching=false;flushSpeed();});setInterval(flushSpeed,120);
$('start').onclick=async()=>{await flushSpeed();if(!sending)action('/api/start');else msg('Wait for speed command to finish.');};
$('stop').onclick=()=>{pending=null;action('/api/stop')};$('reset').onclick=()=>action('/api/reset');$('train').onclick=()=>action('/api/train');
$('zero').onclick=()=>action('/api/zero',{sens:$('sens').value});$('saveLimit').onclick=()=>action('/api/limit',{limit:$('limit').value});
$('point').onclick=()=>{if($('measured').value===''){msg('Enter measured case temperature.');return;}action('/api/point',{temp:$('measured').value,validation:$('kind').value});};$('fit').onclick=()=>action('/api/fit');$('clearModel').onclick=()=>{if(confirm('Clear healthy baseline and thermal training samples? Fault history will be retained.'))action('/api/clear-model');};
poll();setInterval(poll,1000);
</script></body></html>
)DASHBOARD";

void addStat(Stat& s,float x);
float sd(const Stat& s);
float upper(const Stat& s,float floor);

void saveConfig(){prefs.putBytes("config",&cfg,sizeof(cfg));}
void addStat(Stat& s,float x){s.n++;float d=x-s.mean;s.mean+=d/s.n;s.m2+=d*(x-s.mean);}
float sd(const Stat& s){return s.n>1?sqrtf(fmaxf(0,s.m2/(s.n-1))):0;}
float upper(const Stat& s,float floor){return s.mean+fmaxf(3*sd(s),floor);}
int speedBin(float speed){return constrain((int)lroundf(speed/30)-1,0,BINS-1);}
bool stable(){return running && fabsf(driveRPM-target)<0.5f && millis()-settledSince>=1500;}
void setAdvice(const char* h,const char* a){snprintf(health,sizeof(health),"%s",h);snprintf(advice,sizeof(advice),"%s",a);}
uint64_t eventTime(){return syncEpoch?syncEpoch+(uint32_t)(millis()-syncMillis)/1000:0;}
void logEvent(const char* why){
  Event &e=journal.rows[journal.head];e.epoch=eventTime();e.uptime=millis()/1000;
  snprintf(e.reason,sizeof(e.reason),"%s",why);e.rpm=driveRPM;e.vib=windowValid?rms:NAN;e.temp=temperature;
  journal.head=(journal.head+1)%MAX_EVENTS; if(journal.count<MAX_EVENTS)journal.count++;
  prefs.putBytes("journal",&journal,sizeof(journal));
}
void motorOff(){
  digitalWrite(ENABLE_PIN,HIGH);
  if(pwmReady)ledcWrite(STEP_PIN,0);
  running=false;driveRPM=0; collecting=false; temperature=NAN;forecast=NAN; samples=0; windowValid=false;estimatedRPM=NAN;peakHz=NAN;
  setAdvice(latched?"FAULT LATCHED":"STOPPED","Start only after checking the motor and drive.");
}
void trip(const char* why){
  if(latched)return;
  // Remove torque first, before flash writes or network handling.
  digitalWrite(ENABLE_PIN,HIGH);if(pwmReady)ledcWrite(STEP_PIN,0);
  latched=true;snprintf(alert,sizeof(alert),"%s",why); logEvent(why);motorOff();
}
bool applySpeed(float rpm){
  uint32_t hz=(uint32_t)lroundf(rpm*PPR/60.0f);
  if(!ledcChangeFrequency(STEP_PIN,hz,8))return false;
  return ledcWrite(STEP_PIN,128);
}
void ramp(){
  uint32_t now=millis();if(!running||now-lastRamp<25)return;
  float dt=fminf((now-lastRamp)/1000.0f,0.1f);lastRamp=now;
  float old=driveRPM, move=SLEW*dt;
  if(fabsf(target-driveRPM)<=move)driveRPM=target;
  else driveRPM+=target>driveRPM?move:-move;
  if(fabsf(old-driveRPM)>0.001f){
    if(!applySpeed(driveRPM)){trip("STEP PWM failure");return;}
    settledSince=now;samples=0;windowValid=false;estimatedRPM=NAN;
  }
}
bool writeReg(uint8_t r,uint8_t v){Wire.beginTransmission(mpuAddr);Wire.write(r);Wire.write(v);return Wire.endTransmission()==0;}
bool readReg(uint8_t addr,uint8_t reg,uint8_t* dst,uint8_t len){
  Wire.beginTransmission(addr);Wire.write(reg);if(Wire.endTransmission(false)!=0)return false;
  if(Wire.requestFrom(addr,len)!=len)return false;
  for(int i=0;i<len;i++){dst[i]=Wire.read();}
  return true;
}
bool resetFIFO(){
  return writeReg(0x23,0)&&writeReg(0x6A,0)&&writeReg(0x6A,4)
    &&writeReg(0x6A,0x40)&&writeReg(0x23,0x08);
}
bool initMPU(){
  for(uint8_t a=0x68;a<=0x69;a++){
    uint8_t id=0;if(!readReg(a,0x75,&id,1)||(id!=0x68&&id!=0x70))continue;
    mpuAddr=a;mpuID=id;
    if(!writeReg(0x6B,1))continue;
    delay(100);
    bool ok=writeReg(0x6C,0)&&writeReg(0x1A,2)&&writeReg(0x19,3)&&writeReg(0x1C,8);
    if(id==0x70)ok=ok&&writeReg(0x1D,2);
    if(ok&&resetFIFO())return true;
  }return false;
}
// In-place radix-2 FFT, no extra library.
void fft(){
  for(int i=1,j=0;i<N;i++){int bit=N>>1;for(;j&bit;bit>>=1)j^=bit;j^=bit;if(i<j){float t=re[i];re[i]=re[j];re[j]=t;t=im[i];im[i]=im[j];im[j]=t;}}
  for(int len=2;len<=N;len<<=1){float angle=-2*PI_F/len,cs=cosf(angle),sn=sinf(angle);
    for(int i=0;i<N;i+=len){float wr=1,wi=0;for(int j=0;j<len/2;j++){int a=i+j,b=a+len/2;float u=re[b]*wr-im[b]*wi,v=re[b]*wi+im[b]*wr;
      re[b]=re[a]-u;im[b]=im[a]-v;re[a]+=u;im[a]+=v;float t=wr*cs-wi*sn;wi=wr*sn+wi*cs;wr=t;}}
  }
}
void thermalFit(){
  fitReady=false;modelValid=false;mae=NAN;trainR=NAN;nTrain=nVal=0;
  float mat[3][4]={};heatMin=speedMin=1e9f;heatMax=speedMax=-1e9f;
  for(uint32_t i=0;i<dataset.n;i++){Point p=dataset.rows[i];if(p.validation){nVal++;continue;}nTrain++;
    float x[3]={1,p.heat/20,p.speed/300};heatMin=fminf(heatMin,p.heat);heatMax=fmaxf(heatMax,p.heat);speedMin=fminf(speedMin,p.speed);speedMax=fmaxf(speedMax,p.speed);
    for(int a=0;a<3;a++){for(int b=0;b<3;b++)mat[a][b]+=x[a]*x[b];mat[a][3]+=x[a]*p.measured;}
  }
  if(nTrain<8||heatMax-heatMin<0.5f||speedMax-speedMin<30)return;
  for(int a=0;a<3;a++){int pivot=a;for(int b=a+1;b<3;b++)if(fabsf(mat[b][a])>fabsf(mat[pivot][a]))pivot=b;
    if(fabsf(mat[pivot][a])<1e-5f)return;
    for(int j=0;j<4;j++){float t=mat[pivot][j];mat[pivot][j]=mat[a][j];mat[a][j]=t;}
    float d=mat[a][a];for(int j=0;j<4;j++)mat[a][j]/=d;
    for(int b=0;b<3;b++)if(b!=a){float k=mat[b][a];for(int j=0;j<4;j++)mat[b][j]-=k*mat[a][j];}
  }
  for(int i=0;i<3;i++)coef[i]=mat[i][3];
  fitReady=true;float sx=0,sy=0,sxx=0,syy=0,sxy=0,err=0;int valid=0;
  for(uint32_t i=0;i<dataset.n;i++){Point p=dataset.rows[i];float y=coef[0]+coef[1]*p.heat/20+coef[2]*p.speed/300;
    if(p.validation){if(p.heat>=heatMin&&p.heat<=heatMax&&p.speed>=speedMin&&p.speed<=speedMax){err+=fabsf(y-p.measured);valid++;}}
    else{sx+=y;sy+=p.measured;sxx+=y*y;syy+=p.measured*p.measured;sxy+=y*p.measured;}
  }
  float denom=sqrtf(fmaxf(0,(nTrain*sxx-sx*sx)*(nTrain*syy-sy*sy)));
  if(denom>1e-4f)trainR=(nTrain*sxy-sx*sy)/denom;
  if(valid)mae=err/valid;
  modelValid=valid>=3&&isfinite(mae)&&mae<=3.0f&&isfinite(trainR)&&trainR>=0.65f;
}
void classify(){
  if(!running||!windowValid||!stable())return;
  int b=speedBin(windowRPM);Bin &base=baseline[b];
  if(collecting){
    if(b!=collectBin){collecting=false;setAdvice("TRAINING CANCELLED","Speed changed during baseline capture.");return;}
    addStat(pending.vib,rms);if(currentValid){addStat(pending.amps,inputCurrent);addStat(pending.power,power);}
    if(isfinite(peakHz))addStat(pending.tone,peakHz);
    if(isfinite(temperature))addStat(pending.temp,temperature);
    collected++;
    if(collected>=8){base=pending;collecting=false;prefs.putBytes("baseline",&baseline,sizeof(baseline));setAdvice("BASELINE READY","Healthy reference saved for this speed.");}
    else setAdvice("TRAINING","Hold steady speed with a known healthy motor.");
    return;
  }
  bool hot=modelValid&&isfinite(temperature)&&thermalLimit>0&&temperature>=thermalLimit;
  if(hot&&!thermalLogged){logEvent("Estimated case temperature above configured limit");thermalLogged=true;}
  if(!hot)thermalLogged=false;
  bool futureRisk=!hot&&modelValid&&isfinite(forecast)&&thermalLimit>0&&forecast>=thermalLimit;
  if(futureRisk&&!forecastLogged){logEvent("60-second thermal trend reaches configured limit");forecastLogged=true;}
  if(!futureRisk)forecastLogged=false;
  if(base.vib.n<8){setAdvice(hot?"CRITICAL":futureRisk?"WARNING":"NOT TRAINED",hot?"Verify temperature using thermometer; stop and inspect.":futureRisk?"Estimated thermal trend crosses limit; verify temperature.":"Record healthy reference at this speed.");return;}
  bool vib=rms>upper(base.vib,0.12f);
  bool amps=currentValid&&base.amps.n>=8&&inputCurrent>upper(base.amps,0.08f);
  bool powerRise=currentValid&&base.power.n>=8&&power>upper(base.power,1.5f);
  bool reltemp=isfinite(temperature)&&base.temp.n>=8&&temperature>upper(base.temp,3.0f);
  bool abnormal=vib||amps||powerRise||hot||reltemp;
  abnormalStreak=abnormal?abnormalStreak+1:0;
  if(hot||abnormalStreak>=3){
    setAdvice("CRITICAL",vib?"Inspect bearing, alignment and mounting (vibration anomaly).":(amps||powerRise)?"Check mechanical load, driver and supply; power is above its healthy trend.": "Verify case temperature and inspect cooling or load.");
    if(!anomalyLogged){logEvent(vib?"Persistent vibration anomaly":(amps||powerRise)?"Persistent input-power/current anomaly":"Thermal anomaly");anomalyLogged=true;}
  } else if(abnormal){setAdvice("WARNING",powerRise?"Operating power is above its healthy reference.":"Abnormal window; checking persistence.");}
  else if(futureRisk){setAdvice("WARNING","Projected case temperature crosses limit. Verify with thermometer.");anomalyLogged=false;}
  else {setAdvice("NORMAL","Within learned healthy vibration band; check physical condition periodically.");anomalyLogged=false;}
}
void processWindow(){
  float ss=0,pk=0,mean[3]={};
  for(int a=0;a<3;a++){for(int i=0;i<N;i++)mean[a]+=raw[a][i];mean[a]/=N;}
  for(int i=0;i<N;i++){float s=0;for(int a=0;a<3;a++){float v=raw[a][i]-mean[a];s+=v*v;}ss+=s;pk=fmaxf(pk,sqrtf(s));}
  rms=sqrtf(ss/N);peak=pk;crest=rms>1e-6f?peak/rms:0;
  memset(powers,0,sizeof(powers));
  for(int a=0;a<3;a++){
    for(int i=0;i<N;i++){re[i]=(raw[a][i]-mean[a])*(0.5f-0.5f*cosf(2*PI_F*i/(N-1)));im[i]=0;}
    fft();for(int k=1;k<N/2;k++)powers[k]+=re[k]*re[k]+im[k]*im[k];
  }
  int strongest=1;for(int k=2;k<N/2;k++)if(powers[k]>powers[strongest])strongest=k;
  peakHz=strongest*(float)FS/N;
  for(int k=0;k<SPEC;k++)spectrum[k]=4*sqrtf(powers[k])/N; // approximate combined amplitude
  estimatedRPM=NAN;
  if(running&&stable()&&windowRPM>=MIN_RPM-0.1f){
    float expected=windowRPM/60;
    int lo=max(1,(int)floorf(expected*0.75f*N/FS)),hi=min(N/2-2,(int)ceilf(expected*1.25f*N/FS));
    int best=lo;for(int k=lo+1;k<=hi;k++)if(powers[k]>powers[best])best=k;
    // Candidate must be a local peak, above noise, and near the commanded fundamental.
    float noise=0;int n=0;for(int k=1;k<min(126,N/2);k++)if(abs(k-best)>2){noise+=powers[k];n++;}
    noise/=max(1,n);
    if(best>0&&powers[best]>powers[best-1]&&powers[best]>=powers[best+1]&&powers[best]>8*fmaxf(noise,1e-7f)&&spectrum[best]>0.025f){
      float a=powers[best-1],b=powers[best],c=powers[best+1],d=a-2*b+c;
      float off=fabsf(d)>1e-8f?constrain(0.5f*(a-c)/d,-0.5f,0.5f):0;
      float candidate=(best+off)*FS/N*60;
      if(fabsf(candidate-windowRPM)<0.25f*windowRPM)estimatedRPM=candidate;
    }
  }
  windowValid=true;lastWindow=millis();classify();
}
// The MPU collects accelerometer samples on its own 250 Hz clock.
// Drain its FIFO in small bursts, preserving sample spacing during web/FFT work.
void sampleSensor(){
  if(!mpuReady||millis()-lastFifo<5)return;
  lastFifo=millis();
  uint8_t countBytes[2], status=0;
  if(!readReg(mpuAddr,0x3A,&status,1)||!readReg(mpuAddr,0x72,countBytes,2)){
    if(samples)missed++;
    samples=0;
    if(running&&millis()-lastGoodMPU>500)trip("MPU communication lost");
    return;
  }
  int count=(int(countBytes[0])<<8)|countBytes[1];
  if((status&0x10)||count>=500){
    missed++;samples=0;windowValid=false;
    if(!resetFIFO()&&running)trip("MPU FIFO recovery failed");
    return;
  }
  if(count<6){
    if(running&&millis()-lastGoodMPU>500)trip("MPU samples stopped");
    return;
  }
  int packets=min(12,count/6);uint8_t bytes[72];
  if(!readReg(mpuAddr,0x74,bytes,packets*6)){
    missed++;samples=0;windowValid=false;
    if(!resetFIFO()&&running)trip("MPU FIFO read failed");
    if(running&&millis()-lastGoodMPU>500)trip("MPU communication lost");
    return;
  }
  lastGoodMPU=millis();
  if(running&&!stable()){samples=0;return;}
  for(int j=0;j<packets;j++){
    if(samples==0)windowRPM=driveRPM;
    for(int a=0;a<3;a++){
      int i=j*6+a*2;
      int16_t value=(int16_t)((uint16_t)bytes[i]<<8|bytes[i+1]);
      raw[a][samples]=value*(9.80665f/8192.0f);
    }
    if(++samples==N){samples=0;processWindow();}
  }
}
void readCurrent(){
  uint32_t now=millis();if(now-lastADC<20)return;float dt=fminf((now-lastADC)/1000.0f,0.2f);lastADC=now;
  if(!currentReady){currentValid=false;temperature=forecast=NAN;return;}
  float mv=analogReadMilliVolts(CURRENT_PIN);
  if(mv<10||mv>2450){currentValid=false;temperature=forecast=NAN;return;}
  float inst=(mv-zeroMV)/(DIVIDER*sensitivity);
  inputCurrent+=0.08f*(inst-inputCurrent);
  currentValid=true;
  power=SUPPLY_V*fmaxf(0,inputCurrent);if(running)energy+=power*dt;
  heatProxy+=(1-expf(-dt/60.0f))*(power-heatProxy);
  if(modelValid&&heatProxy>=heatMin&&heatProxy<=heatMax&&driveRPM>=speedMin&&driveRPM<=speedMax){
    temperature=coef[0]+coef[1]*heatProxy/20+coef[2]*driveRPM/300;
    float h60=power+(heatProxy-power)*expf(-1);
    forecast=h60>=heatMin&&h60<=heatMax?coef[0]+coef[1]*h60/20+coef[2]*driveRPM/300:NAN;
  }else temperature=forecast=NAN;
}
String num(float v,int digits=3){return isfinite(v)?String(v,digits):String("null");}
String quoted(const char* s){String q="\"";for(;*s;s++){if(*s=='"'||*s=='\\')q+='\\';if((unsigned char)*s>=32)q+=*s;}q+='"';return q;}
void state(){
  lastLink=millis();String j;j.reserve(7600);
  j+="{\"running\":"+String(running?"true":"false");j+=",\"latched\":"+String(latched?"true":"false");
  j+=",\"mpu\":"+String(mpuReady?"true":"false");j+=",\"target\":"+num(target);j+=",\"drive\":"+num(driveRPM);
  j+=",\"estimated\":"+num(windowValid?estimatedRPM:NAN);j+=",\"rms\":"+num(windowValid?rms:NAN);j+=",\"peak\":"+num(windowValid?peak:NAN);j+=",\"crest\":"+num(windowValid?crest:NAN);
  j+=",\"window\":"+String(windowValid?"true":"false");j+=",\"missed\":"+String(missed);j+=",\"current\":"+num(currentValid?inputCurrent:NAN);
  j+=",\"power\":"+num(currentValid?power:NAN);j+=",\"energy\":"+num(energy);j+=",\"temp\":"+num(temperature);j+=",\"forecast\":"+num(forecast);
  j+=",\"health\":"+quoted(health);j+=",\"advice\":"+quoted(advice);j+=",\"alert\":"+quoted(alert);
  j+=",\"baseline\":"+String(baseline[speedBin(target)].vib.n);j+=",\"collecting\":"+String(collecting?"true":"false");j+=",\"collected\":"+String(collected);
  j+=",\"sensitivity\":"+num(sensitivity,0);j+=",\"limit\":"+num(thermalLimit,0);j+=",\"nTrain\":"+String(nTrain);j+=",\"nVal\":"+String(nVal);j+=",\"mae\":"+num(mae);j+=",\"r\":"+num(trainR);j+=",\"modelValid\":"+String(modelValid?"true":"false");
  char eq[90]="";if(fitReady)snprintf(eq,sizeof(eq),"T = %.2f + %.3f Pfiltered + %.3f RPM",coef[0],coef[1]/20,coef[2]/300);j+=",\"equation\":"+quoted(eq);
  j+=",\"spectrum\":[";for(int k=0;k<SPEC;k++){if(k)j+=',';j+=num(windowValid?spectrum[k]:0,4);}j+="],\"events\":[";
  for(uint32_t i=0;i<journal.count;i++){if(i)j+=',';Event &e=journal.rows[(journal.head+MAX_EVENTS-1-i)%MAX_EVENTS];
    j+="{\"epoch\":"+String((unsigned long)e.epoch)+",\"uptime\":"+String(e.uptime)+",\"reason\":"+quoted(e.reason)+",\"rpm\":"+num(e.rpm)+",\"vib\":"+num(e.vib)+",\"temp\":"+num(e.temp)+"}";}
  j+="]}";server.send(200,"application/json",j);
}
void reply(const char* msg,int code=200){server.send(code,"text/plain",msg);}
bool argFloat(const char* key,float& out){if(!server.hasArg(key))return false;String s=server.arg(key);char* end=nullptr;out=strtof(s.c_str(),&end);return end!=s.c_str()&&*end==0&&isfinite(out);}
void routes(){
  server.on("/",HTTP_GET,[]{server.send_P(200,"text/html",PAGE);});
  server.on("/api/state",HTTP_GET,state);
  server.on("/api/time",HTTP_POST,[]{if(!server.hasArg("epoch")){reply("Missing time",400);return;}uint64_t t=strtoull(server.arg("epoch").c_str(),nullptr,10);if(t>1700000000ULL&&t<4100000000ULL){syncEpoch=t;syncMillis=millis();reply("Time synced");}else reply("Invalid time",400);});
  server.on("/api/speed",HTTP_POST,[]{float rpm;if(!argFloat("rpm",rpm)||rpm<MIN_RPM||rpm>MAX_RPM){reply("Invalid RPM",400);return;}if(latched){reply("Fault latched; reset first",409);return;}
    if(running&&fabsf(rpm-target)>JUMP){char m[84];snprintf(m,sizeof(m),"Abrupt speed command: %.0f to %.0f RPM",target,rpm);trip(m);reply("Motor disabled: abrupt speed command",409);return;}
    if(collecting&&fabsf(rpm-target)>0.1f)collecting=false;
    if(fabsf(rpm-target)>0.1f){abnormalStreak=0;anomalyLogged=false;}target=rpm;if(running&&fabsf(target-driveRPM)>0.5f)setAdvice("RAMPING","Waiting for steady operating speed.");reply("Target speed accepted");});
  server.on("/api/start",HTTP_POST,[]{if(running){reply("Already running");return;}if(latched||!mpuReady||!pwmReady||millis()-lastGoodMPU>1000){reply("Start blocked: check fault, MPU and PWM",409);return;}
    driveRPM=5;digitalWrite(DIR_PIN,HIGH);if(!applySpeed(driveRPM)){trip("STEP PWM initialization failure");reply("PWM failed",500);return;}
    lastLink=lastRamp=settledSince=millis();energy=0;running=true;samples=0;windowValid=false;abnormalStreak=0;anomalyLogged=false;thermalLogged=false;forecastLogged=false;
    digitalWrite(ENABLE_PIN,LOW);setAdvice("RAMPING","Waiting for steady operating speed.");reply("Motor started");});
  server.on("/api/stop",HTTP_POST,[]{motorOff();reply("Motor torque disabled");});
  server.on("/api/reset",HTTP_POST,[]{motorOff();latched=false;alert[0]=0;setAdvice("STOPPED","Fault cleared; press Start to run.");reply("Fault cleared. Motor remains stopped.");});
  server.on("/api/train",HTTP_POST,[]{if(!stable()||collecting){reply("Wait for steady speed; finish existing capture",409);return;}collectBin=speedBin(target);pending=Bin{};samples=0;collected=0;collecting=true;setAdvice("TRAINING","Use a known healthy motor.");reply("Healthy baseline capture started");});
  server.on("/api/zero",HTTP_POST,[]{float s;if(running||!argFloat("sens",s)||(s!=185&&s!=100&&s!=66)){reply("Stop motor and select correct ACS712 type",400);return;}
    float sum=0;for(int i=0;i<128;i++)sum+=analogReadMilliVolts(CURRENT_PIN);float z=sum/128;if(z<1000||z>2000){reply("Zero voltage abnormal: check 5 V and divider",409);return;}
    bool learned=dataset.n>0;
    for(int i=0;i<BINS;i++)if(baseline[i].amps.n||baseline[i].temp.n)learned=true;
    if(learned&&(s!=sensitivity||fabsf(z-zeroMV)>25)){
      reply("Calibration changed significantly. Export history and clear learned data before recalibrating.",409);return;
    }
    inputCurrent=0;cfg.zero=zeroMV=z;cfg.sens=sensitivity=s;cfg.calibrated=1;currentReady=true;saveConfig();reply("Current zero saved; verify using multimeter");});
  server.on("/api/limit",HTTP_POST,[]{float v;if(running||!argFloat("limit",v)||v<0||v>120){reply("Stop motor and enter a verified case limit (0 disables)",400);return;}cfg.limit=thermalLimit=v;saveConfig();reply("Temperature alert limit saved");});
  server.on("/api/point",HTTP_POST,[]{float t,v;if(!currentValid||!argFloat("temp",t)||t<0||t>120||!argFloat("validation",v)||(v!=0&&v!=1)||dataset.n>=MAX_POINTS){reply("Need calibrated current, actual measured temperature and free sample slot",409);return;}if(running&&!stable()){reply("Wait for steady speed before recording",409);return;}dataset.rows[dataset.n++]={heatProxy,driveRPM,t,(uint8_t)v};prefs.putBytes("dataset",&dataset,sizeof(dataset));thermalFit();reply("Actual measured temperature sample saved");});
  server.on("/api/fit",HTTP_POST,[]{thermalFit();reply(modelValid?"Regression passed provisional validation":"Insufficient or poor-quality training/validation data");});
  server.on("/api/clear-model",HTTP_POST,[]{if(running){reply("Stop motor before clearing models",409);return;}dataset=Dataset{};memset(baseline,0,sizeof(baseline));prefs.putBytes("dataset",&dataset,sizeof(dataset));prefs.putBytes("baseline",&baseline,sizeof(baseline));thermalFit();temperature=forecast=NAN;reply("Learned models cleared; fault history retained");});
  server.on("/api/history.csv",HTTP_GET,[]{
    String csv="epoch_seconds,uptime_seconds,event,drive_rpm,rms_m_s2,estimated_case_c\n";
    for(uint32_t i=0;i<journal.count;i++){Event &e=journal.rows[(journal.head+MAX_EVENTS-1-i)%MAX_EVENTS];
      csv+=String((unsigned long)e.epoch)+","+String(e.uptime)+","+quoted(e.reason)+","+num(e.rpm)+","+num(e.vib)+","+num(e.temp)+"\n";}
    server.sendHeader("Content-Disposition","attachment; filename=spindle_faults.csv");
    server.send(200,"text/csv",csv);
  });
  server.onNotFound([](){reply("Not found",404);});server.begin();
}
void setup(){
  digitalWrite(ENABLE_PIN,HIGH);pinMode(ENABLE_PIN,OUTPUT);pinMode(DIR_PIN,OUTPUT);digitalWrite(DIR_PIN,HIGH);pinMode(STEP_PIN,OUTPUT);digitalWrite(STEP_PIN,LOW);
  pwmReady=ledcAttach(STEP_PIN,1600,8);if(pwmReady)ledcWrite(STEP_PIN,0);
  prefs.begin("spindle-v1",false);
  if(prefs.getBytesLength("config")==sizeof(cfg))prefs.getBytes("config",&cfg,sizeof(cfg));
  // This build is specifically configured for the user's ACS712 20A module.
  // Replace a previously saved 5A/default calibration so it cannot be misused.
  if(cfg.sens!=100.0f){cfg.zero=1293.7f;cfg.sens=100.0f;cfg.calibrated=0;saveConfig();}
  if(prefs.getBytesLength("journal")==sizeof(journal))prefs.getBytes("journal",&journal,sizeof(journal));
  if(journal.head>=MAX_EVENTS||journal.count>MAX_EVENTS)journal=Journal{};
  if(prefs.getBytesLength("baseline")==sizeof(baseline))prefs.getBytes("baseline",&baseline,sizeof(baseline));
  if(prefs.getBytesLength("dataset")==sizeof(dataset))prefs.getBytes("dataset",&dataset,sizeof(dataset));
  if(dataset.n>MAX_POINTS)dataset=Dataset{};
  zeroMV=cfg.zero;sensitivity=cfg.sens;thermalLimit=cfg.limit;currentReady=cfg.calibrated&&sensitivity>0;
  thermalFit();
  analogReadResolution(12);analogSetPinAttenuation(CURRENT_PIN,ADC_11db);
  Wire.begin(SDA_PIN,SCL_PIN);Wire.setClock(400000);Wire.setTimeOut(20);mpuReady=initMPU();
  if(mpuReady){lastGoodMPU=millis();}else setAdvice("MPU NOT FOUND","Check SDA, SCL, power and sensor ID.");
  WiFi.mode(WIFI_AP);WiFi.softAP(AP_SSID,AP_PASSWORD);routes();lastFifo=millis();lastADC=millis();
}
void loop(){
  if(running&&millis()-lastLink>LINK_TIMEOUT)trip("Dashboard heartbeat lost");
  ramp();sampleSensor();readCurrent();server.handleClient();
  if(windowValid&&millis()-lastWindow>8000){windowValid=false;estimatedRPM=NAN;}
  if(!running&&!latched&&(!mpuReady||millis()-lastGoodMPU>1500)){static uint32_t lastTry=0;if(millis()-lastTry>=3000){lastTry=millis();mpuReady=initMPU();if(mpuReady)lastGoodMPU=millis();}}
  delay(0);
}
