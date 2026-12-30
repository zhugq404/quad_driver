#include "rc_link.h"
#include "config.h"
#include <WiFi.h>
#include <ArduinoJson.h>

RcLink* RcLink::self_ = nullptr;

// ===========================================================================
// 手机端控制页面（纯 HTML/JS，无需任何外部资源，断网也能用）
//   - 全中文、深色，竖屏/横屏自动换布局（横屏时按钮变成左侧一列，摇杆更大）
//   - 摇杆直径 --pad = min(46vmin,46vw,300px)，比旧版大一圈、行程加长到 ±37%
//   - 摇杆下方实时显示百分比，带 4.5% 死区（手上不动时不会抖出指令）
//   - 顶部状态条：模式 / 电压 / 姿态 / 高度 / 定高目标 / 电池
//   - 按钮：解锁 / 一键起飞 / 自动降落 / 定高 / 无头 / 水平校准 + 目标高度输入
//   - "调试"按钮打开调试面板，可发命令做校准（用户自己就能调参）
// ===========================================================================
static const char INDEX_HTML[] PROGMEM = R"HTML(
<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no,viewport-fit=cover">
<title>四轴飞行器遥控</title>
<style>
:root{
  --pad:min(46vmin,46vw,300px);
  --bg:#0f1318; --fg:#e8eef2; --sub:#8b97a3; --line:#242c35;
  --acc:#2ea3ff; --ok:#37c871; --warn:#f0a02a; --bad:#e5484d;
}
*{box-sizing:border-box;-webkit-tap-highlight-color:transparent}
html,body{margin:0;height:100%}
body{
  background:var(--bg);color:var(--fg);
  font-family:system-ui,-apple-system,"PingFang SC","Microsoft YaHei","Heiti SC",sans-serif;
  display:flex;flex-direction:column;height:100vh;height:100dvh;overflow:hidden;
  user-select:none;-webkit-user-select:none;
  padding:env(safe-area-inset-top) env(safe-area-inset-right)
          env(safe-area-inset-bottom) env(safe-area-inset-left);
}
#top{display:flex;flex-wrap:wrap;justify-content:center;gap:5px;padding:5px 6px;font-size:12px}
.chip{background:#171d24;border:1px solid var(--line);border-radius:999px;
      padding:3px 9px;white-space:nowrap}
.chip b{font-weight:600;color:#fff}
#dbg{background:#202d3a;border-color:#2f4256;color:#9fd0ff;cursor:pointer}
#conn{color:var(--warn)}
#main{flex:1;min-height:0;display:flex;flex-direction:column;gap:6px;padding:0 6px}
#side{display:flex;flex-wrap:wrap;gap:6px;justify-content:center;align-items:stretch}
#side button{flex:1 1 auto;min-width:72px;padding:10px 8px;border:0;border-radius:12px;
     font-size:14px;font-weight:600;color:#fff;background:#3b4650}
#side button:active{filter:brightness(1.3)}
#side button:disabled{opacity:.4}
#arm.on{background:var(--bad)}
#to{background:#1f6b45}
#ld{background:#1f4f6b}
#ah.on,#hl.on{background:var(--acc);color:#04121e}
#cal{background:#26323e;font-size:13px}
#altbox{display:flex;flex:2 1 180px;min-width:160px}
#altin{flex:1;min-width:0;background:#131c25;border:1px solid var(--line);border-right:0;
     border-radius:12px 0 0 12px;color:#fff;padding:10px 4px;font-size:15px;text-align:center}
#altset{border-radius:0 12px 12px 0;background:var(--acc);color:#04121e;min-width:60px}
#stage{flex:1;min-height:0;display:flex;align-items:center;justify-content:space-evenly;gap:8px}
.wrap{display:flex;flex-direction:column;align-items:center;gap:3px;min-width:0}
.pad{position:relative;width:var(--pad);height:var(--pad);border-radius:50%;
     background:radial-gradient(circle at 50% 38%,#1b232b,#121821 72%);
     border:2px solid #2a333d;box-shadow:inset 0 0 22px #0007,0 4px 14px #0006}
.pad::after{content:"";position:absolute;left:50%;top:50%;width:74%;height:74%;
     transform:translate(-50%,-50%);border-radius:50%;border:1px dashed #2a333d}
.knob{position:absolute;width:26%;height:26%;left:50%;top:50%;border-radius:50%;
     background:radial-gradient(circle at 40% 35%,#7cc7ff,var(--acc));
     transform:translate(-50%,-50%);box-shadow:0 0 12px #2ea3ff88}
.cap{font-size:11px;line-height:1.35;color:var(--sub);text-align:center}
.cap b{display:block;color:#c8d2dc;font-size:12px;font-weight:600}
.val{font-size:12px;color:#9fd0ff;font-family:ui-monospace,Consolas,monospace;white-space:nowrap}
.pad,.knob,#stage{touch-action:none}
#hint{height:16px;text-align:center;font-size:12px;color:var(--warn);opacity:0;
      transition:opacity .2s;padding:0 8px}

/* ---------- 调试面板 ---------- */
#panel{position:fixed;inset:0;z-index:9;display:none;flex-direction:column;gap:6px;
       padding:calc(8px + env(safe-area-inset-top)) 8px calc(8px + env(safe-area-inset-bottom));
       background:#0b0f14f7}
#panel.on{display:flex}
#ptop{display:flex;align-items:center;justify-content:space-between;font-size:15px;font-weight:600}
#pclose{background:#26323e;color:#cfe3f5;border:0;border-radius:10px;padding:8px 16px;font-size:14px}
#plive{font-family:ui-monospace,Consolas,monospace;font-size:12px;color:#cfe3f5;
       background:#131c25;border:1px solid var(--line);border-radius:10px;padding:6px 8px;text-align:center}
#plog{flex:1;min-height:0;overflow:auto;white-space:pre-wrap;word-break:break-all;
      font-family:ui-monospace,Consolas,monospace;font-size:12px;line-height:1.5;
      background:#0e141b;border:1px solid var(--line);border-radius:10px;padding:8px;color:#c9d6e2}
#pbtns{display:grid;grid-template-columns:1fr 1fr;gap:6px}
#pbtns button{background:#22303d;color:#dfeaf4;border:1px solid #33465a;border-radius:10px;
      padding:10px 4px;font-size:13px}
#pbtns button:active{background:#2ea3ff33}
#prow{display:flex;gap:6px}
#pin{flex:1;min-width:0;background:#131c25;border:1px solid var(--line);border-radius:10px;
     color:#e8eef2;padding:10px;font-size:14px}
#psend{background:var(--acc);color:#04121e;border:0;border-radius:10px;padding:10px 18px;
     font-size:14px;font-weight:700}
/* 横屏（高度不足）：按钮挪到左边一列，把纵向空间全留给摇杆 */
@media (max-height:440px){
  #top{padding:2px 6px;font-size:11px;gap:4px}
  #main{flex-direction:row;align-items:stretch;padding:0 6px 4px}
  #side{flex-direction:column;flex-wrap:nowrap;width:108px;min-width:108px;gap:5px}
  #side button{flex:0 0 auto;padding:7px 2px;font-size:13px;min-width:0}
  #altbox{flex:0 0 auto;min-width:0}
  #altin{padding:7px 2px;font-size:13px}
  #altset{min-width:0;padding:7px 2px;font-size:12px}
  #hint{height:14px}
  #pbtns button{padding:7px 2px;font-size:12px}
}
</style>
</head>
<body>
<div id="top">
  <span class="chip" id="conn">连接中…</span>
  <span class="chip" id="dbg">调试</span>
  <span class="chip" id="mode">待机</span>
  <span class="chip"><span id="vs">电压</span> <b id="v">--</b> V</span>
  <span class="chip">横滚 <b id="r">--</b>° 俯仰 <b id="p">--</b>°</span>
  <span class="chip">高度 <b id="alt">--</b> m</span>
  <span class="chip" id="tgt">定高 关</span>
  <span class="chip" id="st">电池 --</span>
</div>
<div id="main">
  <div id="side">
    <button id="arm">解锁</button>
    <button id="to">一键起飞</button>
    <button id="ld">自动降落</button>
    <button id="ah">定高</button>
    <button id="hl">无头</button>
    <button id="cal">水平校准</button>
    <div id="altbox">
      <input id="altin" type="number" step="0.1" min="0.2" max="3" value="1.0"
             inputmode="decimal" autocapitalize="off" autocorrect="off">
      <button id="altset">定高</button>
    </div>
  </div>
  <div id="stage">
    <div class="wrap">
      <div class="pad" id="padL"><div class="knob" id="kL"></div></div>
      <div class="val" id="vL">油门 0% ｜ 偏航 0%</div>
      <div class="cap"><b>左摇杆</b>上下 油门 ｜ 左右 偏航<br>定高时：居中 = 保持高度</div>
    </div>
    <div class="wrap">
      <div class="pad" id="padR"><div class="knob" id="kR"></div></div>
      <div class="val" id="vR">前 0% ｜ 右 0%</div>
      <div class="cap"><b>右摇杆</b>上下 俯仰 ｜ 左右 横滚<br>松手自动回中</div>
    </div>
  </div>
</div>
<div id="hint"></div>

<div id="panel">
  <div id="ptop"><span>调试面板</span><button id="pclose">关闭</button></div>
  <div id="plive">横滚 --° ｜ 俯仰 --° ｜ 高度 -- m ｜ 电压 -- V</div>
  <div id="plog"></div>
  <div id="pbtns">
    <button data-cmd="lvl">① 方向校准·平放</button>
    <button data-cmd="nose">② 方向校准·机头朝上</button>
    <button data-cmd="ca">③ 水平校准（陀螺+水平）</button>
    <button data-cmd="ps">查看状态</button>
    <button data-cmd="bat">电池诊断</button>
    <button data-cmd="ah">定高 开/关</button>
    <button data-cmd="hl">无头 开/关</button>
    <button data-cmd="to">一键起飞</button>
    <button data-cmd="ld">自动降落</button>
    <button data-cmd="rst">恢复默认轴向</button>
    <button data-cmd="tmap">方向算法自检</button>
    <button data-cmd="help">命令帮助</button>
  </div>
  <div id="prow">
    <input id="pin" placeholder="命令：ca / ps / bat / g1.5 / ah / hl / to / ld" autocapitalize="off" autocorrect="off">
    <button id="psend">发送</button>
  </div>
</div>

<script>
var st={t:0,r:0,p:0,y:0,a:0};
function $(id){return document.getElementById(id);}
var armBtn=$('arm'),calBtn=$('cal'),hint=$('hint');
var toBtn=$('to'),ldBtn=$('ld'),ahBtn=$('ah'),hlBtn=$('hl'),altSet=$('altset');
function showHint(m,ms){hint.textContent=m;hint.style.opacity='1';
  clearTimeout(showHint._t);showHint._t=setTimeout(function(){hint.style.opacity='0';},ms||2200);}
function updateArm(){armBtn.textContent=st.a?'上锁':'解锁';armBtn.classList.toggle('on',st.a===1);}
function setConn(ok){
  $('conn').textContent=ok?'已连接':'已断开';
  $('conn').style.color=ok?'var(--ok)':'var(--bad)';
  armBtn.disabled=!ok;calBtn.disabled=!ok;toBtn.disabled=!ok;ldBtn.disabled=!ok;
  ahBtn.disabled=!ok;hlBtn.disabled=!ok;altSet.disabled=!ok;
}

var ws=new WebSocket('ws://'+location.hostname+':81');
ws.onopen=function(){setConn(true);};
ws.onclose=function(){setConn(false);st.a=0;updateArm();
  setTimeout(function(){location.reload();},2000);};
ws.onmessage=function(e){
  var d;try{d=JSON.parse(e.data);}catch(err){return;}
  if(d.msg!==undefined){showHint(d.msg,3000);return;}
  if(d.log!==undefined){plogAdd(d.log);return;}
  if(d.v===undefined)return;
  telemetry(d);
};
setInterval(function(){if(ws.readyState===1)ws.send(JSON.stringify(st));},20);

function telemetry(d){
  var sen=(d.sense===undefined)?1:(+d.sense);
  if(sen){$('vs').textContent='电压';$('v').textContent=(+d.v).toFixed(2);}
  else   {$('vs').textContent='未接检测线';$('v').textContent='--';}
  $('r').textContent=(+d.r).toFixed(0);
  $('p').textContent=(+d.p).toFixed(0);
  $('alt').textContent=(+d.alt).toFixed(1);
  var md={FLY:'飞行中','FLY-IDLE':'飞行·已锁',IDLE:'待机'}[d.mode]||d.mode||'--';
  if(d.act==='TAKEOFF')md='自动起飞…';else if(d.act==='LAND')md='自动降落…';
  $('mode').textContent=md;
  $('tgt').textContent=d.ah?('定高 '+(+d.cur).toFixed(2)+'→'+(+d.tgt).toFixed(2)+' m'):'定高 关';
  var m={OK:['正常','var(--ok)'],WARN:['电量低','var(--warn)'],
         CRITICAL:['电压过低','var(--bad)'],DEAD:['已耗尽','var(--bad)']}[d.st]||[d.st||'--','var(--sub)'];
  var el=$('st');
  el.textContent=sen?('电池 '+m[0]):'电池 --';
  el.style.color=sen?m[1]:'var(--sub)';
  ahBtn.classList.toggle('on',!!d.ah);
  hlBtn.classList.toggle('on',!!d.hl);
  $('plive').textContent='横滚 '+(+d.r).toFixed(1)+'° ｜ 俯仰 '+(+d.p).toFixed(1)+'° ｜ 高度 '
     +(+d.alt).toFixed(2)+' m ｜ 电压 '+(sen?(+d.v).toFixed(2)+' V':'未接')
     +(d.ah?(' ｜ 悬停油门 '+(+d.hov).toFixed(2)):'');
}

/* ---------- 虚拟摇杆 ---------- */
function dz(v){var d=0.045;if(v>d)return (v-d)/(1-d);if(v<-d)return (v+d)/(1-d);return 0;}
function padBind(pad,knob,onMove,keepY){
  var id=null,lastY=0;
  function render(x,y){knob.style.left=(50+x*37)+'%';knob.style.top=(50+y*37)+'%';}
  function use(e){
    var r=pad.getBoundingClientRect();
    var x=(e.clientX-r.left)/r.width*2-1;
    var y=(e.clientY-r.top)/r.height*2-1;
    var m=Math.hypot(x,y);if(m>1){x/=m;y/=m;}
    x=dz(x);y=dz(y);
    lastY=y;
    render(x,y);onMove(x,y,false);
  }
  function end(){
    id=null;
    var y=keepY?lastY:0;
    render(0,y);onMove(0,y,true);
  }
  pad.addEventListener('pointerdown',function(e){e.preventDefault();id=e.pointerId;
    if(pad.setPointerCapture)pad.setPointerCapture(id);use(e);});
  pad.addEventListener('pointermove',function(e){if(e.pointerId!==id)return;
    e.preventDefault();use(e);});
  pad.addEventListener('pointerup',function(e){if(e.pointerId!==id)return;e.preventDefault();end();});
  pad.addEventListener('pointercancel',function(e){if(e.pointerId!==id)return;end();});
  render(0,keepY?1:0);
}

padBind($('padL'),$('kL'),function(x,y,rel){
  st.y=-x;
  st.t=Math.min(1,Math.max(0,0.5-y*0.5));
  $('vL').textContent='油门 '+Math.round(st.t*100)+'% ｜ 偏航 '+Math.round(st.y*100)+'%';
},true);
padBind($('padR'),$('kR'),function(x,y,rel){
  st.r=x;st.p=y;
  $('vR').textContent='前 '+Math.round(-st.p*100)+'% ｜ 右 '+Math.round(st.r*100)+'%';
},false);

/* ---------- 按钮 ---------- */
armBtn.addEventListener('click',function(){
  if(!st.a&&st.t>=0.05){showHint('解锁前请先把油门拉到最低');return;}
  st.a=st.a?0:1;updateArm();
});
toBtn.addEventListener('click',function(){
  if(!st.a){st.a=1;updateArm();}      // 一键起飞内部会自己解锁
  sendCmd('to');
});
ldBtn.addEventListener('click',function(){ sendCmd('ld'); });
ahBtn.addEventListener('click',function(){ sendCmd('ah'); });
hlBtn.addEventListener('click',function(){ sendCmd('hl'); });
calBtn.addEventListener('click',function(){
  if(st.a){showHint('请先上锁再做水平校准');return;}
  sendCmd('ca');
});
altSet.addEventListener('click',function(){
  var v=parseFloat($('altin').value);
  if(isNaN(v)){showHint('请输入目标高度，例如 1.0');return;}
  if(v<0.2||v>3){showHint('目标高度范围 0.2 ~ 3.0 米');return;}
  sendCmd('g'+v.toFixed(2));
});

/* ---------- 调试面板 ---------- */
var panel=$('panel'),plog=$('plog'),firstOpen=true;
function plogAdd(s){plog.textContent+=s+'\n';plog.scrollTop=plog.scrollHeight;}
function sendCmd(c){
  if(!panel.classList.contains('on')){panel.classList.add('on');}
  if(ws.readyState!==1){plogAdd('【未连接】请检查 WiFi 是否连上 Quad-RC');return;}
  plogAdd('> '+c);
  ws.send(JSON.stringify({cmd:'dbg',s:c}));
}
$('dbg').addEventListener('click',function(){
  panel.classList.add('on');
  if(firstOpen){firstOpen=false;
    plogAdd('命令：ca=水平校准  lvl/nose=方向校准  ps=状态  bat=电池诊断');
    plogAdd('      ah=定高  hl=无头  to=一键起飞  ld=自动降落  g1.5=设定目标高度');
    plogAdd('推荐流程：① 方向校准（lvl 平放 → nose 机头朝上）② 水平校准（ca）');
    plogAdd('          ③ ps 查看状态：平放时角度≈0、电压与万用表一致');}
});
$('pclose').addEventListener('click',function(){panel.classList.remove('on');});
Array.prototype.forEach.call(document.querySelectorAll('#pbtns button'),function(b){
  b.addEventListener('click',function(){sendCmd(b.getAttribute('data-cmd'));});
});
$('psend').addEventListener('click',function(){
  var v=$('pin').value.trim();if(v){sendCmd(v);$('pin').value='';}
});
$('pin').addEventListener('keydown',function(e){if(e.key==='Enter')$('psend').click();});
setConn(false);updateArm();
</script>
</body></html>
)HTML";

// ===========================================================================
// 初始化
// ===========================================================================
bool RcLink::begin(const char* ssid, const char* password) {
    self_ = this;

    // 1. 开热点
    WiFi.mode(WIFI_AP);
    if (!WiFi.softAP(ssid, password)) {
        return false;
    }
    delay(100);

    // 2. HTTP 服务：提供控制页面
    server_.on("/", HTTP_GET, [this]() { this->handleRoot(); });
    server_.onNotFound([this]() { this->handleNotFound(); });
    server_.begin();

    // 3. WebSocket 服务
    ws_.begin();
    ws_.onEvent(RcLink::onWebSocketEvent);

    // 初始化时间戳，避免开机瞬间 isAlive() 误判为"遥控在线"
    cmd_.lastUpdateMs = millis();

    started_ = true;
    return true;
}

IPAddress RcLink::apIp() const {
    return WiFi.softAPIP();
}

void RcLink::handleRoot() {
    server_.send_P(200, "text/html", INDEX_HTML);
}

void RcLink::handleNotFound() {
    server_.send(404, "text/plain", "Not Found");
}

void RcLink::update() {
    if (!started_) return;
    server_.handleClient();
    ws_.loop();
}

bool RcLink::isAlive() const {
    return started_ && (millis() - cmd_.lastUpdateMs) < RC_TIMEOUT_MS;
}

bool RcLink::consumeDebugCommand(char* out, size_t n) {
    if (!dbgPending_) return false;
    dbgPending_ = false;
    if (out && n) {
        strncpy(out, dbgCmd_, n - 1);
        out[n - 1] = '\0';
    }
    return true;
}

// ===========================================================================
// 文字下发（提示条 / 调试日志）
// ===========================================================================
void RcLink::sendNotice(const char* msg) {
    if (!started_) return;

    StaticJsonDocument<224> doc;
    doc["msg"] = msg;

    char buf[224];
    const size_t n = serializeJson(doc, buf, sizeof(buf));
    ws_.broadcastTXT(buf, n);
}

void RcLink::sendLog(const char* text) {
    if (!started_) return;

    StaticJsonDocument<512> doc;
    doc["log"] = text;

    char buf[512];
    const size_t n = serializeJson(doc, buf, sizeof(buf));
    ws_.broadcastTXT(buf, n);
}

// ===========================================================================
// WebSocket 事件
// ===========================================================================
void RcLink::onWebSocketEvent(uint8_t num, WStype_t type,
                              uint8_t* payload, size_t length) {
    (void)num;

    switch (type) {
        case WStype_DISCONNECTED:
            if (self_) {
                // 手机断开：油门归零，进入失控保护
                self_->cmd_.throttle = 0;
                self_->cmd_.roll = 0;
                self_->cmd_.pitch = 0;
                self_->cmd_.yaw = 0;
                self_->cmd_.armed = false;
            }
            break;

        case WStype_TEXT: {
            if (!self_ || payload == nullptr || length == 0) return;

            // payload 不是以 '\0' 结尾，先拷贝
            char buf[160];
            const size_t n = (length < sizeof(buf) - 1) ? length : sizeof(buf) - 1;
            memcpy(buf, payload, n);
            buf[n] = '\0';

            StaticJsonDocument<192> doc;
            if (deserializeJson(doc, buf) != DeserializationError::Ok) return;

            // 调试命令（由主循环执行）
            if (doc.containsKey("cmd") && strcmp(doc["cmd"] | "", "dbg") == 0) {
                const char* s = doc["s"] | "";
                const size_t m = strnlen(s, sizeof(self_->dbgCmd_) - 1);
                memcpy(self_->dbgCmd_, s, m);
                self_->dbgCmd_[m] = '\0';
                self_->dbgPending_ = true;
                self_->cmd_.lastUpdateMs = millis();   // 调试期间不算失控
                return;
            }

            RcCommand& c = self_->cmd_;
            if (doc.containsKey("t")) c.throttle = doc["t"].as<float>();
            if (doc.containsKey("r")) c.roll     = doc["r"].as<float>();
            if (doc.containsKey("p")) c.pitch    = doc["p"].as<float>();
            if (doc.containsKey("y")) c.yaw      = doc["y"].as<float>();
            if (doc.containsKey("a")) c.armed    = (doc["a"].as<int>() != 0);

            // 输入限幅
            c.throttle = constrain(c.throttle, 0.0f, 1.0f);
            c.roll     = constrain(c.roll, -1.0f, 1.0f);
            c.pitch    = constrain(c.pitch, -1.0f, 1.0f);
            c.yaw      = constrain(c.yaw, -1.0f, 1.0f);

            c.lastUpdateMs = millis();
            break;
        }

        default:
            break;
    }
}

// ===========================================================================
// 遥测下发
// ===========================================================================
void RcLink::sendTelemetry(const Telemetry& t) {
    if (!started_) return;
    if (millis() - lastTelemetryMs_ < 100) return;   // 10Hz
    lastTelemetryMs_ = millis();

    StaticJsonDocument<320> doc;
    doc["v"]     = t.vbat;
    doc["r"]     = t.roll;
    doc["p"]     = t.pitch;
    doc["alt"]   = t.alt;
    doc["cur"]   = t.curAlt;
    doc["tgt"]   = t.tgt;
    doc["hov"]   = t.hover;
    doc["st"]    = t.st;
    doc["sense"] = t.sense ? 1 : 0;
    doc["mode"]  = t.mode;
    doc["ah"]    = t.altHold ? 1 : 0;
    doc["hl"]    = t.headless ? 1 : 0;
    if (t.autoAct && t.autoAct[0]) doc["act"] = t.autoAct;

    char buf[320];
    const size_t n = serializeJson(doc, buf, sizeof(buf));
    ws_.broadcastTXT(buf, n);
}
// 注：部分内容可能由AI生成
