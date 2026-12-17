/* CE224 Balance — C03: ESP32 Wi-Fi SoftAP remote control for the balancing robot.
 *
 * Wiring (Tier 3): ESP32 GPIO16 <- STM32 PD8 (USART3 TX) ; GPIO17 -> STM32 PD9 (RX), 115200 8N1.
 * Behaviour: SoftAP + DNSServer captive portal, HTTP joystick API (~15-25 ms on local AP),
 *           20 Hz `drv v t` feed with 350 ms ESP-side safety timeout, STM32 telemetry parsed
 *           into JSON, and the USB serial <-> UART2 passthrough of esp32_bridge_f01 kept intact.
 * Libraries: WiFi / WebServer / DNSServer only — all built into framework-arduinoespressif32,
 *            so `pio run` works offline with no downloads.
 */
#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <DNSServer.h>

/* ---------------- config ---------------- */
static const char    AP_SSID[]   = "CE224-Balance";
static const char    AP_PASS[]   = "CHANGE_ME_1234";
static const uint8_t AP_CHAN     = 6;
static const uint8_t AP_MAX_CONN = 2;

static const uint8_t  PIN_RX2 = 16;   /* <- STM32 PD8 TX */
static const uint8_t  PIN_TX2 = 17;   /* -> STM32 PD9 RX */

static const uint32_t DRV_PERIOD_MS = 50;    /* 20 Hz repeat while active */
static const uint32_t DRV_HOLD_MS   = 350;   /* no fresh /api/drv -> stop */
static const uint32_t TEL_STALE_MS  = 600;   /* telemetry considered lost */
static const int      DRV_V_MAX     = 1700;  /* ticks/s, matches STM32 BAL_V_TARGET_LIMIT */
static const int      DRV_T_MAX     = 25;    /* %, STM32 clamps +-25 */
static const uint16_t RXLINE_MAX      = 224;

/* ---------------- state ---------------- */
static WebServer server(80);
static DNSServer dns;

/* STM32 telemetry kept as text: JSON gets the exact numbers, no float parse/printf needed. */
static char     g_st[8]     = "---";
static char     g_ang[12]   = "0";
static char     g_rate[12]  = "0";
static char     g_u[12]     = "0";
static char     g_v[12]     = "0";
static char     g_enc[20]   = "0,0";
static char     g_raw[RXLINE_MAX]  = "";
static char     g_last[RXLINE_MAX] = "";   /* last stat / ok / err line */
static bool     g_telSeen   = false;
static uint32_t g_telMs     = 0;

static int      g_dtv       = 0;         /* active drive target */
static int      g_dtt       = 0;
static bool     g_drvActive = false;
static uint32_t g_drvCmdMs  = 0;
static uint32_t g_drvNextMs = 0;

static char     g_rx[RXLINE_MAX];
static uint8_t  g_rxLen     = 0;

/* ---------------- helpers ---------------- */
static int clampI(long v, int lo, int hi)
{
    return (int)(v < lo ? lo : (v > hi ? hi : v));
}

/* Copy a line, killing chars that would break the JSON string. */
static void copyLine(char *dst, size_t cap, const char *src)
{
    size_t i = 0;
    for (; src[i] && i < cap - 1; i++) {
        char c = src[i];
        dst[i] = (c == '"' || c == '\\') ? '_' : c;
    }
    dst[i] = 0;
}

/* Numeric/marker token guard; rejects anything JSON-hostile. */
static bool tokOk(const char *s, size_t n)
{
    if (n == 0 || n >= 16) return false;
    for (size_t i = 0; i < n; i++) {
        char c = s[i];
        if (!((c >= '0' && c <= '9') || (c >= 'A' && c <= 'Z') ||
              c == '-' || c == '+' || c == '.' || c == ','))
            return false;
    }
    return true;
}

static void setTok(char *dst, size_t cap, const char *s, size_t n)
{
    if (!tokOk(s, n)) return;            /* keep previous value on garbage */
    if (n >= cap) n = cap - 1;
    memcpy(dst, s, n);
    dst[n] = 0;
}

static void parseTelemetry(const char *line)
{
    copyLine(g_raw, sizeof g_raw, line);
    g_telMs   = millis();
    g_telSeen = true;

    const char *p = line;
    while (*p) {
        while (*p == ' ') p++;
        const char *eq = strchr(p, '=');
        if (!eq) break;
        const char *val = eq + 1;
        const char *end = strchr(val, ' ');
        if (!end) end = val + strlen(val);

        size_t klen = (size_t)(eq - p);
        size_t vlen = (size_t)(end - val);

        if (klen == 2 && !strncmp(p, "st", 2))        setTok(g_st,   sizeof g_st,   val, vlen);
        else if (klen == 3 && !strncmp(p, "ang", 3))  setTok(g_ang,  sizeof g_ang,  val, vlen);
        else if (klen == 4 && !strncmp(p, "rate", 4)) setTok(g_rate, sizeof g_rate, val, vlen);
        else if (klen == 3 && !strncmp(p, "enc", 3))  setTok(g_enc,  sizeof g_enc,  val, vlen);
        else if (klen == 1 && !strncmp(p, "u", 1))    setTok(g_u,    sizeof g_u,    val, vlen);
        else if (klen == 1 && !strncmp(p, "v", 1))    setTok(g_v,    sizeof g_v,    val, vlen);

        p = end;
    }
}

static void sendJson(const char *ack)
{
    char out[640];
    uint32_t age = g_telSeen ? (millis() - g_telMs) : 99999u;
    unsigned link = (g_telSeen && age <= TEL_STALE_MS) ? 1u : 0u;

    snprintf(out, sizeof out,
             "{\"st\":\"%s\",\"ang\":%s,\"rate\":%s,\"v\":%s,\"u\":%s,\"enc\":\"%s\","
             "\"tv\":%d,\"tt\":%d,\"link\":%u,\"age\":%lu,\"ack\":\"%s\","
             "\"raw\":\"%s\",\"stat\":\"%s\"}",
             g_st, g_ang, g_rate, g_v, g_u, g_enc,
             g_dtv, g_dtt, link, (unsigned long)age, ack ? ack : "",
             g_raw, g_last);
    server.sendHeader("Cache-Control", "no-store");
    server.send(200, "application/json", out);
}

static long argL(const char *name)
{
    String s = server.arg(name);
    if (s.length() == 0) return 0;
    char *end = nullptr;
    long r = strtol(s.c_str(), &end, 10);
    return (end && end != s.c_str()) ? r : 0;
}

/* ---------------- STM32 serial link ---------------- */
static void drvSend(int v, int t)
{
    Serial2.printf("drv %d %d\n", v, t);
}

static void drvStopOnce(void)
{
    g_drvActive = false;
    g_dtv = 0;
    g_dtt = 0;
    drvSend(0, 0);
}

static void drvTick(void)
{
    if (!g_drvActive) return;
    uint32_t now = millis();
    if (now - g_drvCmdMs > DRV_HOLD_MS) {   /* phone died / walked out of range */
        drvStopOnce();
        return;
    }
    if ((int32_t)(now - g_drvNextMs) >= 0) {
        g_drvNextMs = now + DRV_PERIOD_MS;
        drvSend(g_dtv, g_dtt);
    }
}

/* ---------------- command allowlist ---------------- */
static bool numArg(const char *s)
{
    size_t n = strlen(s);
    if (n == 0 || n > 10) return false;
    if (*s == '-' || *s == '+') s++;
    bool digit = false, dot = false;
    for (; *s; s++) {
        if (*s >= '0' && *s <= '9')  digit = true;
        else if (*s == '.' && !dot)  dot = true;
        else return false;
    }
    return digit;
}

static bool cmdAllowed(const char *c)
{
    static const char *const EXACT[] = { "stop", "arm", "disarm", "cal", "stat", "zero", "help" };
    static const char *const NUM[]   = { "kp ", "ki ", "kd ", "kv ", "kx ", "kyaw ",
                                         "off ", "kpb ", "kdb ", "dz ", "sign ", "gsign ",
                                         "kemf " };

    for (size_t i = 0; i < sizeof EXACT / sizeof EXACT[0]; i++)
        if (!strcmp(c, EXACT[i])) return true;

    if (!strncmp(c, "auto ", 5))
        return (c[5] == '0' || c[5] == '1') && c[6] == 0;

    for (size_t i = 0; i < sizeof NUM / sizeof NUM[0]; i++) {
        size_t len = strlen(NUM[i]);
        if (!strncmp(c, NUM[i], len)) return numArg(c + len);
    }
    return false;
}

/* ---------------- mobile UI (PROGMEM, zero external assets) ---------------- */
static const char PAGE_HTML[] PROGMEM = R"HTML(
<!DOCTYPE html>
<html lang="vi">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,viewport-fit=cover,maximum-scale=1,user-scalable=no">
<meta name="theme-color" content="#0c1016">
<title>CE224 Balance</title>
<style>
:root{--bg:#0c1016;--surf:#131922;--elev:#1a222e;--line:#253142;--txt:#e6edf3;--mut:#a7b5c6;--acc:#38bdf8;--acc-bg:#0d2738;--ok:#34d399;--warn:#fbbf24;--bad:#f87171;--stop:#dc2626}
*{box-sizing:border-box;margin:0;padding:0;-webkit-tap-highlight-color:transparent}
html{height:100%}
body{height:100dvh;overflow:hidden;background:var(--bg);color:var(--txt);font:500 14px/1.25 system-ui,-apple-system,"Segoe UI",Roboto,sans-serif;-webkit-user-select:none;user-select:none;overscroll-behavior:none;touch-action:manipulation}
.app{display:flex;flex-direction:column;gap:8px;height:100dvh;padding:10px 12px calc(10px + env(safe-area-inset-bottom))}
.top{display:flex;align-items:center;justify-content:space-between;gap:10px;order:1}
.brand{font-size:13px;font-weight:600}
.brand em{font-style:normal;color:var(--mut);font-weight:500}
.pills{display:flex;gap:6px}
.pill{font:600 11px/1 ui-monospace,monospace;letter-spacing:.5px;padding:5px 8px;border:1px solid var(--line);border-radius:6px;background:var(--surf);color:var(--mut);font-variant-numeric:tabular-nums;min-width:46px;text-align:center}
#st.arm{color:var(--ok);background:#0d2621;border-color:#1c4a3c}
#st.flt{color:var(--bad);background:#2a1416;border-color:#5b2426}
#link.ok{color:var(--ok)}
#link.slow{color:var(--warn)}
#link.lost{color:var(--bad)}
.tele{display:grid;grid-template-columns:repeat(3,1fr);gap:6px;order:2}
.m{background:var(--surf);border:1px solid var(--line);border-radius:8px;padding:7px 9px;min-width:0}
.m b{display:block;font:700 16px/1.1 ui-monospace,monospace;font-variant-numeric:tabular-nums;white-space:nowrap;overflow:hidden;text-overflow:ellipsis}
.m i{display:block;font-style:normal;font-size:9.5px;letter-spacing:.5px;text-transform:uppercase;color:var(--mut);margin-top:3px;white-space:nowrap}
.d1{display:none}
.hor{position:relative;height:7px;margin-top:5px;border-radius:2px;background:#0a0f15;overflow:hidden}
.hor::before{content:"";position:absolute;left:0;right:0;top:50%;height:1px;background:#33445a}
#hz{position:absolute;left:50%;top:0;bottom:0;width:2px;margin-left:-1px;background:var(--acc);opacity:.9;transform:rotate(0deg);transition:transform .12s linear}
#spark{display:none}
.spk{display:none;grid-column:1/-1;min-width:0}
.spk .lab{display:flex;justify-content:space-between;gap:8px;font:500 10.5px/1 ui-monospace,monospace;color:#a7b5c6;font-variant-numeric:tabular-nums;letter-spacing:.2px;margin-bottom:5px}
.ops{display:contents}
.pad{display:flex;flex-direction:column;align-items:center;justify-content:center;gap:8px;flex:1;min-height:0;order:3}
#s{position:relative;flex:0 0 auto;width:clamp(196px,56vw,244px);aspect-ratio:1/1;border-radius:50%;touch-action:none;border:1px solid var(--line);background:radial-gradient(circle at 50% 44%,#18212e,#111823 60%,#0d131b 100%);box-shadow:inset 0 1px 0 #ffffff0a,inset 0 -18px 36px #00000066,0 10px 22px #00000059}
#s::before,#s::after{content:"";position:absolute;background:rgba(255,255,255,.14)}
#s::before{left:50%;top:7%;bottom:7%;width:1px}
#s::after{top:50%;left:7%;right:7%;height:1px}
#dz{position:absolute;left:50%;top:50%;width:46%;height:46%;margin:-23% 0 0 -23%;border-radius:50%;border:1px dashed rgba(56,189,248,.34)}
#p{position:absolute;left:50%;top:50%;width:32%;height:32%;margin:-16% 0 0 -16%;border-radius:50%;background:radial-gradient(circle at 50% 50%,#38bdf8 0%,#0ea5e9 68%,#0284c7 100%);border:2px solid #7dd3fc;box-shadow:0 4px 14px rgba(14,165,233,.28);will-change:transform;transition:transform .05s linear}
#p::after{content:"";position:absolute;left:50%;top:50%;width:8px;height:8px;margin:-4px 0 0 -4px;border-radius:50%;background:#e0f2fe;opacity:.85}
#s.idle #p{transition:transform .16s ease-out}
.vt{font:600 11px/1 ui-monospace,monospace;color:var(--mut);letter-spacing:.6px;font-variant-numeric:tabular-nums}
.seg{display:grid;grid-template-columns:repeat(3,1fr);gap:6px;width:100%}
.seg button{height:36px;border:1px solid var(--line);border-radius:8px;background:var(--elev);color:var(--mut);font-family:inherit;font-size:12.5px;font-weight:600;letter-spacing:.3px;cursor:pointer}
.seg button.on{background:var(--acc-bg);border-color:#1f5b78;color:#bae6fd}
.act{display:grid;grid-template-columns:1.4fr 1fr 1fr 1fr;gap:6px;order:4}
.b{height:40px;border:1px solid var(--line);border-radius:9px;background:var(--elev);color:var(--txt);font-family:inherit;font-size:12.5px;font-weight:700;letter-spacing:.4px;cursor:pointer}
#stop{background:var(--stop);border-color:#b91c1c;color:#fff}
#arm{background:#0d2621;border-color:#1c4a3c;color:var(--ok)}
#cal{background:#241d09;border-color:#4a3a12;color:var(--warn)}
#ptoggle{background:var(--surf);color:var(--mut)}
.b:active{transform:translateY(1px);filter:brightness(1.12)}
.kbd{display:none;width:100%;padding-top:10px;border-top:1px solid var(--line);font:500 10.5px/1.6 ui-monospace,monospace;color:var(--mut);text-align:center;line-height:2}
.kbd kbd{background:#1a222e;border:1px solid #2e3d52;border-radius:4px;padding:1px 5px;color:#d8e3ee;font:600 10.5px ui-monospace,monospace}
#pid{position:fixed;left:0;right:0;bottom:0;z-index:20;padding:12px 12px calc(14px + env(safe-area-inset-bottom));background:var(--surf);border-top:1px solid var(--line);border-radius:14px 14px 0 0;box-shadow:0 -14px 34px #000000a6;transform:translateY(112%);transition:transform .2s ease}
#pid.open{transform:none}
.ph{display:flex;align-items:center;justify-content:space-between;margin-bottom:9px}
.ph b{font-size:12.5px;font-weight:600;letter-spacing:.3px}
.x{height:30px;padding:0 12px;border:1px solid var(--line);border-radius:7px;background:var(--elev);color:var(--txt);font-family:inherit;font-size:11.5px;font-weight:600;cursor:pointer}
.pgrid{display:grid;grid-template-columns:repeat(3,1fr);gap:8px}
.f span{display:block;font-size:9.5px;letter-spacing:.6px;text-transform:uppercase;color:var(--mut);margin-bottom:4px}
input{width:100%;height:38px;padding:0 8px;border:1px solid var(--line);border-radius:7px;background:#0a0f15;color:var(--txt);font:600 15px/1 ui-monospace,monospace;font-variant-numeric:tabular-nums}
input:focus{border-color:var(--acc)}
.prow{display:flex;gap:10px;margin-top:10px;align-items:center}
#refresh{flex:0 0 auto;height:38px;padding:0 14px;border:1px solid #1f5b78;border-radius:8px;background:var(--acc-bg);color:#bae6fd;font-family:inherit;font-size:11.5px;font-weight:700;cursor:pointer}
#apply{flex:0 0 auto;height:38px;padding:0 14px;border:1px solid #2f7d4f;border-radius:8px;background:#0d2a1e;color:#6ee7b7;font-family:inherit;font-size:11.5px;font-weight:700;cursor:pointer}
#apply:active{transform:translateY(1px);filter:brightness(1.15)}
#msg{font:600 11px/1 ui-monospace,monospace;color:var(--ok)}
#last{margin-top:8px;font:500 10.5px/1.45 ui-monospace,monospace;color:var(--mut);white-space:nowrap;overflow:hidden;text-overflow:ellipsis}
button:focus-visible,input:focus-visible{outline:2px solid var(--acc);outline-offset:2px}
@media (prefers-reduced-motion:reduce){*{transition:none!important;animation:none!important}}
@media (min-width:768px){
body{overflow-y:auto}
.app{display:grid;grid-template-columns:minmax(310px,380px) 1fr;gap:18px;align-content:start;max-width:980px;width:100%;height:auto;min-height:100dvh;margin:0 auto;padding:22px 22px 28px}
.top{grid-column:1/-1;grid-row:1}
.brand{font-size:14px}
.ops{display:flex;flex-direction:column;gap:18px;min-width:0;grid-column:2;grid-row:2}
.tele{order:0;gap:10px;padding:16px 18px 14px;background:var(--surf);border:1px solid var(--line);border-radius:12px}
.m{padding:0;border:0;background:none}
.m b{font-size:30px;font-weight:600;letter-spacing:-.8px;line-height:1.05}
.m i{font-size:10px;margin-top:6px}
.m1{display:none}
.d1{display:inline}
.hor{height:5px;margin-top:8px}
#spark{display:block;width:100%;height:64px}
.spk{display:block;grid-column:1/-1;margin-top:2px}
.pad{grid-column:1;grid-row:2;flex:none;justify-content:flex-start;gap:12px;padding:18px 16px 16px;background:var(--surf);border:1px solid var(--line);border-radius:12px}
#s{width:clamp(236px,26vw,286px)}
.seg button{height:40px;font-size:13px}
.kbd{display:block;margin-top:auto}
.act{order:0;grid-template-columns:1.3fr 1fr 1fr}
.b{height:44px;font-size:13px}
#ptoggle{display:none}
#pid{order:0;position:static;transform:none;padding:16px 18px;border:1px solid var(--line);border-radius:12px;box-shadow:none}
#pid .x{display:none}
.pgrid{gap:10px}
input{height:36px}
}
</style>
</head>
<body>
<div class="app">
<header class="top">
 <div class="brand">CE224 Balance <em>RC</em></div>
 <div class="pills"><span class="pill" id="st">--</span><span class="pill" id="link">--</span></div>
</header>
<section class="pad">
 <div id="s" class="idle" role="group" aria-label="Cần điều khiển"><div id="dz"></div><div id="p"></div></div>
 <div class="vt" id="vt">V 0 · T 0</div>
 <div class="seg" id="seg" role="group" aria-label="Tốc độ"></div>
 <div class="kbd"><kbd>WASD</kbd> / <kbd>↑↓←→</kbd> Lái · <kbd>Space</kbd> Dừng · <kbd>1</kbd> <kbd>2</kbd> <kbd>3</kbd> Tốc độ</div>
</section>
<aside class="ops">
<div class="tele">
 <div class="m"><b id="ang">0.0</b><i><span class="m1">Góc °</span><span class="d1">Góc nghiêng °</span></i><div class="hor"><span id="hz"></span></div></div>
 <div class="m"><b id="vspd">0</b><i><span class="m1">Tốc độ</span><span class="d1">Vận tốc tps</span></i></div>
 <div class="m"><b id="u">0</b><i>PWM %</i></div>
 <div class="spk"><div class="lab"><span>Góc nghiêng (°)</span><span>±15°</span></div><canvas id="spark" width="360" height="68" aria-hidden="true"></canvas></div>
</div>

<div class="act">
 <button class="b" id="stop" type="button">STOP</button>
 <button class="b" id="arm" type="button">ARM</button>
 <button class="b" id="cal" type="button">CAL</button>
 <button class="b" id="ptoggle" type="button" aria-expanded="false" aria-controls="pid">PID</button>
</div>
<section id="pid" role="region" aria-label="Tinh chỉnh PID">
 <div class="ph"><b>Tinh chỉnh PID</b><button class="x" id="pclose" type="button">Đóng</button></div>
 <div class="pgrid">
  <label class="f"><span>kp</span><input id="kp" data-k="kp" inputmode="decimal" placeholder="0.00"></label>
  <label class="f"><span>ki</span><input id="ki" data-k="ki" inputmode="decimal" placeholder="0.00"></label>
  <label class="f"><span>kd</span><input id="kd" data-k="kd" inputmode="decimal" placeholder="0.00"></label>
  <label class="f"><span>off</span><input id="off" data-k="off" inputmode="decimal" placeholder="0.00"></label>
  <label class="f"><span>kpb</span><input id="kpb" data-k="kpb" inputmode="decimal" placeholder="0.00"></label>
  <label class="f"><span>kemf</span><input id="kemf" data-k="kemf" inputmode="decimal" placeholder="0.00"></label>
 </div>
 <div class="prow"><button id="refresh" type="button">Đọc lại (stat)</button><button id="apply" type="button">Áp dụng</button><div id="msg"></div></div>
 <div id="last">--</div>
</section>
</aside>
</div>
<script>
(function(){
"use strict";
var $=function(i){return document.getElementById(i);};
var stick=$("s"),puck=$("p"),stEl=$("st"),angEl=$("ang"),vEl=$("vspd"),uEl=$("u"),linkEl=$("link"),
    vtEl=$("vt"),hzEl=$("hz"),msgEl=$("msg"),lastEl=$("last"),spark=$("spark"),seg=$("seg"),panel=$("pid"),ptog=$("ptoggle");

var tgt={v:0,t:0},active=false,kbOn=false,busy=false,mode=1300,rtt=0,lastOk=0,keys={},hist=[];
var VMAX=1700,TMAX=22;

function clamp(x,a,b){return x<a?a:(x>b?b:x);}

var SPEEDS=[["Chậm",850],["Vừa",1300],["Đua",1700]],sbtns=[];
SPEEDS.forEach(function(s,i){
  var b=document.createElement("button");
  b.type="button";b.textContent=s[0];b.title=s[1];
  if(i===1)b.className="on";
  b.addEventListener("click",function(){setSpeed(i);});
  seg.appendChild(b);sbtns.push(b);
});
function setSpeed(i){
  mode=SPEEDS[i][1];
  sbtns.forEach(function(b,j){b.className=(j===i)?"on":"";});
  if(kbOn)kbDrive();
  if(navigator.vibrate)navigator.vibrate(6);
}

function paint(j){
  if(!j||!j.st)return;
  var st=String(j.st).toUpperCase();
  stEl.textContent=st;
  stEl.className="pill"+((st==="ARM")?" arm":((st==="FLT")?" flt":""));
  if(j.ang!==undefined){
    angEl.textContent=j.ang;
    var a=parseFloat(j.ang);
    if(isFinite(a)){
      hzEl.style.transform="rotate("+clamp(a,-45,45)+"deg)";
      hist.push(a);if(hist.length>45)hist.shift();draw();
    }
  }
  if(j.v!==undefined)vEl.textContent=j.v;
  if(j.u!==undefined)uEl.textContent=j.u;
  if(j.stat&&lastEl)lastEl.textContent="Robot: "+j.stat;
}

function draw(){
  if(!spark||!spark.offsetParent)return;
  var c=spark.getContext("2d"),W=360,H=68,i;
  c.clearRect(0,0,W,H);
  c.setLineDash([3,4]);c.strokeStyle="rgba(255,255,255,.22)";c.lineWidth=1;
  c.beginPath();c.moveTo(0,H/2+.5);c.lineTo(W,H/2+.5);c.stroke();c.setLineDash([]);
  if(hist.length<2)return;
  var mx=6;
  for(i=0;i<hist.length;i++)mx=Math.max(mx,Math.abs(hist[i]));
  var step=W/44,x0=W-(hist.length-1)*step;
  c.strokeStyle="#38bdf8";c.lineWidth=1.6;c.lineJoin="round";c.beginPath();
  for(i=0;i<hist.length;i++){
    var x=x0+i*step,y=H/2-(hist[i]/mx)*(H/2-7);
    if(i)c.lineTo(x,y);else c.moveTo(x,y);
  }
  c.stroke();
  c.fillStyle="#7dd3fc";c.beginPath();
  c.arc(x0+(hist.length-1)*step,H/2-(hist[hist.length-1]/mx)*(H/2-7),2.5,0,6.2832);c.fill();
}

function linkOk(){
  lastOk=Date.now();
  linkEl.className="pill "+((rtt<150)?"ok":"slow");
  linkEl.textContent=rtt+"ms";
}

function get(url,cb){
  var t0=Date.now(),ctl=new AbortController();
  var to=setTimeout(function(){ctl.abort();},450),fin=false;
  function done(){if(fin)return false;fin=true;clearTimeout(to);return true;}
  fetch(url,{cache:"no-store",signal:ctl.signal}).then(function(r){return r.json();}).then(function(j){
    if(done()){rtt=Date.now()-t0;linkOk();if(cb)cb(j);}
  }).catch(function(){done();});
}

function sendDrv(v,t){
  if(busy)return;
  busy=true;
  get("/api/drv?v="+v+"&t="+t,function(j){paint(j);busy=false;});
  setTimeout(function(){busy=false;},600);
}

function cmd(c,quiet){
  get("/api/cmd?c="+encodeURIComponent(c),function(j){if(!quiet)paint(j);});
}

function movePuck(nx,ny){
  var R=stick.getBoundingClientRect().width*0.4;
  puck.style.transform="translate("+(nx*R)+"px,"+(ny*R)+"px)";
}
function center(){
  puck.style.transform="translate(0px,0px)";
  vtEl.textContent="V 0 · T 0";
  stick.className="idle";
}
function setAxes(nx,ny){
  var d=Math.sqrt(nx*nx+ny*ny);
  if(d>1){nx/=d;ny/=d;d=1;}
  var v=0,t=0;
  if(d>0.12){
    var eff=(d-0.12)/0.88,ux=nx/d,uy=ny/d;
    v=Math.round(-uy*mode*eff);
    t=Math.round(ux*TMAX*eff);
  }
  tgt.v=clamp(v,-VMAX,VMAX);tgt.t=clamp(t,-TMAX,TMAX);
  stick.className="live";
  movePuck(nx,ny);
  vtEl.textContent="V "+tgt.v+" · T "+tgt.t;
}

function release(){
  if(!active&&!kbOn)return;
  active=false;kbOn=false;keys={};
  tgt.v=0;tgt.t=0;
  center();
  sendDrv(0,0);
  if(navigator.vibrate)navigator.vibrate(4);
}

function halt(){
  active=false;kbOn=false;keys={};
  tgt.v=0;tgt.t=0;
  center();
  cmd("stop");
  if(navigator.vibrate)navigator.vibrate([20,40,20]);
}

function geom(e){
  var r=stick.getBoundingClientRect(),R=r.width*0.4;
  return {x:(e.clientX-r.left-r.width/2)/R,y:(e.clientY-r.top-r.height/2)/R};
}

stick.addEventListener("pointerdown",function(e){
  if(e.pointerType==="mouse"&&e.button!==0)return;
  kbOn=false;keys={};
  active=true;
  if(stick.setPointerCapture){try{stick.setPointerCapture(e.pointerId);}catch(err){}}
  var g=geom(e);setAxes(g.x,g.y);
  sendDrv(tgt.v,tgt.t);
  if(navigator.vibrate)navigator.vibrate(8);
  e.preventDefault();
});
stick.addEventListener("pointermove",function(e){
  if(!active)return;
  var g=geom(e);setAxes(g.x,g.y);
  e.preventDefault();
});
["pointerup","pointercancel"].forEach(function(n){
  stick.addEventListener(n,function(e){release();e.preventDefault();},{passive:false});
});
stick.addEventListener("touchend",release,{passive:true});
stick.addEventListener("touchcancel",release,{passive:true});
window.addEventListener("blur",release);
document.addEventListener("visibilitychange",function(){if(document.hidden)release();});
document.addEventListener("contextmenu",function(e){e.preventDefault();});

function axisOf(e){
  var k=e.key;
  if(k==="ArrowUp"||k==="w"||k==="W")return "f";
  if(k==="ArrowDown"||k==="s"||k==="S")return "b";
  if(k==="ArrowLeft"||k==="a"||k==="A")return "l";
  if(k==="ArrowRight"||k==="d"||k==="D")return "r";
  return null;
}
function inField(e){
  var t=e.target;
  return !!(t&&(t.tagName==="INPUT"||t.tagName==="TEXTAREA"||t.isContentEditable));
}
function kbDrive(){
  if(!kbOn)return;
  var f=keys.f?1:0,b=keys.b?1:0,l=keys.l?1:0,r=keys.r?1:0;
  if(!(f||b||l||r)){
    kbOn=false;tgt.v=0;tgt.t=0;
    center();sendDrv(0,0);
    return;
  }
  setAxes(r-l,b-f);
  sendDrv(tgt.v,tgt.t);
}
document.addEventListener("keydown",function(e){
  var ae=document.activeElement;
  if(e.key===" "||e.code==="Space"){
    if(ae&&ae.tagName==="INPUT")return;
    e.preventDefault();halt();return;
  }
  if(inField(e))return;
  if(e.key==="1"||e.key==="2"||e.key==="3"){setSpeed(Number(e.key)-1);return;}
  if(e.key==="Escape"){panel.classList.remove("open");ptog.setAttribute("aria-expanded","false");return;}
  var a=axisOf(e);
  if(!a)return;
  e.preventDefault();
  if(keys[a]||active)return;
  keys[a]=1;
  if(!kbOn){kbOn=true;if(navigator.vibrate)navigator.vibrate(8);}
  kbDrive();
});
document.addEventListener("keyup",function(e){
  var a=axisOf(e);
  if(!a||!keys[a])return;
  delete keys[a];
  kbDrive();
});

setInterval(function(){
  if(!active&&!kbOn)return;
  sendDrv(tgt.v,tgt.t);
},60);

setInterval(function(){
  if(active||kbOn)return;
  get("/api/telem",function(j){paint(j);});
},300);

setInterval(function(){
  if(Date.now()-lastOk>900){
    linkEl.className="pill lost";
    linkEl.textContent="LOST";
  }
},200);

$("stop").addEventListener("click",halt);
$("arm").addEventListener("click",function(){
  cmd("arm");
  if(navigator.vibrate)navigator.vibrate(15);
});
$("cal").addEventListener("click",function(){cmd("cal");});
ptog.addEventListener("click",function(){
  var open=panel.classList.toggle("open");
  ptog.setAttribute("aria-expanded",open?"true":"false");
  if(open)fillStat();
});
$("pclose").addEventListener("click",function(){
  panel.classList.remove("open");
  ptog.setAttribute("aria-expanded","false");
});

function sendField(inp,force){
  var k=inp.getAttribute("data-k"),v=inp.value.trim();
  if(!v||isNaN(parseFloat(v)))return "";
  if(!force&&inp._v===v)return "";
  inp._v=v;
  cmd(k+" "+v,true);
  return k+" "+v;
}
var pinps=document.querySelectorAll("input[data-k]");
Array.prototype.forEach.call(pinps,function(inp){
  inp.addEventListener("change",function(){
    var s=sendField(inp);
    if(!s)return;
    msgEl.textContent="Đã gửi "+s;
    if(navigator.vibrate)navigator.vibrate(5);
  });
  inp.addEventListener("keydown",function(e){
    if(e.key!=="Enter")return;
    e.preventDefault();
    var s=sendField(inp);
    msgEl.textContent=s?("Đã gửi "+s):"Không đổi";
    inp.blur();
  });
});
$("apply").addEventListener("click",function(){
  var sent=[];
  Array.prototype.forEach.call(pinps,function(inp){
    var s=sendField(inp,true);
    if(s)sent.push(s);
  });
  msgEl.textContent=sent.length?("Đã gửi "+sent.length+" thông số"):"Chưa có giá trị";
  if(navigator.vibrate)navigator.vibrate(sent.length?8:3);
});

function fillStat(){
  get("/api/telem",function(j){
    paint(j);
    if(!j||!j.stat)return;
    var s=String(j.stat);
    Array.prototype.forEach.call(document.querySelectorAll("input[data-k]"),function(inp){
      var k=inp.getAttribute("data-k");
      var m=s.match(new RegExp("(?:^|\\s)"+k+"=(-?[0-9.]+)"));
      if(m&&document.activeElement!==inp)inp.value=m[1];
    });
  });
}
$("refresh").addEventListener("click",fillStat);

get("/api/telem",function(j){paint(j);fillStat();});
})();
</script>
</body>
</html>
)HTML";

/* ---------------- HTTP handlers ---------------- */
static void handleRoot(void)
{
    server.sendHeader("Cache-Control", "no-store");
    server.send_P(200, "text/html; charset=utf-8", PAGE_HTML);
}

static void handleDrv(void)
{
    if (!server.hasArg("v") && !server.hasArg("t")) { sendJson("err args"); return; }

    int v = clampI(argL("v"), -DRV_V_MAX, DRV_V_MAX);
    int t = clampI(argL("t"), -DRV_T_MAX, DRV_T_MAX);

    if (v == 0 && t == 0) {
        drvStopOnce();                    /* single `drv 0 0`, then silence */
    } else {
        g_dtv       = v;
        g_dtt       = t;
        g_drvActive = true;
        g_drvCmdMs  = millis();
        g_drvNextMs = g_drvCmdMs + DRV_PERIOD_MS;
        drvSend(v, t);                    /* forward now: lowest possible latency */
    }
    sendJson("drv");
}

static void handleCmd(void)
{
    String cs = server.arg("c");
    cs.trim();
    if (cs.length() == 0 || cs.length() > 32) { sendJson("err cmd"); return; }

    char buf[40];
    copyLine(buf, sizeof buf, cs.c_str());
    if (!cmdAllowed(buf)) { sendJson("err cmd"); return; }

    if (!strcmp(buf, "stop") || !strcmp(buf, "disarm")) drvStopOnce();
    Serial2.printf("%s\n", buf);
    sendJson(buf);
}

static void handleTelem(void)
{
    sendJson("telem");
}

static void handleNotFound(void)
{
    server.sendHeader("Location", "http://192.168.4.1/", true);
    server.send(302, "text/plain", "");
}

/* ---------------- serial plumbing ---------------- */
static void serialPump(void)
{
    while (Serial2.available()) {
        char ch = (char)Serial2.read();
        if (ch == '\r' || ch == '\n') {
            if (g_rxLen) {
                g_rx[g_rxLen] = 0;
                g_rxLen = 0;
                if (!strncmp(g_rx, "st=", 3)) parseTelemetry(g_rx);
                else                          copyLine(g_last, sizeof g_last, g_rx);
                Serial.print(g_rx);           /* USB mirror for laptop debugging */
                Serial.print('\n');
            }
        } else if (ch >= 0x20 && ch < 0x7F && g_rxLen < RXLINE_MAX - 1) {
            g_rx[g_rxLen++] = ch;
        }
    }
    while (Serial.available()) Serial2.write((char)Serial.read());
}

/* ---------------- lifecycle ---------------- */
void setup(void)
{
    Serial.begin(115200);
    Serial2.begin(115200, SERIAL_8N1, PIN_RX2, PIN_TX2);

    WiFi.mode(WIFI_AP);
    IPAddress ip(192, 168, 4, 1), gw(192, 168, 4, 1), mask(255, 255, 255, 0);
    WiFi.softAPConfig(ip, gw, mask);
    WiFi.softAP(AP_SSID, AP_PASS, AP_CHAN, 0, AP_MAX_CONN);

    dns.setErrorReplyCode(DNSReplyCode::NoError);
    dns.start(53, "*", ip);               /* every name -> 192.168.4.1 (captive friendly) */

    server.on("/", HTTP_GET, handleRoot);
    server.on("/api/drv", HTTP_GET, handleDrv);
    server.on("/api/cmd", HTTP_GET, handleCmd);
    server.on("/api/telem", HTTP_GET, handleTelem);
    server.onNotFound(handleNotFound);
    server.begin();

    Serial.printf("\nCE224-Balance ready: http://%s/  SSID=%s\n", ip.toString().c_str(), AP_SSID);
}

void loop(void)
{
    serialPump();
    dns.processNextRequest();
    server.handleClient();
    drvTick();
    delay(1);
}